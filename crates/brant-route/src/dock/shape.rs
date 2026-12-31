//! Finds a dock in a scan by its shape.

use brant_map::ScanPoints;
use strapdown::nalgebra::{Matrix2, Matrix3, Rotation2, Vector2, Vector3};
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{NavError, PlanarPose};

/// A point of a scan belongs to the dock if it is this near to its shape at first, in metres, and this near in the end.
const NEAR: [f64; 2] = [0.15, 0.03];
/// How often the fit is made better.
const ROUNDS: u32 = 15;
/// A dock is seen if at least this many points fit.
const FEWEST: usize = 8;
/// And if they are off its shape by no more than this, in metres, as a root mean square.
const WORST: f64 = 0.02;
/// And if they lie on this part of its length, counted in pieces of so many metres. A wall fits a dock too, but only its plate.
const SEEN_PART: f64 = 0.85;
const PIECE: f64 = 0.05;
/// And if they lie on sides that differ in direction by this much, as by a few points on a side at a right angle.
const CORNER: f64 = 0.02;
/// No shape has more pieces than this.
const MOST_PIECES: u32 = 10_000;
/// And if it is no farther than this from where it was looked for, in metres and radians. Farther off, something else fits as well.
const FARTHEST: [f64; 2] = [0.25, 0.35];

/// What a lidar sees of a dock: a line with corners, as seen from above.
///
/// It needs corners or a bend. A flat plate looks like any wall, and nobody can tell where along a straight line the robot is.
///
/// # Examples
///
/// A plate of 30 cm, 15 cm before the middle of the docked robot, with two wings that open towards it:
///
/// ```
/// use brant_route::DockShape;
/// use brant_route::strapdown::nalgebra::Vector2;
///
/// let corners = [[0.05, -0.25], [0.15, -0.15], [0.15, 0.15], [0.05, 0.25]];
/// let shape = DockShape::new(corners.map(Vector2::from).to_vec())?;
/// # Ok::<(), brant_route::strapdown::NavError>(())
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct DockShape {
    corners: Vec<Vector2<f64>>,
    /// The length of the whole line, in metres.
    length: f64,
}

/// A point of a scan with the point of the shape that it lies on.
#[derive(Clone, Copy, Debug)]
struct Pair {
    on_shape: Vector2<f64>,
    seen: Vector2<f64>,
    /// How far along the shape that is, in metres.
    along: f64,
    /// Across the side of the shape that it lies on, with a length of one.
    across: Vector2<f64>,
}

/// A pose as a turn and a shift.
#[derive(Clone, Copy, Debug)]
struct Place {
    turn: Rotation2<f64>,
    at: Vector2<f64>,
}

impl Place {
    fn new(pose: &PlanarPose) -> Self {
        Self {
            turn: Rotation2::new(pose.heading.get::<radian>()),
            at: Vector2::new(pose.north.get::<meter>(), pose.east.get::<meter>()),
        }
    }

    /// A point that is given as seen from here, as seen from outside.
    fn out_of(&self, point: Vector2<f64>) -> Vector2<f64> {
        self.turn * point + self.at
    }

    /// A point that is given as seen from outside, as seen from here.
    fn seen(&self, point: Vector2<f64>) -> Vector2<f64> {
        self.turn.inverse() * (point - self.at)
    }

    /// The place that `inner` describes as seen from here, as seen from outside.
    fn then(&self, inner: &Self) -> Self {
        Self {
            turn: Rotation2::new(self.turn.angle() + inner.turn.angle()),
            at: self.out_of(inner.at),
        }
    }

    fn pose(&self) -> PlanarPose {
        PlanarPose {
            north: Length::new::<meter>(self.at.x),
            east: Length::new::<meter>(self.at.y),
            heading: Angle::new::<radian>(self.turn.angle()),
        }
    }
}

impl DockShape {
    /// `corners` are the corners of the line that the lidar sees, one after the other. They are given as seen from the docked
    /// robot: ahead of it and to its right, in metres.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::Invalid`] if there are fewer than three corners or two that follow each other are the same, and
    /// [`NavError::NonFinite`] if a number isn't finite.
    pub fn new(corners: Vec<Vector2<f64>>) -> Result<Self, NavError> {
        if !corners.iter().flatten().all(|number| number.is_finite()) {
            return Err(NavError::NonFinite {
                what: "corner of the shape of a dock",
            });
        }
        let sides = corners.iter().zip(corners.iter().skip(1));
        if corners.len() < 3 || sides.clone().any(|(from, to)| from == to) {
            return Err(NavError::Invalid {
                what: "shape of a dock: fewer than three corners, or the same one twice in a row",
            });
        }
        let length = sides.map(|(from, to)| (to - from).norm()).sum();
        Ok(Self { corners, length })
    }

    /// The corners, ahead of the docked robot and to its right, in metres.
    pub fn corners(&self) -> &[Vector2<f64>] {
        &self.corners
    }

    /// Looks for the dock in a scan. `pose` is where the robot was on the map at the end of the scan, and `near` the pose that it
    /// has on the dock, as well as that is known: to some 10 cm and 10°.
    ///
    /// It gives the pose that the robot has on the dock by this scan and by `pose`, or `None` if it doesn't see enough of the dock.
    /// It is as good as the lidar: with 1 cm of noise, about half a centimetre and one degree from one scan.
    pub fn find(&self, scan: &ScanPoints, pose: &PlanarPose, near: &PlanarPose) -> Option<PlanarPose> {
        let robot = Place::new(pose);
        let on_map: Vec<_> = scan.points().iter().map(|point| robot.out_of(*point)).collect();
        let pairs_at = |dock: &Place, within: f64| -> Vec<_> {
            let pairs = on_map.iter().map(|point| self.nearest(dock.seen(*point)));
            pairs
                .filter(|pair| (pair.seen - pair.on_shape).norm() < within)
                .collect()
        };
        let [first, last] = NEAR;
        let mut dock = Place::new(near);
        for round in 0..ROUNDS {
            let within = first + (last - first) * f64::from(round) / f64::from(ROUNDS.saturating_sub(1).max(1));
            dock = dock.then(&moved(&pairs_at(&dock, within))?);
        }
        let off = Place::new(near).seen(dock.at).norm();
        let turned = dock.turn.angle() - Place::new(near).turn.angle();
        let [farthest, most_turned] = FARTHEST;
        if off > farthest || turned.sin().atan2(turned.cos()).abs() > most_turned {
            return None;
        }
        // The pose that it ended with has to fit, and not the one before the last step.
        let pairs = Some(pairs_at(&dock, last)).filter(|pairs| self.is_seen(pairs))?;
        let squares = pairs.iter().map(|pair| (pair.seen - pair.on_shape).norm_squared());
        let worst = WORST * WORST * pairs.len() as f64;
        (squares.sum::<f64>() <= worst).then(|| dock.pose())
    }

    /// Whether enough points lie on enough of the shape.
    fn is_seen(&self, pairs: &[Pair]) -> bool {
        let pieces = (1..MOST_PIECES).find(|pieces| f64::from(*pieces) * PIECE >= self.length);
        let Some(pieces) = pieces.and_then(|pieces| usize::try_from(pieces).ok()) else {
            return false;
        };
        let mut has_points = vec![false; pieces];
        for pair in pairs {
            let piece = (0..pieces).find(|piece| (*piece as f64 + 1.0) * PIECE > pair.along);
            if let Some(has) = piece.and_then(|piece| has_points.get_mut(piece)) {
                *has = true;
            }
        }
        let seen = has_points.iter().filter(|has| **has).count() as f64;
        // Sides in one direction only are a wall: the more the directions differ, the larger this is, up to a quarter.
        let directions = pairs.iter().fold(Matrix2::zeros(), |sum, pair| {
            sum + pair.across * pair.across.transpose()
        });
        let count = pairs.len() as f64;
        let has_corner = directions.determinant() >= CORNER * count * count;
        pairs.len() >= FEWEST && seen >= SEEN_PART * pieces as f64 && has_corner
    }

    /// The point of the shape that is the nearest to one that was seen.
    fn nearest(&self, seen: Vector2<f64>) -> Pair {
        let sides = self.corners.iter().zip(self.corners.iter().skip(1));
        let mut before = 0.0;
        let mut nearest = Pair {
            on_shape: seen,
            seen,
            along: 0.0,
            across: Vector2::zeros(),
        };
        let mut least = f64::INFINITY;
        for (from, to) in sides {
            let side = to - from;
            let length = side.norm();
            let part = ((seen - from).dot(&side) / (length * length)).clamp(0.0, 1.0);
            let on_shape = from + side * part;
            let distance = (seen - on_shape).norm();
            if distance < least {
                least = distance;
                nearest = Pair {
                    on_shape,
                    seen,
                    along: before + part * length,
                    across: Vector2::new(-side.y, side.x) / length,
                };
            }
            before += length;
        }
        nearest
    }
}

/// How the shape has to be moved so that the points that were seen lie on its sides: the small turn and the shift with the least
/// squares of the distances across the sides. `None` if there are too few points, or if they all lie on sides in one direction, so
/// that nothing says where along them the shape is.
fn moved(pairs: &[Pair]) -> Option<Place> {
    if pairs.len() < FEWEST {
        return None;
    }
    let (mut squares, mut products) = (Matrix3::zeros(), Vector3::zeros());
    for pair in pairs {
        // A small turn moves a point at a right angle to where it is.
        let turning = pair.across.dot(&Vector2::new(-pair.on_shape.y, pair.on_shape.x));
        let row = Vector3::new(pair.across.x, pair.across.y, turning);
        squares += row * row.transpose();
        products += row * pair.across.dot(&(pair.seen - pair.on_shape));
    }
    let step = squares.cholesky()?.solve(&products);
    step.iter().all(|number| number.is_finite()).then(|| Place {
        turn: Rotation2::new(step.z),
        at: step.xy(),
    })
}

#[cfg(test)]
mod tests {
    use super::{DockShape, Place};
    use strapdown::PlanarPose;
    use strapdown::nalgebra::Vector2;
    use strapdown::uom::si::angle::degree;
    use strapdown::uom::si::f64::{Angle, Length};
    use strapdown::uom::si::length::meter;

    fn pose(north: f64, east: f64, degrees: f64) -> PlanarPose {
        PlanarPose {
            north: Length::new::<meter>(north),
            east: Length::new::<meter>(east),
            heading: Angle::new::<degree>(degrees),
        }
    }

    #[test]
    fn a_shape_that_makes_no_sense_is_refused() {
        let (one, other) = (Vector2::new(0.1, 0.0), Vector2::new(0.1, 0.2));
        for corners in [
            vec![],
            vec![one, other],
            vec![one, one, other],
            vec![one, other, one * f64::NAN],
        ] {
            assert!(DockShape::new(corners).is_err());
        }
    }

    #[test]
    fn poses_follow_each_other() {
        let (outer, inner) = (Place::new(&pose(1.0, 2.0, 90.0)), Place::new(&pose(0.5, 0.0, 30.0)));
        let both = outer.then(&inner).pose();
        // Half a metre ahead of a robot that looks east is half a metre to the east.
        assert!((both.north.get::<meter>() - 1.0).abs() < 1e-12 && (both.east.get::<meter>() - 2.5).abs() < 1e-12);
        assert!((both.heading.get::<degree>() - 120.0).abs() < 1e-9);
        let point = Vector2::new(0.3, -0.7);
        assert!((outer.seen(outer.out_of(point)) - point).norm() < 1e-12);
    }
}

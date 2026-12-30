//! Lines on the floor. All numbers are in metres, north and east of the origin of the plan.

use strapdown::PlanarPose;
use strapdown::nalgebra::{Rotation2, Vector2};
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::length::meter;

/// A straight piece of a wall.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wall {
    /// Where it begins: north and east in metres.
    pub from: Vector2<f64>,
    /// Where it ends.
    pub to: Vector2<f64>,
}

/// How far beyond its ends a wall still stops a beam, as a part of its length. So no beam slips through a corner because of
/// rounding.
const OVERLAP: f64 = 1e-9;

impl Wall {
    /// How far a beam goes from `origin` along the unit vector `direction` before it meets this wall.
    pub fn distance_along(&self, origin: Vector2<f64>, direction: Vector2<f64>) -> Option<f64> {
        let along = self.to - self.from;
        let to_wall = self.from - origin;
        // Zero if the beam runs beside the wall, and then no number below is finite.
        let slant = direction.perp(&along);
        let distance = to_wall.perp(&along) / slant;
        let part = to_wall.perp(&direction) / slant;
        let meets = distance >= 0.0 && (-OVERLAP..=1.0 + OVERLAP).contains(&part);
        (meets && distance.is_finite()).then_some(distance)
    }

    /// The point of the wall that is nearest to `point`.
    pub fn nearest(&self, point: Vector2<f64>) -> Vector2<f64> {
        let along = self.to - self.from;
        let squared = along.norm_squared();
        let part = if squared > 0.0 {
            ((point - self.from).dot(&along) / squared).clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.from + along * part
    }
}

/// Where something is and where it points, in metres and radians.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Place {
    pub(crate) position: Vector2<f64>,
    pub(crate) heading: f64,
}

impl Place {
    pub(crate) fn new(pose: &PlanarPose) -> Self {
        Self {
            position: Vector2::new(pose.north.get::<meter>(), pose.east.get::<meter>()),
            heading: pose.heading.get::<radian>(),
        }
    }

    pub(crate) fn is_finite(&self) -> bool {
        self.position.x.is_finite() && self.position.y.is_finite() && self.heading.is_finite()
    }

    /// Between this place and a `later` one, after this `part` of the way.
    pub(crate) fn towards(&self, later: &Self, part: f64) -> Self {
        Self {
            position: self.position.lerp(&later.position, part),
            heading: self.heading + (later.heading - self.heading) * part,
        }
    }

    /// The place of something that is mounted at `mounting` on what is here.
    pub(crate) fn of_mounted(&self, mounting: &Self) -> Self {
        Self {
            position: self.position + Rotation2::new(self.heading) * mounting.position,
            heading: self.heading + mounting.heading,
        }
    }
}

/// Whether a line touches the box between two corners. Each pair of its sides leaves only a part of the line. One that isn't finite
/// touches nothing.
pub(crate) fn goes_through(from: Vector2<f64>, to: Vector2<f64>, low: Vector2<f64>, high: Vector2<f64>) -> bool {
    if ![from, to, low, high].iter().flatten().all(|number| number.is_finite()) {
        return false;
    }
    let (mut begin, mut end) = (0.0_f64, 1.0_f64);
    let axes = [(from.x, to.x, low.x, high.x), (from.y, to.y, low.y, high.y)];
    for (from, to, low, high) in axes {
        let along = to - from;
        let (one, other) = (low - from, high - from);
        if along == 0.0 {
            if one > 0.0 || other < 0.0 {
                return false;
            }
            continue;
        }
        let (one, other) = (one / along, other / along);
        begin = begin.max(one.min(other));
        end = end.min(one.max(other));
    }
    begin <= end
}

/// The unit vector that points this many radians from north towards east.
pub(crate) fn towards(angle: f64) -> Vector2<f64> {
    Vector2::new(libm::cos(angle), libm::sin(angle))
}

#[cfg(test)]
mod tests {
    use super::{Place, Wall, towards};
    use strapdown::nalgebra::Vector2;

    fn wall(from: [f64; 2], to: [f64; 2]) -> Wall {
        Wall {
            from: from.into(),
            to: to.into(),
        }
    }

    #[test]
    fn a_beam_stops_at_a_wall_and_not_beside_or_behind_it() {
        let wall = wall([2.0, -1.0], [2.0, 1.0]);
        let from_origin = |angle: f64| wall.distance_along(Vector2::zeros(), towards(angle));
        assert!((from_origin(0.0).unwrap() - 2.0).abs() < 1e-12);
        assert!((from_origin(0.4).unwrap() - 2.0 / 0.4_f64.cos()).abs() < 1e-12);
        assert_eq!(from_origin(0.5), None);
        assert_eq!(from_origin(3.0), None);
        // Along the wall itself.
        assert_eq!(
            wall.distance_along(Vector2::new(2.0, -3.0), Vector2::new(0.0, 1.0)),
            None
        );
    }

    /// Every beam from inside a closed room meets a wall, also those into its corners.
    #[test]
    fn no_beam_slips_through_a_corner() {
        let corners = [[-1.0, -2.0], [3.0, -2.0], [3.0, 1.0], [-1.0, 1.0]];
        let walls: Vec<_> = (0..4)
            .map(|index| wall(corners[index], corners[(index + 1) % 4]))
            .collect();
        for step in 0..100 {
            let origin = Vector2::new(f64::from(step).mul_add(0.03, -0.9), 0.1);
            for corner in corners {
                let direction = (Vector2::from(corner) - origin).normalize();
                assert!(
                    walls
                        .iter()
                        .any(|wall| wall.distance_along(origin, direction).is_some())
                );
            }
        }
    }

    #[test]
    fn the_nearest_point_is_on_the_wall() {
        let wall = wall([0.0, 0.0], [2.0, 0.0]);
        assert_eq!(wall.nearest(Vector2::new(1.5, 3.0)), Vector2::new(1.5, 0.0));
        assert_eq!(wall.nearest(Vector2::new(5.0, 3.0)), Vector2::new(2.0, 0.0));
        let dot = Wall { to: wall.from, ..wall };
        assert_eq!(dot.nearest(Vector2::new(5.0, 3.0)), Vector2::zeros());
    }

    #[test]
    fn a_mounted_sensor_moves_with_the_robot() {
        let robot = Place {
            position: Vector2::new(1.0, 2.0),
            heading: std::f64::consts::FRAC_PI_2,
        };
        let sensor = robot.of_mounted(&Place {
            position: Vector2::new(0.1, 0.0),
            heading: 1.0,
        });
        // The robot points to the east.
        assert!((sensor.position - Vector2::new(1.0, 2.1)).norm() < 1e-12);
        assert!((sensor.heading - robot.heading - 1.0).abs() < 1e-12);
    }
}

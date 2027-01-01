//! Finds how a scan lies on what was seen before.

use strapdown::nalgebra::{Matrix3, Rotation2, SymmetricEigen, Vector2, Vector3};

use crate::map::place::Place;
use crate::map::surfaces::Surfaces;

/// How many times the scan is laid on the walls at most.
const MOST_ROUNDS: u32 = 30;
/// In the first rounds, a point may be this far from its wall. Then less and less, down to the last one.
const FIRST_REACH: f64 = 0.25;
const LAST_REACH: f64 = 0.08;
/// Two rounds that differ by less than this, in metres and radians, are the same.
const SETTLED: f64 = 1e-5;
/// Points this far from their wall count half, in metres.
const HALF_WEIGHT: f64 = 0.03;
/// Fewer points than this on walls say nothing.
pub(super) const FEWEST: usize = 20;
/// The points of a scan err together to some extent: with the walls that they share, and with their squares. So
/// they are worth fewer independent ones.
const WORTH: f64 = 0.25;
/// No point is taken to be better than this, in metres.
const BEST_POINT: f64 = 0.005;

/// Where walls come from, which says how much to believe of them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum WallsFrom {
    /// The scans just before.
    Scans,
    /// Scans from when the robot was there before. It may have come around the other side of a wall, which is a few centimetres away
    /// from this one. So only the sides that it sees count.
    ///
    /// The scans just before don't need that. Behind a wall without thickness, as some simulated ones are, the robot would know nothing at first.
    Earlier {
        /// Where the lidar was, forward and to the right of the robot. The rays begin there.
        lidar: Vector2<f64>,
    },
    /// The cells of a map. A wall that isn't quite along the cells goes from one row of them to the next in steps, and a step
    /// looks like the frame of a door.
    Cells,
}

impl WallsFrom {
    /// A direction is known if at least this part of the points speaks for it. The direction of a piece of wall is off by a
    /// few degrees, so even a straight corridor seems to have a few points that speak for the way along it.
    const fn least_say(self) -> f64 {
        match self {
            Self::Scans | Self::Earlier { .. } => 0.012,
            Self::Cells => 0.02,
        }
    }
}

/// How a scan lies on what was seen before.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Match {
    /// Where the robot was.
    pub(super) place: Place,
    /// How sure that is: the inverse of the covariance of north, east and heading, in metres and radians. It is zero in a
    /// direction of which the scan says nothing.
    pub(super) information: Matrix3<f64>,
    /// Which part of the points are on a wall, from 0 to 1.
    pub(super) overlap: f64,
}

/// What the points say in one round.
struct Round {
    /// The sum of the squares of what each point sees of a change, by weight.
    matrix: Matrix3<f64>,
    vector: Vector3<f64>,
    weight: f64,
    squares: f64,
    count: usize,
    lever: f64,
}

/// Lays points on walls, beginning at a guess. Returns `None` if too few points are near a wall there.
///
/// It minimizes the distances between points and lines, as Chen and Medioni (1992) and Censi (2008) do. In a direction of which
/// the walls say nothing, it stays with the guess, as Zhang, Kaess and Singh (2016) do.
pub(super) fn match_points(points: &[Vector2<f64>], walls: &Surfaces, from: WallsFrom, guess: Place) -> Option<Match> {
    let mut place = guess;
    let mut reach = FIRST_REACH;
    for _ in 0..MOST_ROUNDS {
        let round = Round::new(points, walls, from, place, reach);
        if round.count < FEWEST {
            return None;
        }
        let step = round.known(from.least_say()).step(&round);
        place.position += step.xy();
        place.heading += step.z;
        let is_settled = step.amax() < SETTLED;
        if is_settled && reach <= LAST_REACH {
            break;
        }
        reach = (reach * 0.7).max(LAST_REACH);
    }
    let round = Round::new(points, walls, from, place, LAST_REACH);
    if round.count < FEWEST || !place.is_finite() {
        return None;
    }
    let variance = (round.squares / round.weight).max(BEST_POINT * BEST_POINT);
    Some(Match {
        place,
        information: round.known(from.least_say()).matrix * (WORTH / variance),
        overlap: round.count as f64 / points.len() as f64,
    })
}

/// What a round says in the directions of which it says anything.
struct Known {
    matrix: Matrix3<f64>,
    inverse: Matrix3<f64>,
}

impl Known {
    fn step(&self, round: &Round) -> Vector3<f64> {
        -self.inverse * round.vector
    }
}

impl Round {
    fn new(points: &[Vector2<f64>], walls: &Surfaces, from: WallsFrom, place: Place, reach: f64) -> Self {
        let mut round = Self {
            matrix: Matrix3::zeros(),
            vector: Vector3::zeros(),
            weight: 0.0,
            squares: 0.0,
            count: 0,
            lever: 0.0,
        };
        let axes = Rotation2::new(place.heading);
        for point in points {
            let seen = match from {
                WallsFrom::Earlier { lidar } => Some(axes * (point - lidar)),
                WallsFrom::Scans | WallsFrom::Cells => None,
            };
            let arm = axes * point;
            let point = place.position + arm;
            let Some(wall) = walls.nearest(point, reach, seen) else {
                continue;
            };
            let distance = wall.normal.dot(&(point - wall.point));
            // How the distance changes with north, east and heading.
            let change = Vector3::new(
                wall.normal.x,
                wall.normal.y,
                wall.normal.dot(&Vector2::new(-arm.y, arm.x)),
            );
            // As Cauchy's distribution weighs, so that a box that wasn't there before hardly counts.
            let weight = 1.0 / (1.0 + (distance / HALF_WEIGHT) * (distance / HALF_WEIGHT));
            round.matrix += change * change.transpose() * weight;
            round.vector += change * (distance * weight);
            round.weight += weight;
            round.squares += distance * distance * weight;
            round.lever += arm.norm_squared() * weight;
            round.count = round.count.saturating_add(1);
        }
        round
    }

    /// Leaves out the directions of which too few points say anything.
    fn known(&self, least_say: f64) -> Known {
        // The heading is measured by how far it moves a point at the typical distance, so that all three are in metres.
        let lever = libm::sqrt(self.lever / self.weight).max(0.1);
        let scale = Matrix3::from_diagonal(&Vector3::new(1.0, 1.0, 1.0 / lever));
        let shape = SymmetricEigen::new(scale * self.matrix * scale / self.weight);
        let (mut matrix, mut inverse) = (Matrix3::zeros(), Matrix3::zeros());
        for (say, direction) in shape.eigenvalues.iter().zip(shape.eigenvectors.column_iter()) {
            if *say > least_say {
                let square = direction * direction.transpose();
                matrix += square * *say;
                inverse += square * (1.0 / say);
            }
        }
        let back = Matrix3::from_diagonal(&Vector3::new(1.0, 1.0, lever));
        Known {
            matrix: back * matrix * back * self.weight,
            inverse: scale * inverse * scale / self.weight,
        }
    }
}

/// The covariance of an information matrix, with this deviation in directions of which it says nothing.
pub(super) fn covariance_of(information: &Matrix3<f64>, unknown: f64) -> Matrix3<f64> {
    let least = 1.0 / (unknown * unknown);
    let shape = SymmetricEigen::new(*information);
    let inverse = shape.eigenvalues.map(|value| 1.0 / value.max(least));
    shape.eigenvectors * Matrix3::from_diagonal(&inverse) * shape.eigenvectors.transpose()
}

#[cfg(test)]
mod tests {
    use super::{WallsFrom, match_points};
    use crate::map::place::Place;
    use crate::map::points::ScanPoints;
    use crate::map::surfaces::{Surfaces, surfaces_of};
    use strapdown::Micros;
    use strapdown::nalgebra::Vector2;

    #[test]
    fn the_side_of_a_wall_that_counts_is_the_one_that_the_lidar_sees() {
        // Both times, the lidar at the front of the robot has just passed a door, and its middle hasn't.
        let wall: Vec<_> = (0..40)
            .map(|step| Vector2::new(0.3, f64::from(step) * 0.05 + 0.5))
            .collect();
        let lidar = Vector2::new(0.6, 0.0);
        let walls = Surfaces::new(&surfaces_of(&ScanPoints::from_parts(Micros(0), lidar, wall.clone())));
        let overlap = |lidar| {
            let found = match_points(&wall, &walls, WallsFrom::Earlier { lidar }, Place::HERE);
            found.map_or(0.0, |found| found.overlap)
        };
        assert!(overlap(lidar) > 0.9);
        assert!(
            overlap(Vector2::zeros()) < 0.1,
            "from its other side, it is another wall"
        );
    }
}

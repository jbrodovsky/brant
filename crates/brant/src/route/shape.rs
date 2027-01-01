//! The outline of a robot on wheels.

use strapdown::NavError;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;

use crate::route::error::check_positive;

/// What a robot looks like from above, around the middle of its driven wheels.
///
/// A length alone is the radius of a round one, as for [`GuideConfig::new`](crate::route::GuideConfig::new).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RobotShape {
    /// A circle.
    Round {
        /// Its radius.
        radius: Length,
    },
    /// A box.
    Box {
        /// How far it reaches ahead of the wheels.
        front: Length,
        /// How far it reaches behind them.
        rear: Length,
        /// How far it reaches to each side.
        side: Length,
    },
}

impl From<Length> for RobotShape {
    fn from(radius: Length) -> Self {
        Self::Round { radius }
    }
}

impl RobotShape {
    /// The same in metres, if all sizes are positive numbers.
    pub(super) fn outline(&self) -> Result<Outline, NavError> {
        let checked = |length: &Length, what| {
            let length = length.get::<meter>();
            check_positive(length, what).map(|()| length)
        };
        Ok(match self {
            Self::Round { radius } => Outline::Round(checked(radius, "radius of the robot")?),
            Self::Box { front, rear, side } => Outline::Box {
                front: checked(front, "front of the robot")?,
                rear: checked(rear, "rear of the robot")?,
                side: checked(side, "side of the robot")?,
            },
        })
    }
}

/// A [`RobotShape`] in metres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Outline {
    Round(f64),
    Box { front: f64, rear: f64, side: f64 },
}

impl Outline {
    /// How far a point is from the edge, forward and to the right in metres. Zero or less if it is inside.
    pub(super) fn distance(&self, point: Vector2<f64>) -> f64 {
        match self {
            Self::Round(radius) => point.norm() - radius,
            Self::Box { front, rear, side } => {
                let ahead = (point.x - front).max(-rear - point.x);
                let aside = point.y.abs() - side;
                Vector2::new(ahead.max(0.0), aside.max(0.0)).norm() + ahead.max(aside).min(0.0)
            }
        }
    }

    /// The distance from the wheels to the nearest side.
    pub(super) const fn smallest(&self) -> f64 {
        match self {
            Self::Round(radius) => *radius,
            Self::Box { front, rear, side } => front.min(*rear).min(*side),
        }
    }

    /// The distance from the wheels to the farthest part.
    pub(super) fn largest(&self) -> f64 {
        match self {
            Self::Round(radius) => *radius,
            Self::Box { front, rear, side } => Vector2::new(front.max(*rear), *side).norm(),
        }
    }

    /// The same robot as seen from its rear.
    pub(super) const fn backwards(self) -> Self {
        match self {
            Self::Round(_) => self,
            Self::Box { front, rear, side } => Self::Box {
                front: rear,
                rear: front,
                side,
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Outline, RobotShape};
    use strapdown::nalgebra::Vector2;
    use strapdown::uom::si::f64::Length;
    use strapdown::uom::si::length::meter;

    #[test]
    fn the_distance_is_to_the_nearest_point_of_the_edge() {
        let long = Outline::Box {
            front: 0.3,
            rear: 0.1,
            side: 0.2,
        };
        let round = Outline::Round(0.5);
        for (outline, point, distance) in [
            (long, [0.7, 0.0], 0.4),
            (long, [-0.4, 0.1], 0.3),
            (long.backwards(), [0.4, 0.1], 0.3),
            (long, [0.0, -0.3], 0.1),
            (long, [0.6, 0.6], 0.5),
            (long, [0.0, 0.0], -0.1),
            (round, [3.0, 4.0], 4.5),
            (round, [0.0, 0.2], -0.3),
        ] {
            let found = outline.distance(Vector2::from(point));
            assert!((found - distance).abs() < 1e-12, "{point:?}: {found}");
        }
    }

    #[test]
    fn a_side_that_is_no_positive_number_is_refused() {
        let meters = Length::new::<meter>;
        for (front, rear, side) in [(0.0, 1.0, 1.0), (1.0, f64::NAN, 1.0), (1.0, 1.0, f64::INFINITY)] {
            let shape = RobotShape::Box {
                front: meters(front),
                rear: meters(rear),
                side: meters(side),
            };
            assert!(shape.outline().is_err(), "{shape:?}");
        }
    }
}

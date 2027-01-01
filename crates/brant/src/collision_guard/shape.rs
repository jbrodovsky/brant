//! The outline of a robot on wheels.

use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;

/// What a robot looks like from above, around the middle of its driven wheels.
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

impl RobotShape {
    /// How far a point is from the edge, forward and to the right in metres. Zero or less if it is inside.
    pub(super) fn distance(&self, point: Vector2<f64>) -> f64 {
        match self {
            Self::Round { radius } => point.norm() - radius.get::<meter>(),
            Self::Box { front, rear, side } => {
                let ahead = (point.x - front.get::<meter>()).max(-rear.get::<meter>() - point.x);
                let aside = point.y.abs() - side.get::<meter>();
                Vector2::new(ahead.max(0.0), aside.max(0.0)).norm() + ahead.max(aside).min(0.0)
            }
        }
    }

    /// The distance in metres from the wheels to the nearest side.
    pub(super) fn smallest(&self) -> f64 {
        match self {
            Self::Round { radius } => radius.get::<meter>(),
            Self::Box { front, rear, side } => front.min(*rear).min(*side).get::<meter>(),
        }
    }

    /// The distance in metres from the wheels to the farthest part.
    pub(super) fn largest(&self) -> f64 {
        match self {
            Self::Round { radius } => radius.get::<meter>(),
            Self::Box { front, rear, side } => {
                Vector2::new(front.max(*rear).get::<meter>(), side.get::<meter>()).norm()
            }
        }
    }

    /// Whether all its sizes are positive numbers.
    pub(super) fn is_good(&self) -> bool {
        let is_good = |length: &Length| length.is_finite() && *length > Length::default();
        match self {
            Self::Round { radius } => is_good(radius),
            Self::Box { front, rear, side } => [front, rear, side].into_iter().all(is_good),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::RobotShape;
    use strapdown::nalgebra::Vector2;
    use strapdown::uom::si::f64::Length;
    use strapdown::uom::si::length::meter;

    #[test]
    fn the_distance_is_to_the_nearest_point_of_the_edge() {
        let meters = Length::new::<meter>;
        let long = RobotShape::Box {
            front: meters(0.3),
            rear: meters(0.1),
            side: meters(0.2),
        };
        let round = RobotShape::Round { radius: meters(0.5) };
        for (shape, point, distance) in [
            (long, [0.7, 0.0], 0.4),
            (long, [-0.4, 0.1], 0.3),
            (long, [0.0, -0.3], 0.1),
            (long, [0.6, 0.6], 0.5),
            (long, [0.0, 0.0], -0.1),
            (round, [3.0, 4.0], 4.5),
            (round, [0.0, 0.2], -0.3),
        ] {
            let found = shape.distance(Vector2::from(point));
            assert!((found - distance).abs() < 1e-12, "{point:?}: {found}");
        }
    }

    #[test]
    fn a_side_that_is_no_positive_number_is_noticed() {
        let meters = Length::new::<meter>;
        for (front, rear, side) in [(0.0, 1.0, 1.0), (1.0, f64::NAN, 1.0), (1.0, 1.0, f64::INFINITY)] {
            let shape = RobotShape::Box {
                front: meters(front),
                rear: meters(rear),
                side: meters(side),
            };
            assert!(!shape.is_good(), "{shape:?}");
        }
    }
}

//! Poses in plain metres and radians.

use strapdown::PlanarPose;
use strapdown::nalgebra::{Rotation2, Vector2};
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::length::meter;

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

    /// The place of something that is at `other` as seen from here.
    pub(crate) fn then(&self, other: &Self) -> Self {
        Self {
            position: self.out_of(other.position),
            heading: self.heading + other.heading,
        }
    }

    /// Where a point is that is forward and to the right of here.
    pub(crate) fn out_of(&self, point: Vector2<f64>) -> Vector2<f64> {
        self.position + Rotation2::new(self.heading) * point
    }

    /// Where a point is as seen from here: forward and to the right.
    pub(crate) fn seen(&self, point: Vector2<f64>) -> Vector2<f64> {
        Rotation2::new(-self.heading) * (point - self.position)
    }
}

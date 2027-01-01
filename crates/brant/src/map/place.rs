//! Poses in plain metres and radians.

use strapdown::nalgebra::{Matrix3, Rotation2, Vector2};
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{NavError, PlanarPose};

use crate::map::Located;

/// Where something is and where it points, in metres and radians.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Place {
    pub(super) position: Vector2<f64>,
    pub(super) heading: f64,
}

impl Place {
    pub(super) const HERE: Self = Self {
        position: Vector2::new(0.0, 0.0),
        heading: 0.0,
    };

    pub(super) fn new(pose: &PlanarPose) -> Self {
        Self {
            position: Vector2::new(pose.north.get::<meter>(), pose.east.get::<meter>()),
            heading: pose.heading.get::<radian>(),
        }
    }

    pub(super) fn pose(&self) -> PlanarPose {
        PlanarPose {
            north: Length::new::<meter>(self.position.x),
            east: Length::new::<meter>(self.position.y),
            heading: Angle::new::<radian>(self.heading),
        }
    }

    pub(super) fn is_finite(&self) -> bool {
        self.position.x.is_finite() && self.position.y.is_finite() && self.heading.is_finite()
    }

    /// The place of something that is at `other` as seen from here.
    pub(super) fn then(&self, other: &Self) -> Self {
        Self {
            position: self.out_of(other.position),
            heading: self.heading + other.heading,
        }
    }

    /// How something at `later` lies as seen from here. Its heading is at most half a turn.
    pub(super) fn to(&self, later: &Self) -> Self {
        Self {
            position: self.seen(later.position),
            heading: wrapped(later.heading - self.heading),
        }
    }

    /// Between this place and a `later` one, after this `part` of the way.
    pub(super) fn towards(&self, later: &Self, part: f64) -> Self {
        Self {
            position: self.position.lerp(&later.position, part),
            heading: self.heading + (later.heading - self.heading) * part,
        }
    }

    /// Where a point is that is forward and to the right of here.
    pub(super) fn out_of(&self, point: Vector2<f64>) -> Vector2<f64> {
        self.position + Rotation2::new(self.heading) * point
    }

    /// Where a point is as seen from here: forward and to the right.
    pub(super) fn seen(&self, point: Vector2<f64>) -> Vector2<f64> {
        Rotation2::new(-self.heading) * (point - self.position)
    }
}

/// Where something is as seen from somewhere else, and how uncertain that is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Uncertain {
    pub(super) place: Place,
    /// The covariance of position and heading, in metres and radians.
    pub(super) covariance: Matrix3<f64>,
}

impl Uncertain {
    pub(super) const HERE: Self = Self {
        place: Place::HERE,
        covariance: Matrix3::new(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    };

    /// What is known of where a robot is on the map.
    pub(super) fn new(located: &Located) -> Result<Self, NavError> {
        let seen = Self {
            place: Place::new(&located.pose),
            covariance: located.covariance,
        };
        let is_finite = seen.place.is_finite() && seen.covariance.iter().all(|number| number.is_finite());
        is_finite.then_some(seen).ok_or(NavError::NonFinite {
            what: "place on the map",
        })
    }

    /// The larger of the standard deviations of the position, or a little more.
    pub(super) fn deviation(&self) -> f64 {
        libm::sqrt(self.covariance.m11 + self.covariance.m22)
    }

    /// The same as seen from a place on the map, if this is seen from its origin. That place itself counts as exact.
    pub(super) fn on_map_from(&self, from: &Place) -> Self {
        let axes = Rotation2::new(-from.heading).to_homogeneous();
        Self {
            place: from.to(&self.place),
            covariance: axes * self.covariance * axes.transpose(),
        }
    }

    /// The place of something that is at `other` as seen from here. The two are off independently of each other.
    pub(super) fn then(&self, other: &Self) -> Self {
        let axes = Rotation2::new(self.place.heading);
        let way = axes * other.place.position;
        // If the heading is off, the way goes elsewhere.
        let change = Matrix3::new(1.0, 0.0, -way.y, 0.0, 1.0, way.x, 0.0, 0.0, 1.0);
        let axes = axes.to_homogeneous();
        Self {
            place: self.place.then(&other.place),
            covariance: change * self.covariance * change.transpose() + axes * other.covariance * axes.transpose(),
        }
    }

    /// How the place it is seen from lies as seen from there.
    pub(super) fn back(&self) -> Self {
        let place = self.place.to(&Place::HERE);
        let mut change = -Rotation2::new(-self.place.heading).to_homogeneous();
        change.m13 = place.position.y;
        change.m23 = -place.position.x;
        Self {
            place,
            covariance: change * self.covariance * change.transpose(),
        }
    }
}

/// The same angle, from minus half a turn to half a turn.
pub(super) fn wrapped(radians: f64) -> f64 {
    libm::remainder(radians, std::f64::consts::TAU)
}

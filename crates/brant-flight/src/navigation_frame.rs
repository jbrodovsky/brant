//! Whether a vehicle navigates on the Earth or in a frame that is nowhere on it.
//!
//! strapdown gives every position the type [`Ecef`]. In a [`Local`](NavigationFrame::Local) frame, its three numbers are
//! north, east and down of a point that somebody has chosen, such as a corner of a room. The numbers can't tell which of the
//! two is meant, so ask the [`NavigationFrame`], and never guess from them.
//!
//! **A vehicle starts within 100 km of the origin of a local frame,** or a [`Commander`](crate::Commander) refuses to arm it. Every
//! place on the surface of the Earth is more than 6,300 km from its centre, so a start that is meant for the other frame is found.
//! The price is that the coordinates of a map in a national grid or in UTM, with their millions of metres, can't be taken as they
//! are: subtract those of a point on the map, and make that the origin.

use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length;
use strapdown::{
    AngularRate, Ecef, Geodetic, NavError, Ned, Position, Rot, TangentPlane, Vec3, earth_rate as rate_of_the_earth,
};

/// How far from an origin a vehicle may be armed, in metres: from that of its local frame, and from that of its
/// fences. Further away, that origin is a mistake.
pub(crate) const FURTHEST_START: f64 = 100_000.0;

/// The frame that the positions of a vehicle are in.
///
/// # Examples
///
/// ```
/// use brant_flight::NavigationFrame;
/// use brant_flight::strapdown::nalgebra::Vector3;
/// use brant_flight::strapdown::uom::si::length;
/// use brant_flight::strapdown::{NavError, Vec3};
///
/// // 3 m north of the corner of a room, and 1 m above its floor.
/// let position = Vec3::from_si(Vector3::new(3.0, 0.0, -1.0));
/// assert_eq!(NavigationFrame::Local.height_of(&position)?.get::<length::meter>(), 1.0);
/// // That is nowhere on the Earth.
/// assert_eq!(NavigationFrame::Geodetic.height_of(&position), Err(NavError::NearEarthCentre));
/// # Ok::<(), NavError>(())
/// ```
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum NavigationFrame {
    /// Positions are fixed to the Earth, from its centre. An [`Ins`](strapdown::Ins) needs this, and so does GNSS.
    #[default]
    Geodetic,
    /// Positions are north, east and down of the origin of a frame that is nowhere on the Earth. "North" is where its
    /// first axis points.
    Local,
}

impl NavigationFrame {
    /// The frame that `plane` is in.
    pub const fn of(plane: &TangentPlane) -> Self {
        if plane.is_local() { Self::Local } else { Self::Geodetic }
    }

    /// Whether GNSS says anything about a place in it.
    pub(crate) const fn has_gnss(self) -> bool {
        matches!(self, Self::Geodetic)
    }

    /// Whether a vehicle can be armed at `position`: within [`FURTHEST_START`] of the origin of a local frame, and further
    /// than that from the centre of the Earth. A place that isn't a number is neither.
    pub(crate) fn can_start_at(self, position: &Vec3<Ecef, Position>) -> bool {
        let distance = position.norm().get::<length::meter>();
        distance.is_finite()
            && match self {
                Self::Geodetic => distance > FURTHEST_START,
                Self::Local => distance <= FURTHEST_START,
            }
    }

    /// The plane with its origin at `position`, whose axes are north, east and down there.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::NonFinite`] if `position` holds a NaN or an infinity, and, on the Earth,
    /// [`NavError::NearEarthCentre`] if it has no latitude.
    pub fn plane_at(self, position: &Vec3<Ecef, Position>) -> Result<TangentPlane, NavError> {
        match self {
            Self::Geodetic => Ok(TangentPlane::new(Geodetic::from_ecef(position)?)),
            Self::Local => TangentPlane::local_at(finite(position)?),
        }
    }

    /// How high `position` is: above the ellipsoid on the Earth, and above the origin in a local frame.
    ///
    /// # Errors
    ///
    /// Those of [`plane_at`](Self::plane_at).
    pub fn height_of(self, position: &Vec3<Ecef, Position>) -> Result<Length, NavError> {
        match self {
            Self::Geodetic => Ok(Geodetic::from_ecef(position)?.height()),
            // Not negated, which would make a height of -0 of a zero.
            Self::Local => Ok(Length::default() - Length::new::<length::meter>(finite(position)?.si().z)),
        }
    }

    /// The rotation from north, east and down at `position` to the axes that positions are along. In a local frame, these
    /// are the same.
    ///
    /// # Errors
    ///
    /// Those of [`plane_at`](Self::plane_at).
    pub fn ned_to_ecef(self, position: &Vec3<Ecef, Position>) -> Result<Rot<Ned, Ecef>, NavError> {
        match self {
            Self::Geodetic => Ok(Geodetic::from_ecef(position)?.ned_to_ecef()),
            Self::Local => finite(position).map(|_| Rot::from_raw(*TangentPlane::local().axes().raw())),
        }
    }

    /// How fast the frame turns with the Earth, along the axes that positions are along. Zero in a local frame: there,
    /// what a gyroscope measures of it belongs to its bias.
    pub fn earth_rate(self) -> Vec3<Ecef, AngularRate> {
        match self {
            Self::Geodetic => rate_of_the_earth(),
            Self::Local => Vec3::zeros(),
        }
    }
}

/// The `position`, if it is one.
fn finite(position: &Vec3<Ecef, Position>) -> Result<Vec3<Ecef, Position>, NavError> {
    if position.si().iter().all(|component| component.is_finite()) {
        Ok(*position)
    } else {
        Err(NavError::NonFinite { what: "position" })
    }
}

#[cfg(test)]
mod tests {
    use super::NavigationFrame::{Geodetic, Local};
    use strapdown::Vec3;
    use strapdown::uom::si::length;

    #[test]
    fn no_start_is_good_in_both_frames() {
        for (distance, expected) in [
            (0.0, [false, true]),
            (100_000.0, [false, true]),
            (100_001.0, [true, false]),
            // The pole, the lowest place on the surface.
            (6_356_752.0, [true, false]),
            (f64::NAN, [false, false]),
        ] {
            let start = Vec3::earth_fixed::<length::meter>(0.0, 0.0, distance);
            assert_eq!(
                [Geodetic, Local].map(|frame| frame.can_start_at(&start)),
                expected,
                "{distance}"
            );
        }
    }
}

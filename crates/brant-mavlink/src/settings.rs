//! What the adapter has to be told, because neither the vehicle nor MAVLink says it.

use core::fmt;

use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::{angle, length};
use strapdown::{Geodetic, LatitudeLongitude, NavError, TangentPlane};

use crate::by_hand::FullStick;

/// How a vehicle appears on the MAVLink side.
///
/// None of it can be changed over the link.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Settings {
    /// What kind of vehicle it is.
    pub vehicle: VehicleKind,
    /// The system id of the vehicle, from 1 to 255. Each vehicle of a ground station needs its own.
    pub system_id: u8,
    /// How far mean sea level is above the ellipsoid where the vehicle flies, in metres.
    ///
    /// Brant knows its height above the ellipsoid, and MAVLink wants that above the sea. With zero, a ground station shows
    /// the first as the second. No height of a mission depends on it, since those are above the start.
    pub geoid_height_m: f64,
    /// The radius of the circle that a fixed-wing flies where an item of a mission names none, in metres.
    pub loiter_radius_m: f64,
    /// Where the local frame of the `ODOMETRY` messages has its origin. With `None`, those are refused.
    pub odometry_origin: Option<OdometryOrigin>,
    /// How fast the vehicle goes if a person at a ground station moves a joystick all the way over.
    pub full_stick: FullStick,
}

impl Settings {
    /// Those of a vehicle of this kind with the system id 1, which takes no `ODOMETRY`.
    pub const fn new(vehicle: VehicleKind) -> Self {
        Self {
            vehicle,
            system_id: 1,
            geoid_height_m: 0.0,
            loiter_radius_m: 120.0,
            odometry_origin: None,
            full_stick: FullStick::new(vehicle),
        }
    }

    pub(crate) fn check(&self) -> Result<(), SettingsError> {
        if self.system_id == 0 {
            return Err(SettingsError::SystemId);
        }
        if !self.geoid_height_m.is_finite() {
            return Err(SettingsError::GeoidHeight);
        }
        if !(self.loiter_radius_m.is_finite() && self.loiter_radius_m > 0.0) {
            return Err(SettingsError::LoiterRadius);
        }
        if !self.full_stick.is_possible() {
            return Err(SettingsError::FullStick);
        }
        Ok(())
    }
}

/// What kind of vehicle a ground station shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VehicleKind {
    /// One with four rotors.
    Multirotor,
    /// An aircraft with wings.
    FixedWing,
    /// Something that sails on the water.
    Boat,
    /// A robot on wheels.
    Rover,
}

/// Where the local frame of the `ODOMETRY` messages has its origin. It has to fit the frame that the vehicle navigates in, or the
/// vehicle refuses the positions.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum OdometryOrigin {
    /// At this place on the Earth, for a vehicle that navigates on it.
    Geodetic(Origin),
    /// At the origin of the vehicle's own frame, for one that is nowhere on the Earth, such as in a room.
    Local,
}

impl OdometryOrigin {
    /// The frame of the messages.
    pub(crate) fn to_plane(self) -> Result<TangentPlane, NavError> {
        match self {
            Self::Geodetic(origin) => origin.to_geodetic().map(TangentPlane::new),
            Self::Local => Ok(TangentPlane::local()),
        }
    }
}

/// A place on the Earth where a local frame has its origin.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Origin {
    /// The latitude (WGS 84).
    pub latitude_deg: f64,
    /// The longitude.
    pub longitude_deg: f64,
    /// The height above the ellipsoid.
    pub height_m: f64,
}

impl Origin {
    pub(crate) fn to_geodetic(self) -> Result<Geodetic, NavError> {
        let place = LatitudeLongitude {
            latitude: Angle::new::<angle::degree>(self.latitude_deg),
            longitude: Angle::new::<angle::degree>(self.longitude_deg),
        };
        Geodetic::new(place, Length::new::<length::meter>(self.height_m))
    }
}

/// Why there is no adapter with these [`Settings`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingsError {
    /// The system id is zero, which means everybody.
    SystemId,
    /// The height of the sea isn't finite.
    GeoidHeight,
    /// The radius isn't above zero, or not finite.
    LoiterRadius,
    /// A speed of the full stick isn't finite.
    FullStick,
    /// The origin for `ODOMETRY` is no place on the Earth.
    OdometryOrigin(NavError),
}

impl fmt::Display for SettingsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::SystemId => write!(f, "the system id must be from 1 to 255"),
            Self::GeoidHeight => write!(f, "the height of the sea above the ellipsoid must be finite"),
            Self::LoiterRadius => write!(f, "the radius of a loiter must be finite and more than zero"),
            Self::FullStick => write!(f, "the speeds of the full stick must be finite, and not below zero"),
            Self::OdometryOrigin(error) => write!(f, "the origin of the odometry is no place: {error}"),
        }
    }
}

impl core::error::Error for SettingsError {}

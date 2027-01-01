//! What the adapter has to be told, because neither the vehicle nor MAVLink says it.

use core::fmt;

use strapdown::nalgebra::{Matrix3, Rotation3, UnitQuaternion, Vector3};
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::{angle, length};
use strapdown::{Geodetic, LatitudeLongitude, NavError, TangentPlane};

use crate::mavlink::by_hand::FullStick;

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
    /// How `ODOMETRY` messages fit the vehicle. With `None`, they are refused.
    pub odometry: Option<OdometrySettings>,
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
            odometry: None,
            full_stick: FullStick::new(vehicle),
        }
    }

    pub(super) fn check(&self) -> Result<(), SettingsError> {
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
        self.odometry.as_ref().map_or(Ok(()), OdometrySettings::check)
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

/// How `ODOMETRY` messages fit the vehicle.
///
/// A program that sends them in `LOCAL_NED` counts from the [`origin`](Self::origin), to the north, to the east and down. Most
/// visual or lidar odometry can't do that: it counts from where it was started, and only knows where down is. It sends
/// `LOCAL_FRD`, or `LOCAL_FLU` if its z axis points up, and its frame is lined up with the vehicle's:
///
/// - Until the vehicle has been armed, with the [`start`](Self::start). Without one, with where the vehicle believes to be.
/// - Later on, always with where the vehicle believes to be. That is at the first message, and whenever the
///   `reset_counter` of the program changes. Then it has begun anew, or has moved its own past.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OdometrySettings {
    /// Where the messages in `LOCAL_NED` count from, and what [`start`](Self::start) counts from.
    pub origin: OdometryOrigin,
    /// Where the vehicle is before its first flight.
    pub start: Option<OdometryStart>,
    /// The sensor whose poses the program sends.
    pub sensor: OdometrySensor,
    /// How far off the poses are.
    pub errors: OdometryErrors,
    /// Whether the program knows which way is down, as every one does that has an IMU. One that goes by a lidar alone counts
    /// from how the sensor was turned at first.
    ///
    /// If this is `false`, its frame is lined up in roll and pitch, too, with those that the vehicle believes to have. As long as it
    /// doesn't know any, it has to stand level.
    pub is_level: bool,
    /// How much later than they say the poses were, in seconds. Some programs send the time at which a scan of the lidar
    /// began, with the pose from its end.
    pub later_s: f64,
}

impl OdometrySettings {
    /// Those of a program that sends the poses of the vehicle itself, and has no start.
    pub const fn new(origin: OdometryOrigin) -> Self {
        Self {
            origin,
            start: None,
            sensor: OdometrySensor::AT_THE_VEHICLE,
            errors: OdometryErrors::STATED,
            is_level: true,
            later_s: 0.0,
        }
    }

    fn check(&self) -> Result<(), SettingsError> {
        let is_start = self.start.is_none_or(|start| {
            let [north, east, down] = start.position_ned_m;
            [north, east, down, start.heading_deg]
                .iter()
                .all(|number| number.is_finite())
        });
        if !is_start {
            return Err(SettingsError::OdometryStart);
        }
        if !(-1.0..=1.0).contains(&self.later_s) {
            return Err(SettingsError::OdometryTime);
        }
        self.errors.check()?;
        self.sensor.check()
    }
}

/// Where a vehicle is before its first flight, in the frame of the vehicle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OdometryStart {
    /// How far the vehicle is north, east and down of the [origin](OdometrySettings::origin).
    pub position_ned_m: [f64; 3],
    /// Where its nose points, from north towards east.
    pub heading_deg: f64,
}

/// Where the sensor is whose poses a program sends, and how its axes point.
///
/// Many programs give the pose of the IMU in the camera, and others that of the lens. Their documents say which.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OdometrySensor {
    /// How far the sensor is from the vehicle's reference point: forward, to the right and down.
    pub position_frd_m: [f64; 3],
    /// Where the x axis of the sensor points. For the lens of a camera, that is mostly [`Right`](Direction::Right).
    pub x_axis: Direction,
    /// Where the z axis of the sensor points. For the lens of a camera, that is mostly [`Ahead`](Direction::Ahead).
    pub z_axis: Direction,
    /// How the whole sensor is turned from there: its roll, pitch and heading, as if it were a vehicle. A camera that looks
    /// down by 20 degrees has a pitch of -20.
    pub turned_deg: [f64; 3],
}

impl OdometrySensor {
    /// The vehicle itself, with x ahead and z down.
    pub const AT_THE_VEHICLE: Self = Self {
        position_frd_m: [0.0; 3],
        x_axis: Direction::Ahead,
        z_axis: Direction::Down,
        turned_deg: [0.0; 3],
    };

    /// The turn from the axes of the sensor to those of the vehicle.
    pub(super) fn to_vehicle(self) -> UnitQuaternion<f64> {
        let (x, z) = (self.x_axis.in_frd(), self.z_axis.in_frd());
        let axes = Rotation3::from_matrix_unchecked(Matrix3::from_columns(&[x, z.cross(&x), z]));
        let [roll, pitch, heading] = self.turned_deg.map(f64::to_radians);
        UnitQuaternion::from_euler_angles(roll, pitch, heading) * UnitQuaternion::from_rotation_matrix(&axes)
    }

    fn check(&self) -> Result<(), SettingsError> {
        if !self
            .position_frd_m
            .iter()
            .chain(&self.turned_deg)
            .all(|number| number.is_finite())
        {
            return Err(SettingsError::OdometrySensor);
        }
        if self.x_axis.in_frd().dot(&self.z_axis.in_frd()) != 0.0 {
            return Err(SettingsError::OdometryAxes);
        }
        Ok(())
    }
}

impl Default for OdometrySensor {
    fn default() -> Self {
        Self::AT_THE_VEHICLE
    }
}

/// How far off the poses of a program are, for what it doesn't say itself. All but [`drift`](Self::drift) are standard deviations.
///
/// A vehicle has to know this. If a message has no covariance and there is nothing here either, that part of it is refused.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OdometryErrors {
    /// Of the position along each axis, in metres, without the drift.
    pub position_m: Option<f64>,
    /// Of the velocity along each axis, in m/s.
    pub velocity_m_s: Option<f64>,
    /// Of the attitude about each axis, the heading included.
    pub attitude_deg: Option<f64>,
    /// How far the position drifts, as a share of the way that the vehicle has gone since the frame was lined up. 0.01 is 1 m
    /// in 100 m.
    ///
    /// This is added to whatever the program or [`position_m`](Self::position_m) says. Few programs say how far they have
    /// drifted.
    pub drift: f64,
}

impl OdometryErrors {
    /// The program says all of it, and doesn't drift.
    pub const STATED: Self = Self {
        position_m: None,
        velocity_m_s: None,
        attitude_deg: None,
        drift: 0.0,
    };

    fn check(&self) -> Result<(), SettingsError> {
        let is_deviation = |sigma: &f64| sigma.is_finite() && *sigma > 0.0;
        let are_deviations = [self.position_m, self.velocity_m_s, self.attitude_deg]
            .iter()
            .flatten()
            .all(is_deviation);
        if are_deviations && (0.0..1.0).contains(&self.drift) {
            return Ok(());
        }
        Err(SettingsError::OdometryErrors)
    }
}

impl Default for OdometryErrors {
    fn default() -> Self {
        Self::STATED
    }
}

/// A direction seen from the vehicle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    /// Where the nose points.
    Ahead,
    /// Where the tail is.
    Back,
    /// To the right.
    Right,
    /// To the left.
    Left,
    /// Towards the sky, if the vehicle is level.
    Up,
    /// Towards the ground.
    Down,
}

impl Direction {
    const fn in_frd(self) -> Vector3<f64> {
        match self {
            Self::Ahead => Vector3::new(1.0, 0.0, 0.0),
            Self::Back => Vector3::new(-1.0, 0.0, 0.0),
            Self::Right => Vector3::new(0.0, 1.0, 0.0),
            Self::Left => Vector3::new(0.0, -1.0, 0.0),
            Self::Up => Vector3::new(0.0, 0.0, -1.0),
            Self::Down => Vector3::new(0.0, 0.0, 1.0),
        }
    }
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
    pub(super) fn to_plane(self) -> Result<TangentPlane, NavError> {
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
    pub(super) fn to_geodetic(self) -> Result<Geodetic, NavError> {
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
    /// A number of the start for `ODOMETRY` isn't finite.
    OdometryStart,
    /// A number of the sensor for `ODOMETRY` isn't finite.
    OdometrySensor,
    /// The x and the z axis of the sensor for `ODOMETRY` aren't at right angles.
    OdometryAxes,
    /// A deviation for `ODOMETRY` isn't above zero, or its drift isn't from 0 to 1.
    OdometryErrors,
    /// The times of `ODOMETRY` are shifted by more than a second, or by what is no number.
    OdometryTime,
}

impl fmt::Display for SettingsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::SystemId => write!(f, "the system id must be from 1 to 255"),
            Self::GeoidHeight => write!(f, "the height of the sea above the ellipsoid must be finite"),
            Self::LoiterRadius => write!(f, "the radius of a loiter must be finite and more than zero"),
            Self::FullStick => write!(f, "the speeds of the full stick must be finite, and not below zero"),
            Self::OdometryStart => write!(f, "the start of the odometry must be finite"),
            Self::OdometrySensor => write!(f, "the place and the turn of the odometry's sensor must be finite"),
            Self::OdometryAxes => write!(
                f,
                "the x and the z axis of the odometry's sensor must be at right angles"
            ),
            Self::OdometryErrors => write!(
                f,
                "the deviations of the odometry must be finite and more than zero, and its drift from 0 to 1"
            ),
            Self::OdometryTime => write!(f, "the times of the odometry can be shifted by one second at most"),
            Self::OdometryOrigin(error) => write!(f, "the origin of the odometry is no place: {error}"),
        }
    }
}

impl core::error::Error for SettingsError {}

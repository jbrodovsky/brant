//! What a log says about the navigation of a flight, in one form for every autopilot.

use std::fmt;

use crate::logs::series::{Series, Span};
use crate::logs::table::{Damage, Loss};

/// The autopilot that wrote a log.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Autopilot {
    /// PX4, with its estimator EKF2.
    Px4,
    /// ArduPilot, with its estimator EKF3, or the older EKF2.
    ArduPilot,
    /// Brant, or a replay of strapdown.
    Brant,
}

impl fmt::Display for Autopilot {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Px4 => "PX4",
            Self::ArduPilot => "ArduPilot",
            Self::Brant => "Brant",
        })
    }
}

/// What an estimator compares its prediction with.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Measurement {
    /// The horizontal position of a GNSS fix, in m.
    GnssPosition,
    /// The velocity of a GNSS fix, in m/s.
    GnssVelocity,
    /// The height of a GNSS fix, in m.
    GnssHeight,
    /// The heading from two GNSS antennas, in rad.
    GnssHeading,
    /// The height from the barometer, in m.
    BaroHeight,
    /// The magnetic field along the body axes, in gauss.
    MagneticField,
    /// The heading from the magnetometer, in rad.
    MagneticHeading,
    /// The field and the heading of the magnetometer together, of which only the worst one is known.
    Magnetometer,
    /// The airspeed, in m/s.
    Airspeed,
    /// The height from a range finder, in m.
    RangeHeight,
    /// The turning of the image of an optical flow sensor, in rad/s.
    OpticalFlow,
    /// A position from outside that isn't GNSS, such as from cameras, in m.
    OutsidePosition,
    /// A height from outside that isn't GNSS, in m.
    OutsideHeight,
    /// A velocity from outside that isn't GNSS, in m/s.
    OutsideVelocity,
    /// A heading from outside, in rad.
    OutsideHeading,
    /// The way that wheels have rolled.
    Odometry,
    /// Something else.
    Other,
}

impl Measurement {
    /// The unit of its innovations.
    pub const fn unit(self) -> &'static str {
        match self {
            Self::GnssPosition
            | Self::GnssHeight
            | Self::BaroHeight
            | Self::RangeHeight
            | Self::OutsidePosition
            | Self::OutsideHeight => "m",
            Self::GnssVelocity | Self::OutsideVelocity | Self::Airspeed => "m/s",
            Self::MagneticField => "gauss",
            Self::GnssHeading | Self::MagneticHeading | Self::OutsideHeading => "rad",
            Self::OpticalFlow => "rad/s",
            Self::Magnetometer | Self::Odometry | Self::Other => "",
        }
    }
}

impl fmt::Display for Measurement {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::GnssPosition => "GNSS position",
            Self::GnssVelocity => "GNSS velocity",
            Self::GnssHeight => "GNSS height",
            Self::GnssHeading => "GNSS heading",
            Self::BaroHeight => "barometer height",
            Self::MagneticField => "magnetic field",
            Self::MagneticHeading => "magnetic heading",
            Self::Magnetometer => "magnetometer",
            Self::Airspeed => "airspeed",
            Self::RangeHeight => "range finder height",
            Self::OpticalFlow => "optical flow",
            Self::OutsidePosition => "outside position",
            Self::OutsideHeight => "outside height",
            Self::OutsideVelocity => "outside velocity",
            Self::OutsideHeading => "outside heading",
            Self::Odometry => "odometry",
            Self::Other => "other measurement",
        })
    }
}

/// How far measurements were from what the estimator expected, along one axis.
#[derive(Clone, Debug, PartialEq)]
pub struct Innovations {
    /// What was measured.
    pub measurement: Measurement,
    /// The axis, such as `north`. Empty if there is only one.
    pub axis: &'static str,
    /// The innovation in the unit of the [measurement](Measurement::unit), as the autopilot signs it. PX4 and ArduPilot
    /// both take the prediction minus the measurement. Empty if the log has only the normalised one.
    pub raw: Series,
    /// The innovation over the standard deviation that the estimator expected of it. Empty if the log doesn't say.
    pub normalized: Series,
    /// Whether [`normalized`](Self::normalized) has a sign. Without one, it is a size.
    pub has_sign: bool,
}

/// Which measurements the estimator refused, as too far from what it expected.
#[derive(Clone, Debug, PartialEq)]
pub struct Refusals {
    /// What was measured.
    pub measurement: Measurement,
    /// 1 when a measurement was refused, and 0 when it wasn't.
    pub refused: Series,
}

/// A state of the estimator that can jump.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum State {
    /// The horizontal position, in m.
    HorizontalPosition,
    /// The height, in m.
    Height,
    /// The horizontal velocity, in m/s.
    HorizontalVelocity,
    /// The vertical velocity, in m/s.
    VerticalVelocity,
    /// The heading, in rad.
    Heading,
}

/// What kind of thing happened to the estimator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EventKind {
    /// A state jumped to a new value.
    Reset {
        /// The state.
        of: State,
        /// How far it jumped, in the unit of the [state](State).
        by: f64,
    },
    /// The estimator says that a part of it has a fault.
    Fault,
    /// The estimator ran on the IMU alone, so that its velocity drifted.
    DeadReckoning,
    /// The estimator stopped using the position from GNSS.
    WithoutGnss,
    /// Another one of several estimators took over.
    Handover,
    /// The autopilot's failsafe acted.
    Reaction,
}

/// Something that happened to the estimator.
#[derive(Clone, Debug, PartialEq)]
pub struct Event {
    /// When it began, in seconds.
    pub time: f64,
    /// How long it lasted, in seconds. 0 for what has no duration.
    pub duration: f64,
    /// Which kind it is.
    pub kind: EventKind,
    /// What happened, as a sentence without its full stop.
    pub text: String,
}

/// How much one IMU shook.
#[derive(Clone, Debug, PartialEq)]
pub struct Vibration {
    /// Which IMU it is. The first is 0.
    pub imu: u8,
    /// The size of the vibration in m/s², **as the autopilot measures it**. PX4 and ArduPilot do it differently, so the
    /// numbers of one say nothing for the other. Empty before release 1.13 of PX4, which had another unit.
    pub level: Series,
    /// How many samples have been at the end of the accelerometer's range since the start.
    pub clipped: Series,
}

/// Which sensor a bias is of.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BiasOf {
    /// A gyroscope, in rad/s.
    Gyro,
    /// An accelerometer, in m/s².
    Accelerometer,
}

/// The estimator's idea of the bias of one axis of the IMU.
#[derive(Clone, Debug, PartialEq)]
pub struct Bias {
    /// The sensor.
    pub of: BiasOf,
    /// The axis: `x`, `y` or `z`.
    pub axis: &'static str,
    /// The bias, in the unit of the [sensor](BiasOf).
    pub bias: Series,
    /// The largest bias that the estimator can have, if the log says it.
    pub limit: Option<f64>,
}

/// What a receiver said of itself with one fix.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GnssFix {
    /// When the autopilot got it, in seconds.
    pub time: f64,
    /// Whether it is a fix in three dimensions.
    pub is_3d: bool,
    /// The latitude and longitude, in degrees.
    pub place_deg: Option<[f64; 2]>,
    /// The height, in m. That of PX4 and ArduPilot is above the sea.
    pub height: Option<f64>,
    /// The height above the ellipsoid, in m.
    pub ellipsoidal_height: Option<f64>,
    /// The velocity to the north, to the east and down, in m/s.
    pub velocity: Option<[f64; 3]>,
    /// How many satellites it is from.
    pub satellites: Option<f64>,
    /// The standard deviation of the horizontal position, as the receiver sees it, in m.
    pub horizontal_accuracy: Option<f64>,
    /// The standard deviation of the height, as the receiver sees it, in m.
    pub vertical_accuracy: Option<f64>,
    /// The standard deviation of the velocity, as the receiver sees it, in m/s.
    pub speed_accuracy: Option<f64>,
    /// Whether something jams the receiver, by its own word.
    pub jamming: Option<Threat>,
    /// Whether the receiver gets false signals, by its own word.
    pub spoofing: Option<Threat>,
}

/// What a GNSS receiver says about signals that harm it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Threat {
    /// There are none.
    Absent,
    /// It sees some, but can cope with them.
    Suspected,
    /// It can't trust its fixes any more.
    Certain,
}

/// What the autopilot takes for the delay of its GNSS receiver.
#[derive(Clone, Debug, PartialEq)]
pub struct SetDelay {
    /// The parameter that sets it.
    pub parameter: String,
    /// The delay, in seconds.
    pub delay: f64,
}

/// The times at which a sensor's data were logged.
#[derive(Clone, Debug, PartialEq)]
pub struct Stream {
    /// What it is, in the autopilot's words.
    pub name: String,
    /// The times, in seconds, in the order of the file.
    pub times: Vec<f64>,
    /// Whether every sample of the sensor should be there. A logger often keeps only some of them.
    pub is_complete: bool,
    /// Whether the navigation can't do without it for long.
    pub is_imu: bool,
}

/// What a log says about the navigation of a flight.
///
/// Whatever the log lacks is empty or `None`. Times are in seconds since the autopilot started, and velocities are along
/// north, east and down (NED).
#[derive(Clone, Debug, PartialEq)]
pub struct Flight {
    /// Who wrote the log.
    pub autopilot: Autopilot,
    /// The version of the software, if the log says it.
    pub version: Option<String>,
    /// The board, if the log says it.
    pub board: Option<String>,
    /// Whether the vehicle navigated in a local frame, such as that of a room, and so nowhere on the Earth. Only the logs of Brant and
    /// strapdown say so. North and up are those of that frame then, and there is no GNSS.
    pub is_local: bool,
    /// From the first to the last data of the log.
    pub logged: Span,
    /// When the vehicle was in the air. `None` if the log doesn't say.
    pub airborne: Option<Vec<Span>>,
    /// How far measurements were from what the estimator expected.
    pub innovations: Vec<Innovations>,
    /// Which measurements were refused.
    pub refusals: Vec<Refusals>,
    /// Whether the log would show resets and faults, so that no [event](Self::events) means that there was none.
    pub has_events: bool,
    /// What happened to the estimator, in the order of time.
    pub events: Vec<Event>,
    /// How much each IMU shook.
    pub vibrations: Vec<Vibration>,
    /// The vibration in m/s², **as this crate computes it** from the accelerometer that the estimator used. It is only there
    /// if the autopilot didn't log its own, and is made in the way of PX4 since 1.13: how far each sample is from the last.
    pub computed_vibration: Series,
    /// The estimator's biases.
    pub biases: Vec<Bias>,
    /// The strength of the field that each magnetometer measured, in gauss.
    pub magnetic_strengths: Vec<Series>,
    /// How much thrust was asked for, from 0 to 1.
    pub throttle: Series,
    /// The battery's current, in A.
    pub current: Series,
    /// The height above the start, in m.
    pub height: Series,
    /// The estimator's velocity to the north, to the east and down, in m/s.
    pub velocity: [Series; 3],
    /// The fixes of each GNSS receiver.
    pub gnss: Vec<Vec<GnssFix>>,
    /// The delay that the autopilot takes its fixes to have.
    pub gnss_delay: Option<SetDelay>,
    /// When each sensor's data were logged.
    pub streams: Vec<Stream>,
    /// When the logger lost data.
    pub losses: Vec<Loss>,
    /// What of the file could not be read.
    pub damage: Damage,
}

impl Event {
    /// The event that the state `of` jumped by so much at `time`.
    pub(super) fn reset(time: f64, of: State, by: f64) -> Self {
        let text = match of {
            State::HorizontalPosition => format!("The horizontal position jumped by {by:.1} m"),
            State::Height => format!("The height jumped by {by:.1} m"),
            State::HorizontalVelocity => format!("The horizontal velocity jumped by {by:.1} m/s"),
            State::VerticalVelocity => format!("The vertical velocity jumped by {by:.1} m/s"),
            State::Heading => format!("The heading jumped by {:.0} degrees", by.to_degrees()),
        };
        Self {
            time,
            duration: 0.0,
            kind: EventKind::Reset { of, by },
            text,
        }
    }
}

impl Flight {
    /// A flight of `autopilot` of which nothing is known but when it was `logged`.
    pub const fn unknown(autopilot: Autopilot, logged: Span) -> Self {
        const NOTHING: Series = Series::new();
        Self {
            autopilot,
            version: None,
            board: None,
            is_local: false,
            logged,
            airborne: None,
            innovations: Vec::new(),
            refusals: Vec::new(),
            has_events: false,
            events: Vec::new(),
            vibrations: Vec::new(),
            computed_vibration: Series::new(),
            biases: Vec::new(),
            magnetic_strengths: Vec::new(),
            throttle: NOTHING,
            current: NOTHING,
            height: NOTHING,
            velocity: [NOTHING; 3],
            gnss: Vec::new(),
            gnss_delay: None,
            streams: Vec::new(),
            losses: Vec::new(),
            damage: Damage {
                skipped_bytes: 0,
                cut_short: false,
            },
        }
    }
}

/// The times in which a yes-or-no quantity was yes, which is any number but 0. Each lasts until the first no after it,
/// or until `end`.
pub(super) fn spans_of(is_on: &Series, end: f64) -> Vec<Span> {
    let mut spans = Vec::new();
    let mut since = None;
    for (time, number) in is_on.points() {
        match (since, number != 0.0) {
            (None, true) => since = Some(time),
            (Some(start), false) => {
                spans.push(Span { start, end: time });
                since = None;
            }
            _ => {}
        }
    }
    if let Some(start) = since {
        spans.push(Span { start, end });
    }
    spans
}

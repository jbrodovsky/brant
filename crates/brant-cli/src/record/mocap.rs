//! The optional OptiTrack input of a hardware recording.

use std::net::SocketAddrV4;

use brant_drivers::opti_track::{Config, Connection, Hall, NoPose, Up};
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{Geodetic, LatitudeLongitude, Micros, SensorEvent, SourceId, Vec3};

use super::{RecordError, devices::described};
use crate::config::{MocapConfig, MocapUp};

/// The source of both the position and heading measured by the cameras.
pub(super) const CAMERA: SourceId = SourceId(1);

/// The most frames that we read before the other devices get a turn.
const MAX_FRAMES: usize = 32;

pub(super) struct Mocap {
    connection: Connection,
    pose_problem: Option<NoPose>,
}

impl Mocap {
    pub(super) fn open(config: &MocapConfig) -> Result<Self, RecordError> {
        let driver = driver_config(config)?;
        let motive = SocketAddrV4::new(config.motive, config.motive_port);
        let connection = Connection::open_at(config.interface, motive, driver)
            .map_err(|error| refused(format!("interface {}: {error}", config.interface)))?;
        Ok(Self {
            connection,
            pose_problem: None,
        })
    }

    /// Adds the pose measurements, using the same clock as the GNSS receiver and IMU.
    pub(super) fn read(&mut self, now: &impl Fn() -> Micros, events: &mut Vec<SensorEvent>) {
        for _ in 0..MAX_FRAMES {
            let Some(report) = self.connection.receive(now()) else {
                break;
            };
            self.pose_problem = report.pose.err();
            events.extend(report.events());
        }
    }

    pub(super) fn problem(&self, now: Micros) -> Option<String> {
        if let Some(problem) = self.connection.problem() {
            return Some(problem.to_owned());
        }
        if let Some((major, minor)) = self.connection.driver().too_new() {
            return Some(format!(
                "Motive sends NatNet {major}.{minor}. Choose unicast to ask for an older version"
            ));
        }
        described(self.connection.state(now))
            .or(match self.pose_problem {
                Some(NoPose::NotSeen) => Some("the cameras don't see the vehicle's markers"),
                Some(NoPose::NotSent) => Some("Motive doesn't send the configured rigid body"),
                Some(NoPose::Broken) => Some("the pose from Motive is invalid"),
                None => None,
            })
            .map(str::to_owned)
    }
}

fn refused(problem: impl Into<String>) -> RecordError {
    RecordError::Setting {
        section: "[mocap]",
        problem: problem.into(),
    }
}

fn driver_config(config: &MocapConfig) -> Result<Config, RecordError> {
    let degrees = Angle::new::<degree>;
    let metres = Length::new::<meter>;
    let place = LatitudeLongitude {
        latitude: degrees(config.latitude_deg),
        longitude: degrees(config.longitude_deg),
    };
    let origin = Geodetic::new(place, metres(config.height_m))
        .map_err(|error| refused(format!("latitude_deg, longitude_deg or height_m: {error}")))?;
    if !config.x_axis_deg.is_finite() {
        return Err(refused("x_axis_deg: it must be finite"));
    }
    if config.motive_port == 0 {
        return Err(refused("motive_port: it must be more than zero"));
    }
    if config.lever_arm_m.iter().any(|value| !value.is_finite()) {
        return Err(refused("lever_arm_m: it must be finite"));
    }
    for (key, sigma) in [
        ("position_sigma_m", config.position_sigma_m),
        ("heading_sigma_deg", config.heading_sigma_deg),
    ] {
        if !sigma.is_finite() || sigma <= 0.0 {
            return Err(refused(format!("{key}: it must be finite and more than zero")));
        }
    }
    let up = match config.up {
        MocapUp::Y => Up::Y,
        MocapUp::Z => Up::Z,
    };
    Ok(Config {
        rigid_body: config.rigid_body,
        source: CAMERA,
        hall: Hall::new(origin, degrees(config.x_axis_deg), up),
        lever_arm: Vec3::from_si(config.lever_arm_m.into()),
        position_sigma: metres(config.position_sigma_m),
        heading_sigma: degrees(config.heading_sigma_deg),
    })
}

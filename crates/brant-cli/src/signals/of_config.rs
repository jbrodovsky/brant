//! The control loops of the vehicle in a config, before anything runs.

use std::path::{Path, PathBuf};

use brant_flight::ControlFault;
use serde::Deserialize;
use strapdown::NavError;

use super::LoopRecord;
use crate::config::{
    BoatKind, ConfigError, ControllerConfig, ControllerKind, RobotKind, VehicleKind, from_toml, text_of,
};
use crate::{drive, fly};

/// Why there are no control loops to show.
#[derive(Debug, thiserror::Error)]
pub enum LoopsError {
    /// The file can't be read, or its vehicle or controller isn't one that Brant knows.
    #[error(transparent)]
    Config(#[from] ConfigError),
    /// Nothing says which vehicle it is, as in the config of a replay.
    #[error("{}: [vehicle]: there is no `kind`, and only a simulated vehicle has control loops", .0.display())]
    NoVehicle(PathBuf),
    /// An aircraft without a controller.
    #[error("{}: [controller]: there is no `kind`, and an aircraft needs one", .0.display())]
    NoController(PathBuf),
    /// The vehicle can't be made. That is a mistake in Brant.
    #[error("[vehicle]: {0}")]
    Vehicle(#[from] ControlFault),
    /// The wheels of the robot can't be made. That is a mistake in Brant, too.
    #[error("[vehicle]: {0}")]
    Wheels(#[from] NavError),
}

/// What decides on the control loops. The rest of the file can be wrong or unfinished.
#[derive(Debug, Deserialize)]
struct Parts {
    vehicle: Option<Vehicle>,
    controller: Option<ControllerConfig>,
}

#[derive(Debug, Deserialize)]
struct Vehicle {
    kind: Kind,
}

/// One of `brant fly`, `brant sail` or `brant drive`.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(
    untagged,
    expecting = "expected `multirotor`, `fixed-wing`, `two-propellers` or `differential-drive`"
)]
enum Kind {
    Aircraft(VehicleKind),
    Boat(BoatKind),
    Robot(RobotKind),
}

/// The control loops of the vehicle in the config file at `path`, as `/extra/loops` has them once it runs.
///
/// # Errors
///
/// Returns a [`LoopsError`] if the file can't be read, or if it doesn't say which vehicle it is or which controller an aircraft has.
/// Nothing else in it is checked.
pub fn loops_of(path: &Path) -> Result<Vec<LoopRecord>, LoopsError> {
    let parts: Parts = from_toml(path, &text_of(path)?)?;
    let vehicle = parts.vehicle.ok_or_else(|| LoopsError::NoVehicle(path.to_owned()))?;
    let controller = |controller: Option<ControllerConfig>| -> Result<ControllerKind, LoopsError> {
        let ControllerConfig { kind } = controller.ok_or_else(|| LoopsError::NoController(path.to_owned()))?;
        Ok(kind)
    };
    Ok(match vehicle.kind {
        Kind::Aircraft(kind) => fly::loops::of_an_aircraft(kind, controller(parts.controller)?)?,
        Kind::Boat(BoatKind::TwoPropellers) => fly::loops::of_a_boat()?,
        Kind::Robot(RobotKind::DifferentialDrive) => drive::pilot::loops()?,
    })
}

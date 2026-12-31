//! The sensors of a robot in rooms, from its config.

use brant_world::{LidarConfig, MotionSensors};
use strapdown_physics::ImuErrors;

use super::DriveError;
use crate::config::{LidarModel, SensorsConfig};
use crate::fly::FlightError;
use crate::fly::sensors::{both_odometry_errors, only_imu_errors};

/// The single optional IMU of a drive replay, if `[sensors]` names one. Also validates `[sensors.tags]` if present.
pub(super) fn imu(config: &SensorsConfig) -> Result<Option<ImuErrors>, DriveError> {
    check_tags(config)?;
    only_imu_errors(&config.imu).map_err(refused)
}

/// Validates `[sensors.tags]` if present.
pub(super) fn check_tags(config: &SensorsConfig) -> Result<(), DriveError> {
    if let Some(tags) = &config.tags {
        crate::tags::tag_locator(tags).map_err(|error| DriveError::Sensor {
            section: "[sensors.tags]".to_owned(),
            problem: error.to_string(),
        })?;
    }
    Ok(())
}

/// What shows the robot how it moves.
pub(super) fn motion(config: &SensorsConfig) -> Result<MotionSensors, DriveError> {
    refuse_unused(config)?;
    check_tags(config)?;
    if config.odometry.is_empty() {
        return Err(problem(
            "odometry: a drive needs it, from wheels or a camera, because a robot with only an IMU gets lost. Add \
             `[[sensors.odometry]]`, or `[[odometry]]` in a file of its own",
        ));
    }
    Ok(MotionSensors {
        imu: only_imu_errors(&config.imu).map_err(refused)?,
        odometry: both_odometry_errors(&config.odometry).map_err(refused)?,
    })
}

/// The lidar, which a robot can't do without.
pub(super) fn lidar(config: &SensorsConfig) -> Result<LidarConfig, DriveError> {
    let lidar = config.lidar.ok_or_else(|| {
        problem("lidar: a drive needs one, because the robot maps the rooms with it. Add `[sensors.lidar]`, or `[lidar]` in a file of its own")
    })?;
    Ok(match lidar.model {
        LidarModel::Small => LidarConfig::small(),
        LidarModel::Ld19 => LidarConfig::ld19(),
    })
}

/// Refuses the sensors that a robot in rooms has no use for yet, so that nobody believes that they help.
fn refuse_unused(config: &SensorsConfig) -> Result<(), DriveError> {
    let unused = [
        ("gnss", config.gnss.is_some()),
        ("baro", config.baro.is_some()),
        ("mag", config.mag.is_some()),
        ("airspeed", config.airspeed.is_some()),
        ("range", config.range.is_some()),
        ("camera", config.camera.is_some()),
    ];
    match unused.iter().find(|(_, is_there)| *is_there) {
        Some((name, _)) => Err(problem(&format!("{name}: a robot in rooms can't use one yet"))),
        None => Ok(()),
    }
}

fn problem(problem: &str) -> DriveError {
    DriveError::Sensor {
        section: "[sensors]".to_owned(),
        problem: problem.to_owned(),
    }
}

/// The error of a drive for one that the sensors of a flight share with it.
fn refused(error: FlightError) -> DriveError {
    match error {
        FlightError::Setting { section, problem } => DriveError::Sensor { section, problem },
        other => problem(&other.to_string()),
    }
}

//! The sensors of a robot, from its config.

use brant::world::{GnssReceiver, LidarConfig, Magnetometer, MotionSensors};
use strapdown::Geodetic;
use strapdown_cli::magnetic_field::earth_magnetic_field;
use strapdown_physics::ImuErrors;

use super::DriveError;
use crate::config::{Date, GnssConfig, LidarModel, MagConfig, SensorsConfig};
use crate::fly::FlightError;
use crate::fly::sensors::{both_odometry_errors, gnss_delay, gnss_errors, mag_errors, only_imu_errors};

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
///
/// A magnetometer needs to know the Earth's field at the `origin` of the drive on that `date`.
pub(super) fn motion(
    config: &SensorsConfig,
    origin: Option<&Geodetic>,
    date: Option<Date>,
) -> Result<MotionSensors, DriveError> {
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
        gnss: config.gnss.as_ref().map(receiver).transpose()?,
        mag: (config.mag.as_ref())
            .map(|mag| magnetometer(mag, origin, date))
            .transpose()?,
    })
}

/// The GNSS receiver, of which a robot has at most one.
fn receiver(config: &GnssConfig) -> Result<GnssReceiver, DriveError> {
    let receiver = GnssReceiver {
        errors: gnss_errors(config).map_err(refused)?,
        delay: gnss_delay(config).map_err(refused)?,
    };
    if config.receivers > 1 {
        return Err(DriveError::Sensor {
            section: "[sensors.gnss]".to_owned(),
            problem: "receivers: a drive can use only one yet".to_owned(),
        });
    }
    Ok(receiver)
}

/// The magnetometer, in the field that the World Magnetic Model has for that place and day.
fn magnetometer(config: &MagConfig, origin: Option<&Geodetic>, date: Option<Date>) -> Result<Magnetometer, DriveError> {
    let refuse = |problem: &str| DriveError::Sensor {
        section: "[sensors.mag]".to_owned(),
        problem: problem.to_owned(),
    };
    let origin = origin.ok_or_else(|| {
        refuse(
            "a magnetometer shows where north is, but this drive is in a local frame, and nobody knows where north is in that. Set \
             `frame = \"geodetic\"` in `[navigation]`, and say in `[navigation.origin]` where the origin of the floor plan is. \
             Or remove `[sensors.mag]`",
        )
    })?;
    let date = date.ok_or_else(|| {
        refuse("it needs the day of the drive, because the Earth's field changes. Set `date` in `[source]`, such as 2026-06-21")
    })?;
    let field = earth_magnetic_field(&origin.to_ecef(), date).map_err(|error| refuse(&error.to_string()))?;
    Ok(Magnetometer {
        errors: mag_errors(config).map_err(refused)?,
        field,
    })
}

/// Refuses GNSS for a robot that is nowhere on the Earth.
pub(super) fn check_gnss(motion: &MotionSensors, is_on_the_earth: bool) -> Result<(), DriveError> {
    if motion.gnss.is_none() || is_on_the_earth {
        return Ok(());
    }
    Err(DriveError::Sensor {
        section: "[sensors.gnss]".to_owned(),
        problem: "a receiver says where on the Earth the robot is, but this drive is in a local frame, which is nowhere there. Set \
                  `frame = \"geodetic\"` in `[navigation]`, and say in `[navigation.origin]` where the origin of the floor plan is. \
                  Or remove `[sensors.gnss]`: a drive needs no GNSS"
            .to_owned(),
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

/// Refuses the sensors that a robot has no use for yet, so that nobody believes that they help.
fn refuse_unused(config: &SensorsConfig) -> Result<(), DriveError> {
    if config.baro.is_some() {
        return Err(problem(
            "baro: a robot has no use for one, because it drives on level ground and its height doesn't change",
        ));
    }
    let unused = [
        ("airspeed", config.airspeed.is_some()),
        ("range", config.range.is_some()),
        ("camera", config.camera.is_some()),
    ];
    match unused.iter().find(|(_, is_there)| *is_there) {
        Some((name, _)) => Err(problem(&format!("{name}: a robot can't use one yet"))),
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
pub(super) fn refused(error: FlightError) -> DriveError {
    match error {
        FlightError::Setting { section, problem } => DriveError::Sensor { section, problem },
        other => problem(&other.to_string()),
    }
}

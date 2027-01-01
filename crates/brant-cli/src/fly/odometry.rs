//! What `[mavlink.odometry]` means for the vehicle.

use brant::mavlink::{
    Direction, OdometryErrors, OdometryOrigin, OdometrySensor, OdometrySettings, OdometryStart, Origin,
};

use super::error::{FlightError, Section};
use crate::config::{AxisDirection, MavlinkConfig, OdometryConfig, OdometryMountingConfig, OdometryStartConfig};

/// Refuses an origin that the vehicle can't have: on the Earth it needs one, and in a local frame it has that of the frame.
pub(crate) fn check_origin(mavlink: &MavlinkConfig, is_local: bool) -> Result<(), FlightError> {
    let Some(config) = &mavlink.odometry else {
        return Ok(());
    };
    let problem = match (origin(config)?, is_local) {
        (OdometryOrigin::Geodetic(_), true) => {
            "latitude_deg: it is a place on the Earth, and a vehicle in a local frame is nowhere there. Remove it, \
             `longitude_deg` and `height_m`: the messages count from the origin of the frame then"
        }
        (OdometryOrigin::Local, false) => {
            "latitude_deg: a vehicle on the Earth needs the place from which the messages count. Add it, `longitude_deg` and \
             `height_m`"
        }
        _ => return Ok(()),
    };
    Err(section().refuse(problem))
}

pub(super) fn settings(config: &OdometryConfig) -> Result<OdometrySettings, FlightError> {
    Ok(OdometrySettings {
        origin: origin(config)?,
        start: config.start.as_ref().map(start),
        sensor: sensor(&config.sensor),
        errors: OdometryErrors {
            position_m: config.position_sigma_m,
            velocity_m_s: config.velocity_sigma_m_s,
            attitude_deg: config.attitude_sigma_deg,
            drift: config.drift_percent / 100.0,
        },
        is_level: config.gravity_aligned,
        later_s: config.later_s,
    })
}

fn section() -> Section {
    Section::new("[mavlink.odometry]")
}

fn origin(config: &OdometryConfig) -> Result<OdometryOrigin, FlightError> {
    match (config.latitude_deg, config.longitude_deg, config.height_m) {
        (None, None, None) => Ok(OdometryOrigin::Local),
        (Some(latitude_deg), Some(longitude_deg), Some(height_m)) => Ok(OdometryOrigin::Geodetic(Origin {
            latitude_deg,
            longitude_deg,
            height_m,
        })),
        _ => Err(section().refuse("latitude_deg, longitude_deg and height_m: there have to be all three or none")),
    }
}

fn start(config: &OdometryStartConfig) -> OdometryStart {
    OdometryStart {
        position_ned_m: [config.north_m, config.east_m, -config.up_m],
        heading_deg: config.heading_deg,
    }
}

const fn sensor(config: &OdometryMountingConfig) -> OdometrySensor {
    OdometrySensor {
        position_frd_m: [config.forward_m, config.right_m, config.down_m],
        x_axis: direction(config.x_axis),
        z_axis: direction(config.z_axis),
        turned_deg: [config.roll_deg, config.pitch_deg, config.heading_deg],
    }
}

const fn direction(axis: AxisDirection) -> Direction {
    match axis {
        AxisDirection::Ahead => Direction::Ahead,
        AxisDirection::Back => Direction::Back,
        AxisDirection::Right => Direction::Right,
        AxisDirection::Left => Direction::Left,
        AxisDirection::Up => Direction::Up,
        AxisDirection::Down => Direction::Down,
    }
}

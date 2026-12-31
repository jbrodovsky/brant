//! What the estimator believes of its start: from `[start_uncertainty]` in a config to the standard deviations of strapdown.

use strapdown::StartSigmas;
use strapdown::uom::si::acceleration::meter_per_second_squared;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, MagneticFluxDensity, Velocity};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::magnetic_flux_density::microtesla;
use strapdown::uom::si::velocity::meter_per_second;

use super::error::{FlightError, Section};
use super::world::start_sigmas;
use crate::config::StartUncertaintyConfig;

/// That of a flight that begins in the air.
pub(super) fn in_the_air(config: &StartUncertaintyConfig) -> Result<StartSigmas, FlightError> {
    sigmas(config)
}

/// That of a vehicle that waits on the Earth. It finds out where it is and how it stands, but its sensors have biases.
pub(super) fn at_rest(config: &StartUncertaintyConfig) -> Result<StartSigmas, FlightError> {
    refuse_stated(
        &[
            ("position_m", config.position_m),
            ("velocity_m_s", config.velocity_m_s),
            ("tilt_deg", config.tilt_deg),
            ("heading_deg", config.heading_deg),
        ],
        "it is for legs, which begin in the air. A vehicle that waits for a mission measures this itself",
    )?;
    sigmas(config)
}

/// That of a multirotor that waits in a local frame.
pub(super) fn in_a_room(config: &StartUncertaintyConfig) -> Result<StartSigmas, FlightError> {
    refuse_stated(
        &[("mag_bias_ut", config.mag_bias_ut)],
        "a vehicle in a local frame has no magnetometer",
    )?;
    at_rest(config)
}

/// That of a boat in a local frame.
pub(super) fn in_a_harbour(config: &StartUncertaintyConfig) -> Result<StartSigmas, FlightError> {
    refuse_stated(
        &[
            ("accel_bias_m_s2", config.accel_bias_m_s2),
            ("gyro_bias_rad_s", config.gyro_bias_rad_s),
            ("baro_bias_m", config.baro_bias_m),
        ],
        "the navigation of a boat in a local frame has no such state to start with",
    )?;
    in_a_room(config)
}

fn refuse_stated(keys: &[(&str, Option<f64>)], problem: &str) -> Result<(), FlightError> {
    keys.iter()
        .find(|(_, number)| number.is_some())
        .map_or(Ok(()), |(key, _)| {
            Err(Section::new("[start_uncertainty]").refuse(format!("{key}: {problem}")))
        })
}

fn sigmas(config: &StartUncertaintyConfig) -> Result<StartSigmas, FlightError> {
    let usual = start_sigmas();
    let section = Section::new("[start_uncertainty]");
    let stated = |key: &str, number: Option<f64>| match number {
        Some(number) if !(number.is_finite() && number > 0.0) => {
            Err(section.refuse(format!("{key}: it must be more than zero")))
        }
        number => Ok(number),
    };
    Ok(StartSigmas {
        position: stated("position_m", config.position_m)?.map_or(usual.position, Length::new::<meter>),
        velocity: stated("velocity_m_s", config.velocity_m_s)?
            .map_or(usual.velocity, Velocity::new::<meter_per_second>),
        tilt: stated("tilt_deg", config.tilt_deg)?.map_or(usual.tilt, Angle::new::<degree>),
        heading: stated("heading_deg", config.heading_deg)?.map_or(usual.heading, Angle::new::<degree>),
        accel_bias: stated("accel_bias_m_s2", config.accel_bias_m_s2)?
            .map_or(usual.accel_bias, Acceleration::new::<meter_per_second_squared>),
        gyro_bias: stated("gyro_bias_rad_s", config.gyro_bias_rad_s)?
            .map_or(usual.gyro_bias, AngularVelocity::new::<radian_per_second>),
        baro_bias: stated("baro_bias_m", config.baro_bias_m)?.map_or(usual.baro_bias, Length::new::<meter>),
        mag_bias: stated("mag_bias_ut", config.mag_bias_ut)?
            .map_or(usual.mag_bias, MagneticFluxDensity::new::<microtesla>),
    })
}

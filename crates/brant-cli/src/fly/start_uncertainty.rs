//! What the estimator believes of its start: from `[start_uncertainty]` in a config to the standard deviations of strapdown.

use brant_flight::LocalPose;
use strapdown::uom::si::acceleration::meter_per_second_squared;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, MagneticFluxDensity, Velocity};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::magnetic_flux_density::microtesla;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::{InsNoise, Micros, StartSigmas, earth_rate};

use super::error::{FlightError, Section};
use super::world::start_sigmas;
use crate::config::{ImuConfig, SensorsConfig, StartUncertaintyConfig};

/// That of a flight that begins in the air.
pub(super) fn in_the_air(config: &StartUncertaintyConfig) -> Result<StartSigmas, FlightError> {
    sigmas(config)
}

/// What of its start something shows a vehicle that waits. It is told the rest.
#[derive(Clone, Copy, Debug)]
pub(super) struct Shown {
    pub(super) position: bool,
    pub(super) heading: bool,
}

impl Shown {
    /// What the `sensors` show on the Earth, and whether another program sends positions.
    pub(super) const fn on_the_earth(sensors: &SensorsConfig, positions_from_outside: bool) -> Self {
        Self {
            position: sensors.gnss.is_some() || positions_from_outside,
            heading: sensors.mag.is_some(),
        }
    }

    /// Both or nothing, as in a local frame.
    pub(super) const fn all(is_shown: bool) -> Self {
        Self {
            position: is_shown,
            heading: is_shown,
        }
    }
}

/// How uncertain a heading is of which nothing is known: every direction is as likely as any other.
pub(super) fn unknown_heading() -> Angle {
    Angle::new::<degree>(180.0 / 3.0_f64.sqrt())
}

/// For so long a vehicle that looks for north may stand.
pub(super) const LONGEST_SEARCH: Micros = Micros(600_000_000);

/// Whether an IMU at rest shows north by the rotation of the Earth, to `limit` or 30 degrees, before the [`LONGEST_SEARCH`] is over.
/// That takes a good gyroscope, whose bias is no more than `gyro_bias` while it waits.
pub(super) fn finds_north(noise: &InsNoise, gyro_bias: AngularVelocity, latitude: Angle, limit: Angle) -> bool {
    let along_the_ground = earth_rate().norm().value * latitude.value.cos();
    let off = gyro_bias
        .value
        .hypot(noise.gyro.si() / LONGEST_SEARCH.as_seconds().sqrt());
    off <= limit.min(Angle::new::<degree>(30.0)).value * along_the_ground
}

/// That of a vehicle that waits on the Earth. Its sensors have biases, and what they don't show it is told. If it isn't told a heading,
/// that is unknown. The gyroscopes of its `imus` may be better than usual.
pub(super) fn at_rest(
    config: &StartUncertaintyConfig,
    shown: Shown,
    imus: &[ImuConfig],
) -> Result<StartSigmas, FlightError> {
    refuse_measured(config, shown)?;
    let mut start = sigmas(config)?;
    if !shown.heading && config.heading_deg.is_none() {
        start.heading = unknown_heading();
    }
    if config.gyro_bias_rad_s.is_none() && !imus.is_empty() {
        let largest = imus.iter().map(ImuConfig::gyro_bias_at_rest).fold(0.0, f64::max);
        start.gyro_bias = AngularVelocity::new::<radian_per_second>(largest);
    }
    Ok(start)
}

/// Refuses numbers for what the vehicle measures.
fn refuse_measured(config: &StartUncertaintyConfig, shown: Shown) -> Result<(), FlightError> {
    refuse_stated(
        &[
            ("position_m", config.position_m.filter(|_| shown.position)),
            ("velocity_m_s", config.velocity_m_s),
            ("tilt_deg", config.tilt_deg),
            ("heading_deg", config.heading_deg.filter(|_| shown.heading)),
        ],
        "it is for legs, which begin in the air. A vehicle that waits for a mission measures this itself",
    )
}

/// That of a multirotor that waits in a local frame.
pub(super) fn in_a_room(config: &StartUncertaintyConfig, shown: Shown) -> Result<StartSigmas, FlightError> {
    refuse_stated(
        &[("mag_bias_ut", config.mag_bias_ut)],
        "a vehicle in a local frame has no magnetometer",
    )?;
    refuse_measured(config, shown)?;
    sigmas(config)
}

/// That of a boat in a local frame.
pub(super) fn in_a_harbour(config: &StartUncertaintyConfig, shown: Shown) -> Result<StartSigmas, FlightError> {
    refuse_stated(
        &[
            ("accel_bias_m_s2", config.accel_bias_m_s2),
            ("gyro_bias_rad_s", config.gyro_bias_rad_s),
            ("baro_bias_m", config.baro_bias_m),
        ],
        "the navigation of a boat in a local frame has no such state to start with",
    )?;
    in_a_room(config, shown)
}

/// `pose` as uncertain as the config says. In a local frame, somebody measures it out, so it is good to 1 cm and 1 degree otherwise.
pub(super) fn told(config: &StartUncertaintyConfig, pose: LocalPose) -> LocalPose {
    LocalPose {
        position_sigma: config.position_m.map_or(pose.position_sigma, Length::new::<meter>),
        heading_sigma: config.heading_deg.map_or(pose.heading_sigma, Angle::new::<degree>),
        ..pose
    }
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

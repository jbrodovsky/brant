//! From `[arming]` and `[failsafe]` in a config to the limits of the commander.

use brant_flight::LostLimits;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::{Angle, Length, Velocity};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::{HealthLimits, Micros};

use super::error::{FlightError, Section};
use crate::config::{ArmingConfig, FailsafeConfig};

/// The numbers of a section, for each part of the state. `None` where it says nothing.
struct Stated {
    section: Section,
    position_m: Option<f64>,
    height_m: Option<f64>,
    velocity_m_s: Option<f64>,
    tilt_deg: Option<f64>,
    heading_deg: Option<f64>,
}

impl Stated {
    fn in_arming(config: &ArmingConfig) -> Self {
        Self {
            section: Section::new("[arming]"),
            position_m: config.position_m,
            height_m: config.height_m,
            velocity_m_s: config.velocity_m_s,
            tilt_deg: config.tilt_deg,
            heading_deg: config.heading_deg,
        }
    }

    fn in_failsafe(config: &FailsafeConfig) -> Self {
        Self {
            section: Section::new("[failsafe]"),
            position_m: config.position_m,
            height_m: config.height_m,
            velocity_m_s: config.velocity_m_s,
            tilt_deg: config.tilt_deg,
            heading_deg: config.heading_deg,
        }
    }

    fn number(&self, key: &str, number: Option<f64>) -> Result<Option<f64>, FlightError> {
        number
            .map(|number| self.section.more_than_zero(key, number))
            .transpose()
    }

    /// The limits of the vehicle, but for those that the section says.
    fn or(&self, usual: &HealthLimits) -> Result<HealthLimits, FlightError> {
        Ok(HealthLimits {
            position: self
                .number("position_m", self.position_m)?
                .map_or(usual.position, Length::new::<meter>),
            height: self
                .number("height_m", self.height_m)?
                .map_or(usual.height, Length::new::<meter>),
            velocity: self
                .number("velocity_m_s", self.velocity_m_s)?
                .map_or(usual.velocity, Velocity::new::<meter_per_second>),
            tilt: self
                .number("tilt_deg", self.tilt_deg)?
                .map_or(usual.tilt, Angle::new::<degree>),
            heading: self
                .number("heading_deg", self.heading_deg)?
                .map_or(usual.heading, Angle::new::<degree>),
            ..*usual
        })
    }
}

/// From when on a vehicle doesn't set out, and from when on it is lost: the usual limits of the vehicle, but for those that the
/// config says.
pub(crate) fn limits(
    arming: &ArmingConfig,
    failsafe: &FailsafeConfig,
    (health, lost): (HealthLimits, LostLimits),
) -> Result<(HealthLimits, LostLimits), FlightError> {
    let (stated_to_set_out, stated_to_go_on) = (Stated::in_arming(arming), Stated::in_failsafe(failsafe));
    let to_set_out = stated_to_set_out.or(&health)?;
    let to_go_on = stated_to_go_on.or(&lost.uncertainty)?;
    check_order([&stated_to_set_out, &stated_to_go_on], [&to_set_out, &to_go_on])?;
    let lasting = match failsafe.lasting_s {
        None => lost.lasting,
        Some(seconds) => lasting(seconds)?,
    };
    Ok((
        to_set_out,
        LostLimits {
            uncertainty: to_go_on,
            lasting,
        },
    ))
}

fn lasting(seconds: f64) -> Result<Micros, FlightError> {
    let section = Section::new("[failsafe]");
    let seconds = section.more_than_zero("lasting_s", seconds)?;
    Micros::from_seconds(seconds)
        .filter(|lasting| *lasting > Micros(0))
        .ok_or_else(|| section.refuse("lasting_s: it must be at least a microsecond, and no longer than a clock runs"))
}

/// Refuses a vehicle that could set out and would be lost at once. The usual limits of a vehicle aren't questioned.
fn check_order([set_out, go_on]: [&Stated; 2], [to_set_out, to_go_on]: [&HealthLimits; 2]) -> Result<(), FlightError> {
    let is_stated = |key: fn(&Stated) -> Option<f64>| key(set_out).is_some() || key(go_on).is_some();
    let out_of_order = [
        (
            "position_m",
            is_stated(|stated| stated.position_m) && to_set_out.position > to_go_on.position,
        ),
        (
            "height_m",
            is_stated(|stated| stated.height_m) && to_set_out.height > to_go_on.height,
        ),
        (
            "velocity_m_s",
            is_stated(|stated| stated.velocity_m_s) && to_set_out.velocity > to_go_on.velocity,
        ),
        (
            "tilt_deg",
            is_stated(|stated| stated.tilt_deg) && to_set_out.tilt > to_go_on.tilt,
        ),
        (
            "heading_deg",
            is_stated(|stated| stated.heading_deg) && to_set_out.heading > to_go_on.heading,
        ),
    ];
    out_of_order.iter().find(|(_, is_wrong)| *is_wrong).map_or(Ok(()), |(key, _)| {
        let problem = format!(
            "{key}: it is less than in `[arming]`, so the vehicle would set out and be lost at once. Say both, with the larger \
             number here"
        );
        Err(Section::new("[failsafe]").refuse(problem))
    })
}

/// The same for a robot on wheels, which has no height and doesn't lean.
pub(crate) fn limits_of_a_robot(
    arming: &ArmingConfig,
    failsafe: &FailsafeConfig,
    usual: (HealthLimits, LostLimits),
) -> Result<(HealthLimits, LostLimits), FlightError> {
    let on_wheels = "a robot on wheels stays level on its floor, so it has no such limit. Remove it";
    let unused = [
        ("[arming]", "height_m", arming.height_m, on_wheels),
        ("[arming]", "tilt_deg", arming.tilt_deg, on_wheels),
        ("[failsafe]", "height_m", failsafe.height_m, on_wheels),
        ("[failsafe]", "tilt_deg", failsafe.tilt_deg, on_wheels),
        (
            "[arming]",
            "most_imu_noise",
            arming.most_imu_noise,
            "a robot on wheels doesn't measure the noise of its IMU. Remove it",
        ),
    ];
    for (section, key, number, problem) in unused {
        if number.is_some() {
            return Err(Section::new(section).refuse(format!("{key}: {problem}")));
        }
    }
    limits(arming, failsafe, usual)
}

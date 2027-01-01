//! The parts of the autopilot that a config chooses: the path law and the attitude controller.

use std::f64::consts::FRAC_PI_2;

use brant_flight::PathLaws;
use brant_flight::orientate::vehicle::path::{IntegralLineOfSight, LineOfSight, PurePursuit, VectorField};

pub(super) use brant_board::{AnyAttitudeLaw, AnyCourseLaw};

use super::error::{FlightError, Section};
use crate::config::GuidanceConfig;

/// The law that `config` asks for. A setting that it doesn't have comes from `defaults`.
pub(super) fn course_law(config: &GuidanceConfig, defaults: &PathLaws) -> Result<AnyCourseLaw, FlightError> {
    let section = Section::new("[guidance]");
    // The laws refuse such a number too, but don't say which one it was.
    let setting = |key: &str, number: Option<f64>, default: f64| {
        number.map_or(Ok(default), |number| section.more_than_zero(key, number))
    };
    let law = match *config {
        GuidanceConfig::VectorField {
            approach_angle_deg,
            gain_per_m,
        } => {
            let default = &defaults.vector_field;
            let angle = approach_angle_deg.map(f64::to_radians);
            let angle = setting("approach_angle_deg", angle, default.approach_angle())?;
            if angle > FRAC_PI_2 {
                return Err(section.refuse("approach_angle_deg: it must be 90 or less"));
            }
            let gain = setting("gain_per_m", gain_per_m, default.gain())?;
            VectorField::new(angle, gain).map(AnyCourseLaw::VectorField)
        }
        GuidanceConfig::LineOfSight { lookahead_m } => {
            let default = &defaults.line_of_sight;
            let lookahead = setting("lookahead_m", lookahead_m, default.lookahead())?;
            LineOfSight::new(lookahead).map(AnyCourseLaw::LineOfSight)
        }
        GuidanceConfig::IntegralLineOfSight {
            lookahead_m,
            integral_gain_m_s,
        } => {
            let default = &defaults.integral_line_of_sight;
            let lookahead = setting("lookahead_m", lookahead_m, default.lookahead())?;
            let gain = setting("integral_gain_m_s", integral_gain_m_s, default.integral_gain())?;
            IntegralLineOfSight::new(lookahead, gain).map(AnyCourseLaw::IntegralLineOfSight)
        }
        GuidanceConfig::PurePursuit { lookahead_m } => {
            let default = &defaults.pure_pursuit;
            let lookahead = setting("lookahead_m", lookahead_m, default.lookahead())?;
            PurePursuit::new(lookahead).map(AnyCourseLaw::PurePursuit)
        }
    };
    law.map_err(|error| section.refuse(error))
}

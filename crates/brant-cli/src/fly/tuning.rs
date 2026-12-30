//! The settings of `[guidance]` as the parameters of a ground station: read at any time, and set while the vehicle is
//! disarmed.

use brant_flight::PathLaws;
use brant_mavlink::Parameter;
use num_traits::AsPrimitive;

use super::FlightError;
use super::parts::AnyCourseLaw;
use crate::config::{GuidanceConfig, guidance_parameter};

/// The law that steers along a leg, as it was set last.
#[derive(Clone, Copy, Debug)]
pub(super) struct Tuning {
    guidance: GuidanceConfig,
    /// Where a setting comes from that `guidance` leaves out.
    defaults: PathLaws,
}

impl Tuning {
    pub(super) const fn new(guidance: GuidanceConfig, defaults: PathLaws) -> Self {
        Self { guidance, defaults }
    }

    /// The law with these settings.
    pub(super) fn law(&self) -> Result<AnyCourseLaw, FlightError> {
        AnyCourseLaw::new(&self.guidance, &self.defaults)
    }

    /// Each setting of the law under the key of the config, with the value that is in effect.
    fn settings(&self) -> Result<Vec<(&'static str, f64)>, FlightError> {
        Ok(match self.law()? {
            AnyCourseLaw::VectorField(law) => vec![
                ("approach_angle_deg", law.approach_angle().to_degrees()),
                ("gain_per_m", law.gain()),
            ],
            AnyCourseLaw::LineOfSight(law) => vec![("lookahead_m", law.lookahead())],
            AnyCourseLaw::IntegralLineOfSight(law) => vec![
                ("lookahead_m", law.lookahead()),
                ("integral_gain_m_s", law.integral_gain()),
            ],
            AnyCourseLaw::PurePursuit(law) => vec![("lookahead_m", law.lookahead())],
        })
    }

    /// What a ground station gets to see. MAVLink has single precision for it.
    pub(super) fn parameters(&self) -> Result<Vec<Parameter>, FlightError> {
        let named = |(key, value): (&str, f64)| {
            guidance_parameter(key).map(|name| Parameter {
                name,
                value: value.as_(),
                can_be_set: true,
            })
        };
        Ok(self.settings()?.into_iter().filter_map(named).collect())
    }

    /// The same with `value` for the parameter `name`. `None` if the law has no such setting, or can't work with it.
    pub(super) fn with(&self, name: &str, value: f64) -> Option<Self> {
        let key = self.settings().ok()?.into_iter().map(|(key, _)| key);
        let key = { key }.find(|key| guidance_parameter(key) == Some(name))?;
        let mut guidance = self.guidance;
        let setting = match (&mut guidance, key) {
            (GuidanceConfig::VectorField { approach_angle_deg, .. }, "approach_angle_deg") => approach_angle_deg,
            (GuidanceConfig::VectorField { gain_per_m, .. }, "gain_per_m") => gain_per_m,
            (
                GuidanceConfig::LineOfSight { lookahead_m }
                | GuidanceConfig::IntegralLineOfSight { lookahead_m, .. }
                | GuidanceConfig::PurePursuit { lookahead_m },
                "lookahead_m",
            ) => lookahead_m,
            (GuidanceConfig::IntegralLineOfSight { integral_gain_m_s, .. }, "integral_gain_m_s") => integral_gain_m_s,
            _ => return None,
        };
        *setting = Some(value);
        let tuning = Self { guidance, ..*self };
        tuning.law().is_ok().then_some(tuning)
    }
}

#[cfg(test)]
mod tests {
    use brant_flight::x500;
    use strapdown::uom::si::f64::Velocity;
    use strapdown::uom::si::velocity::meter_per_second;

    use super::*;

    fn tuning(guidance: GuidanceConfig) -> Tuning {
        let defaults = x500::path_laws(Velocity::new::<meter_per_second>(5.0)).unwrap();
        Tuning::new(guidance, defaults)
    }

    fn names(tuning: &Tuning) -> Vec<&'static str> {
        let parameters = tuning.parameters().unwrap();
        parameters.iter().map(|parameter| parameter.name).collect()
    }

    #[test]
    fn each_law_has_its_own_parameters_with_the_values_in_effect() {
        let line = tuning(GuidanceConfig::LineOfSight { lookahead_m: Some(7.5) });
        assert_eq!(
            line.parameters().unwrap(),
            [Parameter {
                name: "GUID_LOOKAHEAD",
                value: 7.5,
                can_be_set: true
            }]
        );
        let field = tuning(GuidanceConfig::VectorField {
            approach_angle_deg: Some(60.0),
            gain_per_m: None,
        });
        assert_eq!(names(&field), ["GUID_APPROACH", "GUID_GAIN"]);
        let [angle, gain] = field.parameters().unwrap()[..] else {
            panic!();
        };
        assert!((angle.value - 60.0).abs() < 1e-4, "it is in degrees, as in the config");
        assert!(gain.value > 0.0, "what the config leaves out is the default");
        let integral = tuning(GuidanceConfig::IntegralLineOfSight {
            lookahead_m: None,
            integral_gain_m_s: None,
        });
        assert_eq!(names(&integral), ["GUID_LOOKAHEAD", "GUID_INT_GAIN"]);
        assert_eq!(
            names(&tuning(GuidanceConfig::PurePursuit { lookahead_m: None })),
            ["GUID_LOOKAHEAD"]
        );
    }

    #[test]
    fn a_parameter_is_set_if_the_law_can_work_with_it() {
        let field = tuning(GuidanceConfig::VectorField {
            approach_angle_deg: None,
            gain_per_m: None,
        });
        let steeper = field.with("GUID_APPROACH", 80.0).unwrap();
        assert!((steeper.parameters().unwrap()[0].value - 80.0).abs() < 1e-4);
        assert_eq!(steeper.parameters().unwrap()[1], field.parameters().unwrap()[1]);
        assert!(field.with("GUID_APPROACH", 100.0).is_none(), "more than 90 degrees");
        assert!(field.with("GUID_GAIN", 0.0).is_none());
        assert!(field.with("GUID_LOOKAHEAD", 10.0).is_none(), "this law has none");
        assert!(field.with("NOT_THERE", 10.0).is_none());
    }
}

//! From the gains and the response in a config to those of the autopilot: what the config leaves out is that of the vehicle.

use brant_flight::otter::SteeringTuning;
use brant_flight::{AttitudeTuning, ControlFault, FixedWingResponse, MultirotorResponse, aerosonde, otter, x500};
use strapdown::nalgebra::Matrix3;
use strapdown::uom::si::f64::{Time, Velocity};
use strapdown::uom::si::time::second;
use strapdown::uom::si::velocity::meter_per_second;

use super::error::{FlightError, Section};
use super::parts::AnyAttitudeLaw;
use crate::config::{
    ControllerConfig, FixedWingResponseConfig, FlightVehicleConfig, MultirotorResponseConfig, SteeringConfig,
};

/// What an attitude controller has to fit.
pub(super) struct Limits {
    pub(super) usual: AttitudeTuning,
    pub(super) inertia_kg_m2: Matrix3<f64>,
    /// How quickly the attitude has to follow, and the key that says so.
    pub(super) response: (&'static str, Time),
    /// Whether the air damps the vehicle, too, as it does with wings.
    pub(super) has_wings: bool,
}

/// Makes the controller that `config` chooses. `geometric` and `pid` make those of the vehicle.
pub(super) fn attitude_law(
    config: &ControllerConfig,
    limits: &Limits,
    geometric: impl FnOnce(&AttitudeTuning) -> Result<AnyAttitudeLaw, ControlFault>,
    pid: impl FnOnce(&AttitudeTuning) -> Result<AnyAttitudeLaw, ControlFault>,
) -> Result<AnyAttitudeLaw, FlightError> {
    let section = Section::new("[controller]");
    let tuning = tuning(config, &limits.usual)?;
    let (key, response) = limits.response;
    tuning.check(&limits.inertia_kg_m2, response).map_err(|_| {
        section.refuse(format!(
            "attitude_gain_n_m_per_rad: {} is too low for a `{key}` of {} in `[vehicle.response]`, which takes {:.3}. The vehicle \
             has to tilt before it can move",
            tuning.attitude,
            response.get::<second>(),
            AttitudeTuning::least_attitude(&limits.inertia_kg_m2, response),
        ))
    })?;
    if !limits.has_wings {
        tuning.check_damping(&limits.inertia_kg_m2).map_err(|_| {
            section.refuse(format!(
                "rate_gain_n_m_s_per_rad: {} is too low beside the other gains. The vehicle would swing, with a damping of {:.2}, and \
                 it needs {}",
                tuning.rate,
                tuning.damping(&limits.inertia_kg_m2),
                AttitudeTuning::LEAST_DAMPING,
            ))
        })?;
    }
    let law = match config {
        ControllerConfig::Geometric { .. } => geometric(&tuning),
        ControllerConfig::Pid { .. } => pid(&tuning),
    };
    law.map_err(|fault| section.refuse(fault))
}

/// The gains that `config` states for the attitude controller, and where it states none, the `usual` ones of the vehicle.
pub(super) fn tuning(config: &ControllerConfig, usual: &AttitudeTuning) -> Result<AttitudeTuning, FlightError> {
    let section = Section::new("[controller]");
    let (attitude, rate, integral) = match *config {
        ControllerConfig::Geometric {
            attitude_gain_n_m_per_rad,
            rate_gain_n_m_s_per_rad,
        } => (attitude_gain_n_m_per_rad, rate_gain_n_m_s_per_rad, None),
        ControllerConfig::Pid {
            attitude_gain_n_m_per_rad,
            rate_gain_n_m_s_per_rad,
            integral_gain_n_m_per_rad,
        } => (
            attitude_gain_n_m_per_rad,
            rate_gain_n_m_s_per_rad,
            integral_gain_n_m_per_rad,
        ),
    };
    Ok(AttitudeTuning {
        attitude: positive(&section, "attitude_gain_n_m_per_rad", attitude, usual.attitude)?,
        rate: positive(&section, "rate_gain_n_m_s_per_rad", rate, usual.rate)?,
        integral: match config {
            ControllerConfig::Geometric { .. } => 0.0,
            ControllerConfig::Pid { .. } => {
                not_negative(&section, "integral_gain_n_m_per_rad", integral, usual.integral)?
            }
        },
    })
}

/// How quickly the multirotor of a config responds.
pub(super) fn multirotor(vehicle: &FlightVehicleConfig) -> MultirotorResponse {
    let usual = x500::response();
    let FlightVehicleConfig::Multirotor { response } = vehicle else {
        return usual;
    };
    let MultirotorResponseConfig {
        position_time_s,
        velocity_time_s,
        wind_time_s,
        approach_speed_m_s,
    } = *response;
    MultirotorResponse {
        position_time: seconds(position_time_s, usual.position_time),
        velocity_time: seconds(velocity_time_s, usual.velocity_time),
        wind_time: seconds(wind_time_s, usual.wind_time),
        approach_speed: approach_speed_m_s.map_or(usual.approach_speed, Velocity::new::<meter_per_second>),
    }
}

/// How quickly the aircraft of a config responds.
pub(super) fn fixed_wing(vehicle: &FlightVehicleConfig) -> FixedWingResponse {
    let usual = aerosonde::response();
    let FlightVehicleConfig::FixedWing { response } = vehicle else {
        return usual;
    };
    let FixedWingResponseConfig {
        course_time_s,
        height_time_s,
        airspeed_time_s,
        learning_time_s,
        climb_gain,
    } = *response;
    FixedWingResponse {
        course_time: seconds(course_time_s, usual.course_time),
        height_time: seconds(height_time_s, usual.height_time),
        airspeed_time: seconds(airspeed_time_s, usual.airspeed_time),
        learning_time: seconds(learning_time_s, usual.learning_time),
        climb_gain: climb_gain.unwrap_or(usual.climb_gain),
    }
}

/// What the autopilot calls each number of a response, and its key in a config.
const RESPONSE_KEYS: [(&str, &str); 9] = [
    ("position_time", "position_time_s"),
    ("velocity_time", "velocity_time_s"),
    ("wind_time", "wind_time_s"),
    ("approach_speed", "approach_speed_m_s"),
    ("course_time", "course_time_s"),
    ("height_time", "height_time_s"),
    ("airspeed_time", "airspeed_time_s"),
    ("learning_time", "learning_time_s"),
    ("climb_gain", "climb_gain"),
];

/// Refuses a vehicle by the key of its response that is wrong, or as a whole if it is something else.
pub(super) fn refuse(fault: ControlFault) -> FlightError {
    let key_of = |name: &str| RESPONSE_KEYS.iter().find(|(own, _)| *own == name).map(|(_, key)| *key);
    if let ControlFault::Setting(reason) = fault
        && let Some((name, rest)) = reason.split_once(' ')
        && let Some(key) = key_of(name)
    {
        let words: Vec<_> = rest
            .split(' ')
            .map(|word| key_of(word).map_or_else(|| word.to_owned(), |key| format!("`{key}`")))
            .collect();
        return Section::new("[vehicle.response]").refuse(format!("{key}: it {}", words.join(" ")));
    }
    Section::new("[vehicle]").refuse(fault)
}

/// How the boat of a config steers.
pub(super) fn steering(config: &SteeringConfig) -> Result<SteeringTuning, FlightError> {
    let section = Section::new("[vehicle.steering]");
    let usual = otter::tuning();
    let SteeringConfig {
        heading_time_s,
        turn_gain_n_m_s_per_rad,
        turn_integral_gain_n_m_per_rad,
        speed_gain_n_s_per_m,
        speed_integral_gain_n_per_m,
    } = *config;
    let usual_time = usual.heading_time.get::<second>();
    let gain = |key, stated, usual| positive(&section, key, stated, usual);
    Ok(SteeringTuning {
        heading_time: Time::new::<second>(gain("heading_time_s", heading_time_s, usual_time)?),
        turn: gain("turn_gain_n_m_s_per_rad", turn_gain_n_m_s_per_rad, usual.turn)?,
        turn_integral: not_negative(
            &section,
            "turn_integral_gain_n_m_per_rad",
            turn_integral_gain_n_m_per_rad,
            usual.turn_integral,
        )?,
        speed: gain("speed_gain_n_s_per_m", speed_gain_n_s_per_m, usual.speed)?,
        speed_integral: gain(
            "speed_integral_gain_n_per_m",
            speed_integral_gain_n_per_m,
            usual.speed_integral,
        )?,
    })
}

fn seconds(stated: Option<f64>, usual: Time) -> Time {
    stated.map_or(usual, Time::new::<second>)
}

fn positive(section: &Section, key: &str, stated: Option<f64>, usual: f64) -> Result<f64, FlightError> {
    match stated {
        Some(number) if !(number.is_finite() && number > 0.0) => {
            Err(section.refuse(format!("{key}: it must be more than zero")))
        }
        stated => Ok(stated.unwrap_or(usual)),
    }
}

fn not_negative(section: &Section, key: &str, stated: Option<f64>, usual: f64) -> Result<f64, FlightError> {
    match stated {
        Some(number) if !(number.is_finite() && number >= 0.0) => {
            Err(section.refuse(format!("{key}: it must be zero or more")))
        }
        stated => Ok(stated.unwrap_or(usual)),
    }
}

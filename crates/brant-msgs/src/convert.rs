//! From the types of `strapdown` to those of the line, and back.
//!
//! Those of the autopilot are converted in `brant::msgs`.

use strapdown::units::degree_per_hour;
use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, MagneticFluxDensity, Velocity};
use strapdown::uom::si::{acceleration, angle, angular_velocity, length, magnetic_flux_density, velocity};
use strapdown::{ExcessNoise, ImuId, ImuTrouble, Micros, Movement, SourceId};

use crate::message::{Doubt, HiddenMovement, MOST_RECEIVERS, Missing, OutsideStatus, SensorProblem};

/// Seven digits are enough for all numbers but a latitude, a longitude and those of a mission.
fn single(number: f64) -> f32 {
    strapdown::nalgebra::convert(number)
}

fn degrees(angle: Angle) -> f32 {
    single(angle.get::<angle::degree>())
}

fn degrees_per_second(rate: AngularVelocity) -> f32 {
    single(rate.get::<angular_velocity::degree_per_second>())
}

fn degrees_per_hour(rate: AngularVelocity) -> f32 {
    single(rate.get::<degree_per_hour>())
}

fn meters(length: Length) -> f32 {
    single(length.get::<length::meter>())
}

fn meters_per_second(speed: Velocity) -> f32 {
    single(speed.get::<velocity::meter_per_second>())
}

fn meters_per_second_squared(acceleration: Acceleration) -> f32 {
    single(acceleration.get::<acceleration::meter_per_second_squared>())
}

fn microteslas(field: MagneticFluxDensity) -> f32 {
    single(field.get::<magnetic_flux_density::microtesla>())
}

pub(crate) fn excess_noise(accel: f32, gyro: f32) -> ExcessNoise {
    ExcessNoise {
        accel: f64::from(accel),
        gyro: f64::from(gyro),
    }
}

impl From<strapdown::Doubt> for Doubt {
    fn from(doubt: strapdown::Doubt) -> Self {
        match doubt {
            strapdown::Doubt::Stopped { since } => Self::Stopped { since_us: since.0 },
            strapdown::Doubt::Rejected => Self::Rejected,
            strapdown::Doubt::NotMeasured { since } => Self::NotMeasured { since_us: since.0 },
            strapdown::Doubt::TooUncertain => Self::TooUncertain,
        }
    }
}

impl From<Doubt> for strapdown::Doubt {
    fn from(doubt: Doubt) -> Self {
        match doubt {
            Doubt::Stopped { since_us } => Self::Stopped {
                since: Micros(since_us),
            },
            Doubt::Rejected => Self::Rejected,
            Doubt::NotMeasured { since_us } => Self::NotMeasured {
                since: Micros(since_us),
            },
            Doubt::TooUncertain => Self::TooUncertain,
        }
    }
}

impl From<strapdown::Missing> for Missing {
    fn from(missing: strapdown::Missing) -> Self {
        match missing {
            strapdown::Missing::ImuData => Self::ImuData,
            strapdown::Missing::Moving(movement) => Self::Moving {
                accel_spread_m_s2: meters_per_second_squared(movement.accel_spread),
                accel_offset_m_s2: meters_per_second_squared(movement.accel_offset),
                gyro_spread_deg_s: degrees_per_second(movement.gyro_spread),
                gyro_mean_deg_s: degrees_per_second(movement.gyro_mean),
            },
            strapdown::Missing::ImuSilent { since } => Self::ImuSilent { since_us: since.0 },
            strapdown::Missing::HiddenMovement(movement) => Self::HiddenMovement(movement.into()),
            strapdown::Missing::Time { stood, after } => Self::Time {
                stood_us: stood.0,
                after: after.map(HiddenMovement::from),
            },
            strapdown::Missing::Fixes(problem) => Self::Fixes(problem.into()),
            strapdown::Missing::Positions { source, problem } => Self::Positions {
                source: source.0,
                problem: problem.into(),
            },
            strapdown::Missing::BaroSamples(problem) => Self::BaroSamples(problem.into()),
            strapdown::Missing::Headings { source, problem } => Self::Headings {
                source: source.0,
                problem: problem.into(),
            },
            strapdown::Missing::HeadingTooUncertain { source, sigma } => Self::HeadingTooUncertain {
                source: source.0,
                sigma_deg: degrees(sigma),
            },
            strapdown::Missing::MagneticModel => Self::MagneticModel,
            strapdown::Missing::RestartUncertainty => Self::RestartUncertainty,
            strapdown::Missing::Velocities => Self::Velocities,
            strapdown::Missing::Carrier(problem) => Self::Carrier(problem.into()),
            strapdown::Missing::GyroTooCoarse { sigma } => Self::GyroTooCoarse {
                sigma_deg: degrees(sigma),
            },
            strapdown::Missing::NotTheEarthRate { horizontal, vertical } => Self::NotTheEarthRate {
                horizontal_deg_h: degrees_per_hour(horizontal),
                vertical_deg_h: degrees_per_hour(vertical),
            },
            strapdown::Missing::HeadingHidden { sigma } => Self::HeadingHidden {
                sigma_deg: degrees(sigma),
            },
            strapdown::Missing::MagSamples(problem) => Self::MagSamples(problem.into()),
            strapdown::Missing::FieldTooWeak { sigma } => Self::FieldTooWeak {
                sigma_deg: degrees(sigma),
            },
            strapdown::Missing::MagBiasTooLarge { sigma } => Self::MagBiasTooLarge {
                sigma_deg: degrees(sigma),
            },
            strapdown::Missing::Disturbed { horizontal, vertical } => Self::Disturbed {
                horizontal_ut: microteslas(horizontal),
                vertical_ut: microteslas(vertical),
            },
            strapdown::Missing::Imu { imu, trouble } => Self::Imu {
                imu: imu.0,
                is_silent: trouble == ImuTrouble::Silent,
            },
            strapdown::Missing::TooNoisy(excess) => Self::TooNoisy {
                accel: single(excess.accel),
                gyro: single(excess.gyro),
            },
            _ => Self::Other,
        }
    }
}

impl Missing {
    /// The same in the words of `strapdown`, which can print it. `None` for [`Missing::Other`].
    pub(crate) fn as_strapdown(self) -> Option<strapdown::Missing> {
        let degrees = |number| Angle::new::<angle::degree>(f64::from(number));
        let degrees_per_second =
            |number| AngularVelocity::new::<angular_velocity::degree_per_second>(f64::from(number));
        let meters_per_second_squared =
            |number| Acceleration::new::<acceleration::meter_per_second_squared>(f64::from(number));
        let microteslas = |number| MagneticFluxDensity::new::<magnetic_flux_density::microtesla>(f64::from(number));
        Some(match self {
            Self::ImuData => strapdown::Missing::ImuData,
            Self::Moving {
                accel_spread_m_s2,
                accel_offset_m_s2,
                gyro_spread_deg_s,
                gyro_mean_deg_s,
            } => strapdown::Missing::Moving(Movement {
                accel_spread: meters_per_second_squared(accel_spread_m_s2),
                accel_offset: meters_per_second_squared(accel_offset_m_s2),
                gyro_spread: degrees_per_second(gyro_spread_deg_s),
                gyro_mean: degrees_per_second(gyro_mean_deg_s),
            }),
            Self::ImuSilent { since_us } => strapdown::Missing::ImuSilent {
                since: Micros(since_us),
            },
            Self::HiddenMovement(movement) => strapdown::Missing::HiddenMovement(movement.into()),
            Self::Time { stood_us, after } => strapdown::Missing::Time {
                stood: Micros(stood_us),
                after: after.map(strapdown::HiddenMovement::from),
            },
            Self::Fixes(problem) => strapdown::Missing::Fixes(problem.into()),
            Self::Positions { source, problem } => strapdown::Missing::Positions {
                source: SourceId(source),
                problem: problem.into(),
            },
            Self::BaroSamples(problem) => strapdown::Missing::BaroSamples(problem.into()),
            Self::Headings { source, problem } => strapdown::Missing::Headings {
                source: SourceId(source),
                problem: problem.into(),
            },
            Self::HeadingTooUncertain { source, sigma_deg } => strapdown::Missing::HeadingTooUncertain {
                source: SourceId(source),
                sigma: degrees(sigma_deg),
            },
            Self::MagneticModel => strapdown::Missing::MagneticModel,
            Self::RestartUncertainty => strapdown::Missing::RestartUncertainty,
            Self::Velocities => strapdown::Missing::Velocities,
            Self::Carrier(problem) => strapdown::Missing::Carrier(problem.into()),
            Self::GyroTooCoarse { sigma_deg } => strapdown::Missing::GyroTooCoarse {
                sigma: degrees(sigma_deg),
            },
            Self::NotTheEarthRate {
                horizontal_deg_h,
                vertical_deg_h,
            } => strapdown::Missing::NotTheEarthRate {
                horizontal: AngularVelocity::new::<degree_per_hour>(f64::from(horizontal_deg_h)),
                vertical: AngularVelocity::new::<degree_per_hour>(f64::from(vertical_deg_h)),
            },
            Self::HeadingHidden { sigma_deg } => strapdown::Missing::HeadingHidden {
                sigma: degrees(sigma_deg),
            },
            Self::MagSamples(problem) => strapdown::Missing::MagSamples(problem.into()),
            Self::FieldTooWeak { sigma_deg } => strapdown::Missing::FieldTooWeak {
                sigma: degrees(sigma_deg),
            },
            Self::MagBiasTooLarge { sigma_deg } => strapdown::Missing::MagBiasTooLarge {
                sigma: degrees(sigma_deg),
            },
            Self::Disturbed {
                horizontal_ut,
                vertical_ut,
            } => strapdown::Missing::Disturbed {
                horizontal: microteslas(horizontal_ut),
                vertical: microteslas(vertical_ut),
            },
            Self::Imu { imu, is_silent } => strapdown::Missing::Imu {
                imu: ImuId(imu),
                trouble: if is_silent {
                    ImuTrouble::Silent
                } else {
                    ImuTrouble::Disagrees
                },
            },
            Self::TooNoisy { accel, gyro } => strapdown::Missing::TooNoisy(excess_noise(accel, gyro)),
            Self::Other => return None,
        })
    }
}

impl From<strapdown::HiddenMovement> for HiddenMovement {
    fn from(movement: strapdown::HiddenMovement) -> Self {
        match movement {
            strapdown::HiddenMovement::Speed(speed) => Self::Speed {
                speed_m_s: meters_per_second(speed),
            },
            strapdown::HiddenMovement::Tilt(tilt) => Self::Tilt {
                tilt_deg: degrees(tilt),
            },
            strapdown::HiddenMovement::Distance(distance) => Self::Distance {
                distance_m: meters(distance),
            },
            strapdown::HiddenMovement::FieldChange(change) => Self::FieldChange {
                change_ut: microteslas(change),
            },
            strapdown::HiddenMovement::Turn(turn) => Self::Turn {
                turn_deg: degrees(turn),
            },
        }
    }
}

impl From<HiddenMovement> for strapdown::HiddenMovement {
    fn from(movement: HiddenMovement) -> Self {
        match movement {
            HiddenMovement::Speed { speed_m_s } => {
                Self::Speed(Velocity::new::<velocity::meter_per_second>(f64::from(speed_m_s)))
            }
            HiddenMovement::Tilt { tilt_deg } => Self::Tilt(Angle::new::<angle::degree>(f64::from(tilt_deg))),
            HiddenMovement::Distance { distance_m } => {
                Self::Distance(Length::new::<length::meter>(f64::from(distance_m)))
            }
            HiddenMovement::FieldChange { change_ut } => Self::FieldChange(MagneticFluxDensity::new::<
                magnetic_flux_density::microtesla,
            >(f64::from(change_ut))),
            HiddenMovement::Turn { turn_deg } => Self::Turn(Angle::new::<angle::degree>(f64::from(turn_deg))),
        }
    }
}

impl From<strapdown::SensorProblem> for SensorProblem {
    fn from(problem: strapdown::SensorProblem) -> Self {
        match problem {
            strapdown::SensorProblem::Silent => Self::Silent,
            strapdown::SensorProblem::HeardFor(heard) => Self::HeardFor { heard_us: heard.0 },
            strapdown::SensorProblem::Disagrees(distance) => Self::Disagrees {
                distance_m: meters(distance),
            },
            strapdown::SensorProblem::DisagreesOnHeading(angle) => Self::DisagreesOnHeading {
                angle_deg: degrees(angle),
            },
            strapdown::SensorProblem::DisagreesOnVelocity(speed) => Self::DisagreesOnVelocity {
                speed_m_s: meters_per_second(speed),
            },
        }
    }
}

impl From<SensorProblem> for strapdown::SensorProblem {
    fn from(problem: SensorProblem) -> Self {
        match problem {
            SensorProblem::Silent => Self::Silent,
            SensorProblem::HeardFor { heard_us } => Self::HeardFor(Micros(heard_us)),
            SensorProblem::Disagrees { distance_m } => {
                Self::Disagrees(Length::new::<length::meter>(f64::from(distance_m)))
            }
            SensorProblem::DisagreesOnHeading { angle_deg } => {
                Self::DisagreesOnHeading(Angle::new::<angle::degree>(f64::from(angle_deg)))
            }
            SensorProblem::DisagreesOnVelocity { speed_m_s } => {
                Self::DisagreesOnVelocity(Velocity::new::<velocity::meter_per_second>(f64::from(speed_m_s)))
            }
        }
    }
}

impl OutsideStatus {
    /// This, with the time since when each GNSS receiver has been left out. Only the navigator knows that, and not the autopilot.
    #[must_use]
    pub fn with_receivers_left_out(self, since: [Option<Micros>; MOST_RECEIVERS]) -> Self {
        Self {
            receivers_left_out_us: since.map(|since| since.map(|time| time.0)),
            ..self
        }
    }
}

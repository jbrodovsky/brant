//! What sensors measured while no estimator was running.
//!
//! In a log, each sensor event belongs to the start before it, so one without a start has no place there. It is kept as an extra
//! instead, which a replay passes over.

use std::path::Path;

use serde::{Deserialize, Serialize};
use strapdown::nalgebra::SMatrix;
use strapdown::uom::si::{angle::radian, f64::Angle};
use strapdown::{
    Covariance, FixVelocity, GnssFix, HeadingFix, ImuIncrement, Micros, PositionFix, SensorEvent, SensorSample,
    SourceId, Vec3,
};
use strapdown_cli::log::{LogItem, LogReader};

use crate::logs::ReadError;

/// The name of such an extra: its channel is `/extra/raw`.
const NAME: &str = "raw";

/// The fields of such an extra, but for the time of the measurement. All numbers are in SI units.
#[derive(Debug, Serialize, Deserialize)]
struct Raw {
    available_at_us: u64,
    #[serde(flatten)]
    sample: Sample,
}

#[derive(Debug, Serialize, Deserialize)]
#[serde(tag = "sensor", rename_all = "snake_case")]
enum Sample {
    Imu {
        interval_us: u64,
        angle_rad: [f64; 3],
        velocity_m_s: [f64; 3],
    },
    ImuGap {
        until_us: u64,
    },
    Gnss {
        position_ecef_m: [f64; 3],
        position_covariance_ned_m2: Rows,
        has_height: bool,
        /// `None` if the receiver gives no velocity.
        velocity_ecef_m_s: Option<[f64; 3]>,
        velocity_covariance_ned_m2_s2: Option<Rows>,
    },
    Position {
        source: u8,
        position_ecef_m: [f64; 3],
        covariance_ned_m2: Rows,
        lever_arm_body_m: [f64; 3],
        is_reference: bool,
    },
    Heading {
        source: u8,
        heading_rad: f64,
        sigma_rad: f64,
    },
}

/// A covariance. It is symmetric, so rows and columns are the same.
type Rows = [[f64; 3]; 3];

/// The item of a log that keeps `event`, which no estimator got. There is one for IMU data and gaps, GNSS fixes whose
/// velocity, if any, has all three axes, and separate position and heading fixes.
pub fn raw_item(event: &SensorEvent) -> Option<LogItem> {
    let raw = Raw {
        available_at_us: event.available_at.0,
        sample: Sample::of(&event.sample)?,
    };
    let serde_json::Value::Object(fields) = serde_json::to_value(raw).ok()? else {
        return None;
    };
    Some(LogItem::Extra {
        name: NAME.to_owned(),
        time: event.measured_at,
        fields,
    })
}

/// The sensor event of `item`, whether an estimator got it or not. `None` if it is something else.
pub(super) fn event_of(item: LogItem) -> Option<SensorEvent> {
    match item {
        LogItem::Event(event) => Some(event),
        LogItem::Extra { name, time, fields } if name == NAME => {
            let raw: Raw = serde_json::from_value(serde_json::Value::Object(fields)).ok()?;
            Some(SensorEvent {
                measured_at: time,
                available_at: Micros(raw.available_at_us),
                sample: raw.sample.into(),
            })
        }
        _ => None,
    }
}

/// Reads all that the sensors measured in a `log` of Brant, in its order, also while no estimator was running.
///
/// `strapdown replay` begins where the estimator did. With this, you can find another start, or see why there was none.
///
/// The events don't say whether their positions are on the Earth. [`Flight::is_local`](crate::logs::Flight::is_local) does.
///
/// # Errors
///
/// Returns a [`ReadError`] if the log can't be read.
///
/// # Examples
///
/// ```no_run
/// use std::path::Path;
///
/// use strapdown::SensorSample;
///
/// let events = brant::logs::read_events(Path::new("drive.mcap"))?;
/// let fixes = events.iter().filter(|event| matches!(event.sample, SensorSample::Gnss(_)));
/// println!("{} fixes", fixes.count());
/// # Ok::<(), brant::logs::ReadError>(())
/// ```
pub fn read_events(log: &Path) -> Result<Vec<SensorEvent>, ReadError> {
    let mut events = Vec::new();
    for record in LogReader::open(log)? {
        events.extend(event_of(record?.item));
    }
    Ok(events)
}

impl Sample {
    fn of(sample: &SensorSample) -> Option<Self> {
        Some(match sample {
            SensorSample::Imu(increment) => Self::Imu {
                interval_us: increment.interval.0,
                angle_rad: (*increment.angle.si()).into(),
                velocity_m_s: (*increment.velocity.si()).into(),
            },
            SensorSample::ImuGap { until } => Self::ImuGap { until_us: until.0 },
            SensorSample::Gnss(fix) => {
                let (velocity, covariance) = match &fix.velocity {
                    FixVelocity::Full { velocity, covariance } => {
                        (Some((*velocity.si()).into()), Some((*covariance.si()).into()))
                    }
                    FixVelocity::None => (None, None),
                    FixVelocity::Ground { .. } => return None,
                };
                Self::Gnss {
                    position_ecef_m: (*fix.position.si()).into(),
                    position_covariance_ned_m2: (*fix.position_covariance.si()).into(),
                    has_height: fix.has_height,
                    velocity_ecef_m_s: velocity,
                    velocity_covariance_ned_m2_s2: covariance,
                }
            }
            SensorSample::Position(fix) => Self::Position {
                source: fix.source.0,
                position_ecef_m: (*fix.position.si()).into(),
                covariance_ned_m2: (*fix.covariance.si()).into(),
                lever_arm_body_m: (*fix.lever_arm.si()).into(),
                is_reference: fix.is_reference,
            },
            SensorSample::Heading(fix) => Self::Heading {
                source: fix.source.0,
                heading_rad: fix.heading.get::<radian>(),
                sigma_rad: fix.sigma.get::<radian>(),
            },
            _ => return None,
        })
    }
}

impl From<Sample> for SensorSample {
    fn from(sample: Sample) -> Self {
        match sample {
            Sample::Imu {
                interval_us,
                angle_rad,
                velocity_m_s,
            } => Self::Imu(ImuIncrement {
                angle: Vec3::from_si(angle_rad.into()),
                velocity: Vec3::from_si(velocity_m_s.into()),
                interval: Micros(interval_us),
            }),
            Sample::ImuGap { until_us } => Self::ImuGap {
                until: Micros(until_us),
            },
            Sample::Gnss {
                position_ecef_m,
                position_covariance_ned_m2,
                has_height,
                velocity_ecef_m_s,
                velocity_covariance_ned_m2_s2,
            } => Self::Gnss(GnssFix {
                position: Vec3::from_si(position_ecef_m.into()),
                position_covariance: Covariance::from_si(SMatrix::from(position_covariance_ned_m2)),
                has_height,
                velocity: velocity_ecef_m_s.zip(velocity_covariance_ned_m2_s2).map_or(
                    FixVelocity::None,
                    |(velocity, covariance)| FixVelocity::Full {
                        velocity: Vec3::from_si(velocity.into()),
                        covariance: Covariance::from_si(SMatrix::from(covariance)),
                    },
                ),
            }),
            Sample::Position {
                source,
                position_ecef_m,
                covariance_ned_m2,
                lever_arm_body_m,
                is_reference,
            } => Self::Position(PositionFix {
                source: SourceId(source),
                position: Vec3::from_si(position_ecef_m.into()),
                covariance: Covariance::from_si(SMatrix::from(covariance_ned_m2)),
                lever_arm: Vec3::from_si(lever_arm_body_m.into()),
                is_reference,
            }),
            Sample::Heading {
                source,
                heading_rad,
                sigma_rad,
            } => Self::Heading(HeadingFix {
                source: SourceId(source),
                heading: Angle::new::<radian>(heading_rad),
                sigma: Angle::new::<radian>(sigma_rad),
            }),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{event_of, raw_item};
    use strapdown::uom::si::angle::radian;
    use strapdown::uom::si::f64::Angle;
    use strapdown::uom::si::length::meter;
    use strapdown::uom::si::velocity::meter_per_second;
    use strapdown::{
        Covariance, FixVelocity, GnssFix, HeadingFix, ImuIncrement, Micros, PositionFix, SensorEvent, SensorSample,
        SourceId, Vec3,
    };
    use strapdown_cli::log::LogItem;

    #[test]
    fn what_is_kept_comes_back_bit_for_bit() {
        let fix = |velocity| {
            SensorSample::Gnss(GnssFix {
                position: Vec3::from_si([4_449_536.1, 784_573.2, 4_487_348.7].into()),
                position_covariance: Covariance::from_standard_deviations::<meter>([1.1, 1.3, 2.7]),
                has_height: true,
                velocity,
            })
        };
        let samples = [
            SensorSample::Imu(ImuIncrement {
                angle: Vec3::from_si([1e-5 / 3.0, -2e-5, 0.0].into()),
                velocity: Vec3::from_si([0.1, 0.2 / 3.0, -0.098].into()),
                interval: Micros(5_001),
            }),
            SensorSample::ImuGap { until: Micros(99) },
            fix(FixVelocity::None),
            fix(FixVelocity::Full {
                velocity: Vec3::from_si([0.1, 0.7, 1.0 / 3.0].into()),
                covariance: Covariance::from_standard_deviations::<meter_per_second>([0.1, 0.2, 0.3]),
            }),
            SensorSample::Position(PositionFix {
                source: SourceId(7),
                position: Vec3::from_si([4_449_536.1, 784_573.2, 4_487_348.7].into()),
                covariance: Covariance::from_standard_deviations::<meter>([0.01, 0.02, 0.03]),
                lever_arm: Vec3::from_si([0.1, -0.2, 0.3].into()),
                is_reference: true,
            }),
            SensorSample::Heading(HeadingFix {
                source: SourceId(7),
                heading: Angle::new::<radian>(-0.3),
                sigma: Angle::new::<radian>(0.01),
            }),
        ];
        for sample in samples {
            let event = SensorEvent {
                measured_at: Micros(17),
                available_at: Micros(23),
                sample,
            };
            assert_eq!(event_of(raw_item(&event).unwrap()), Some(event));
            assert_eq!(event_of(LogItem::Event(event)), Some(event));
        }
    }
}

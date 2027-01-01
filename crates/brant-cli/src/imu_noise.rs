//! The noise of the IMUs that the filters of a flight or a trip worked with, which its log has.
//!
//! It isn't always that of the config: a vehicle whose IMU is noisier while it stands tells its filter the noise that it measured.
//! So [`in_log`] says it for a log, and [`told`] tells it to filters that replay the log, as the vehicle did.

use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize, ser};
use serde_json::Value;
use strapdown::{ImuId, InsNoise, Micros, NavError};
use strapdown_cli::log::{LogError, LogItem, LogReader};
use strapdown_cli::table::table;

use crate::config::EstimatorConfig;

/// The name of the records with the noise.
const IMU_NOISE: &str = "imu_noise";

/// The white noise of an IMU, as its filter was told. Both are densities in SI units, as in `[estimator]`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ImuNoise {
    /// Which IMU it is, counted from 0.
    pub imu: u8,
    /// That of its accelerometer.
    pub accel_noise_m_s2_per_sqrt_hz: f64,
    /// That of its gyroscope.
    pub gyro_noise_rad_s_per_sqrt_hz: f64,
    /// Whether the vehicle measured more than `[estimator]` states, and told its filter that.
    pub is_measured: bool,
}

impl ImuNoise {
    /// What the filter of an `imu` with these `settings` is told, if the vehicle has `measured` more than they state.
    pub(crate) fn new(imu: ImuId, settings: &EstimatorConfig, measured: Option<&InsNoise>) -> Result<Self, NavError> {
        let stated = settings.ins_config()?.noise;
        let used = measured.unwrap_or(&stated);
        Ok(Self {
            imu: imu.0,
            accel_noise_m_s2_per_sqrt_hz: used.accel.si(),
            gyro_noise_rad_s_per_sqrt_hz: used.gyro.si(),
            is_measured: used.accel != stated.accel || used.gyro != stated.gyro,
        })
    }

    /// The `settings` of a filter with no less noise than this.
    fn at_least(&self, settings: &EstimatorConfig) -> Result<EstimatorConfig, NavError> {
        let stated = settings.ins_config()?.noise;
        Ok(EstimatorConfig {
            accel_noise_m_s2_per_sqrt_hz: Some(stated.accel.si().max(self.accel_noise_m_s2_per_sqrt_hz)),
            gyro_noise_rad_s_per_sqrt_hz: Some(stated.gyro.si().max(self.gyro_noise_rad_s_per_sqrt_hz)),
            ..settings.clone()
        })
    }
}

/// The noise of every IMU of a vehicle, as its log has it behind the start.
///
/// Such a record is a [`LogItem::Extra`] on the channel `/extra/imu_noise`.
#[derive(Clone, Debug, PartialEq)]
pub struct ImuNoiseRecord {
    /// When the filters began.
    pub time: Micros,
    /// Each IMU, from the first.
    pub imus: Vec<ImuNoise>,
}

/// The fields of the JSON object.
#[derive(Serialize, Deserialize)]
struct Fields {
    imus: Vec<ImuNoise>,
}

impl ImuNoiseRecord {
    /// The record for a log.
    ///
    /// # Errors
    ///
    /// Returns an error if one of the numbers is not finite, since JSON has no such number.
    pub fn to_item(&self) -> Result<LogItem, serde_json::Error> {
        let is_finite =
            |imu: &ImuNoise| (imu.accel_noise_m_s2_per_sqrt_hz + imu.gyro_noise_rad_s_per_sqrt_hz).is_finite();
        if !self.imus.iter().all(is_finite) {
            return Err(ser::Error::custom("a number is not finite"));
        }
        let fields = Fields {
            imus: self.imus.clone(),
        };
        Ok(LogItem::Extra {
            name: IMU_NOISE.to_owned(),
            time: self.time,
            fields: serde_json::from_value(serde_json::to_value(fields)?)?,
        })
    }

    /// The record that `item` is, or `None` if it is something else.
    ///
    /// # Errors
    ///
    /// Returns an error if the item has the name of this record, but not its fields.
    pub fn from_item(item: &LogItem) -> Result<Option<Self>, serde_json::Error> {
        match item {
            LogItem::Extra { name, time, fields } if name == IMU_NOISE => {
                let Fields { imus } = serde_json::from_value(Value::Object(fields.clone()))?;
                Ok(Some(Self { time: *time, imus }))
            }
            _ => Ok(None),
        }
    }

    /// The noise in a table, for a person.
    pub fn table(&self) -> String {
        let rows = self.imus.iter().map(|imu| {
            let from = if imu.is_measured {
                "measured before the start"
            } else {
                "as stated"
            };
            [
                imu.imu.to_string(),
                imu.accel_noise_m_s2_per_sqrt_hz.to_string(),
                imu.gyro_noise_rad_s_per_sqrt_hz.to_string(),
                from.to_owned(),
            ]
        });
        let columns = [
            "IMU",
            "accelerometer (m/s²/√Hz)",
            "gyroscope (rad/s/√Hz)",
            "where it is from",
        ];
        format!(
            "The noise that the filter of each IMU worked with.\n\n{}",
            table(columns, &rows.collect::<Vec<_>>())
        )
    }
}

/// Why the noise in a log can't be told.
#[derive(Debug, thiserror::Error)]
pub enum ImuNoiseError {
    /// The log can't be read.
    #[error(transparent)]
    Log(#[from] LogError),
    /// The record in the log can't be read.
    #[error("{}: its record of the IMU's noise can't be read: {cause}", path.display())]
    Record {
        /// The log.
        path: PathBuf,
        /// What is wrong with it.
        cause: serde_json::Error,
    },
    /// The log doesn't say it.
    #[error(
        "{}: this log doesn't say which noise of the IMU its filter was told. `brant fly` and `brant sail` log it for a vehicle on the \
         Earth, but an older Brant didn't",
        path.display()
    )]
    NotInTheLog {
        /// The log.
        path: PathBuf,
    },
    /// A setting of a filter can't be used.
    #[error("[estimator]: {0}")]
    Estimator(#[from] NavError),
}

/// The noise that the filters of the flight or the trip in the log at `path` were told.
///
/// # Errors
///
/// Returns an [`ImuNoiseError`] if the log can't be read, or doesn't say it.
pub fn in_log(path: &Path) -> Result<ImuNoiseRecord, ImuNoiseError> {
    find(path)?.ok_or_else(|| ImuNoiseError::NotInTheLog { path: path.to_owned() })
}

/// The record comes right behind the start, before the first measurement. So a log without one needn't be read to its end.
fn find(path: &Path) -> Result<Option<ImuNoiseRecord>, ImuNoiseError> {
    for record in LogReader::open(path)? {
        let item = record?.item;
        if matches!(item, LogItem::Event(_)) {
            break;
        }
        let found = ImuNoiseRecord::from_item(&item).map_err(|cause| ImuNoiseError::Record {
            path: path.to_owned(),
            cause,
        })?;
        if found.is_some() {
            return Ok(found);
        }
    }
    Ok(None)
}

/// Tells these `filters`, which are to replay the `log`, the noise that the vehicle measured before its start, and returns it.
///
/// As on the vehicle, a filter that states more keeps that. If the vehicle measured none, nothing changes. The filters replay the measurements of the first IMU, so its noise counts.
///
/// # Errors
///
/// Returns an [`ImuNoiseError`] if the log can't be read, or a filter has a setting that can't be used.
pub fn told(log: &Path, filters: &mut [EstimatorConfig]) -> Result<Option<ImuNoise>, ImuNoiseError> {
    let found = find(log)?;
    let first = found.and_then(|record| record.imus.into_iter().find(|imu| imu.imu == ImuId::FIRST.0));
    let Some(noise) = first.filter(|imu| imu.is_measured) else {
        return Ok(None);
    };
    for filter in filters {
        *filter = noise.at_least(filter)?;
    }
    Ok(Some(noise))
}

#[cfg(test)]
mod tests {
    use strapdown_cli::config::EstimatorKind;

    use super::*;

    const NOISE: ImuNoise = ImuNoise {
        imu: 0,
        accel_noise_m_s2_per_sqrt_hz: 0.012_345_678_901_234_567,
        gyro_noise_rad_s_per_sqrt_hz: 1.0 / 3000.0,
        is_measured: true,
    };

    #[test]
    fn a_record_reads_back_to_the_last_bit() {
        let record = ImuNoiseRecord {
            time: Micros(7),
            imus: vec![NOISE, ImuNoise { imu: 1, ..NOISE }],
        };
        let item = record.to_item().unwrap();
        assert_eq!(ImuNoiseRecord::from_item(&item).unwrap(), Some(record));
        let other = LogItem::Extra {
            name: "imu".to_owned(),
            time: Micros(7),
            fields: serde_json::Map::new(),
        };
        assert_eq!(ImuNoiseRecord::from_item(&other).unwrap(), None);
    }

    #[test]
    fn a_noise_that_is_not_finite_is_no_record() {
        let endless = ImuNoise {
            gyro_noise_rad_s_per_sqrt_hz: f64::INFINITY,
            ..NOISE
        };
        let record = ImuNoiseRecord {
            time: Micros(7),
            imus: vec![endless],
        };
        record.to_item().unwrap_err();
    }

    /// As on the vehicle, where the measured noise counts only if it is more.
    #[test]
    fn a_filter_that_states_more_noise_keeps_it() {
        let stated = EstimatorConfig {
            accel_noise_m_s2_per_sqrt_hz: Some(1.0),
            gyro_noise_rad_s_per_sqrt_hz: Some(1e-9),
            ..EstimatorConfig::new(EstimatorKind::Ekf)
        };
        let told = NOISE.at_least(&stated).unwrap();
        assert_eq!(told.accel_noise_m_s2_per_sqrt_hz, Some(1.0));
        assert_eq!(
            told.gyro_noise_rad_s_per_sqrt_hz,
            Some(NOISE.gyro_noise_rad_s_per_sqrt_hz)
        );
    }
}

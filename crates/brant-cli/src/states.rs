//! Which states the filters of a vehicle have, and what each measurement shows of them.
//!
//! The settings of a config decide this: `baro` in `[estimator]` adds the bias of a barometer, and `airspeed` the wind. On the Earth,
//! each IMU has a filter of its own. In a [local frame](crate::config::LocalFrameConfig), a flight has the navigator for rooms, and
//! a boat and a robot have the planar one. [`read`] asks the filters themselves, so that the list can't differ from them.

use std::path::Path;

use serde::Serialize;
use strapdown::{Giver, NavError};
use strapdown_cli::config::EstimatorConfig;
use strapdown_cli::states::FilterReport;

use crate::config::{
    ConfigError, DriveFile, DriveSource, FlightConfig, FlightSource, SailConfig, SailSource, SensorsConfig,
    default_hardware_estimator, fits_every_vehicle, from_toml, looks_like_drive, looks_like_sail, table_of,
};
use crate::extension::Extension;

/// Why the states of a config can't be told.
#[derive(Debug, thiserror::Error)]
pub enum StatesError {
    /// The file can't be read, or isn't a config.
    #[error(transparent)]
    Config(#[from] ConfigError),
    /// The config plays a recording back, and is the same for a flight, a trip and a drive, whose filters differ.
    #[error(
        "this config fits a flight, a trip and a drive, and each has another filter: say whose recording it is, with `kind` in \
         `[vehicle]`, such as \"multirotor\", \"two-propellers\" or \"differential-drive\""
    )]
    WhichVehicle,
    /// A setting of the estimator can't be used.
    #[error("[estimator]: {0}")]
    Estimator(#[from] NavError),
}

/// The filter of one IMU, or the only one.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct FilterOfImu {
    /// The place of its IMU in the config, from 0 as in `[[source.imu_failure]]`. `None` for a filter that the config has no part in.
    pub imu: Option<usize>,
    /// The filter itself. Whether a sensor is on board is only said for a simulated vehicle.
    #[serde(flatten)]
    pub filter: FilterReport,
}

/// The filters of the vehicle in the config at `path`: a flight, a drive or a trip. The table of the
/// `extension` is passed over, and its blocks can be in the filter.
///
/// # Errors
///
/// Returns a [`StatesError`] if the file can't be read, isn't such a config, doesn't say whose recording it plays back, or has an estimator with a setting that can't be used.
pub fn read(path: &Path, extension: Option<&dyn Extension>) -> Result<Vec<FilterOfImu>, StatesError> {
    match AnyConfig::read(path, extension)? {
        AnyConfig::Flight(config) => of_a_flight(&config),
        AnyConfig::Sail(config) => of_a_trip(&config),
        AnyConfig::Drive(config) => of_a_drive(&config),
    }
}

/// A config of any vehicle.
pub(crate) enum AnyConfig {
    Flight(Box<FlightConfig>),
    Sail(Box<SailConfig>),
    Drive(Box<DriveFile>),
}

impl AnyConfig {
    /// Reads the config at `path`, in which the `extension` can have a table and blocks.
    pub(crate) fn read(path: &Path, extension: Option<&dyn Extension>) -> Result<Self, StatesError> {
        let file = table_of(path)?;
        if fits_every_vehicle(&file) {
            return Err(StatesError::WhichVehicle);
        }
        Ok(if looks_like_sail(&file) {
            Self::Sail(Box::new(match extension {
                Some(extension) => SailConfig::read_extended(path, None, extension)?.config,
                None => SailConfig::read(path)?,
            }))
        } else if looks_like_drive(&file) {
            Self::Drive(Box::new(match extension {
                Some(extension) => DriveFile::read_extended(path, None, extension)?.config,
                None => DriveFile::read(path)?,
            }))
        } else {
            Self::Flight(Box::new(match extension {
                Some(extension) => FlightConfig::read_extended(path, None, extension)?.config,
                None => FlightConfig::read(path)?,
            }))
        })
    }
}

/// The filters of a flight.
///
/// # Errors
///
/// Returns [`StatesError::Estimator`] for a setting of the estimator that can't be used.
pub fn of_a_flight(config: &FlightConfig) -> Result<Vec<FilterOfImu>, StatesError> {
    let sensors = config.sensors_on_board();
    let on_board = matches!(config.source, FlightSource::Simulator { .. }).then_some(&sensors);
    if config.local_frame.is_some() {
        return Ok(vec![alone(FilterReport::local(), on_board)]);
    }
    of_each_imu(&config.estimators(), on_board)
}

/// The filters of the trip of a boat.
///
/// # Errors
///
/// As for [`of_a_flight`].
pub fn of_a_trip(config: &SailConfig) -> Result<Vec<FilterOfImu>, StatesError> {
    let sensors = config.sensors_on_board();
    let on_board = matches!(config.source, SailSource::Simulator { .. }).then_some(&sensors);
    if config.local_frame.is_some() {
        return Ok(vec![alone(FilterReport::planar()?, on_board)]);
    }
    of_each_imu(&sensors.estimators(&config.estimator, &config.for_every_imu), on_board)
}

/// The filter of the robot of a drive.
///
/// # Errors
///
/// As for [`of_a_flight`]. Only the recording of real sensors has an estimator with settings.
pub fn of_a_drive(config: &DriveFile) -> Result<Vec<FilterOfImu>, StatesError> {
    if matches!(config.source, DriveSource::Hardware { .. }) {
        let estimator = config.estimator.clone().unwrap_or_else(default_hardware_estimator);
        return of_each_imu(&[estimator], None);
    }
    let sensors = config.sensors_on_board();
    let on_board = matches!(config.source, DriveSource::Simulator { .. }).then_some(&sensors);
    Ok(vec![alone(FilterReport::planar()?, on_board)])
}

fn of_each_imu(
    estimators: &[EstimatorConfig],
    on_board: Option<&SensorsConfig>,
) -> Result<Vec<FilterOfImu>, StatesError> {
    let report = |(imu, estimator): (usize, &EstimatorConfig)| {
        Ok(FilterOfImu {
            imu: Some(imu),
            filter: aboard(FilterReport::of(estimator)?, on_board),
        })
    };
    estimators.iter().enumerate().map(report).collect()
}

fn alone(filter: FilterReport, on_board: Option<&SensorsConfig>) -> FilterOfImu {
    FilterOfImu {
        imu: None,
        filter: aboard(filter, on_board),
    }
}

/// The `filter` that also says which of its sensors are `on_board`, if that is known.
fn aboard(mut filter: FilterReport, on_board: Option<&SensorsConfig>) -> FilterReport {
    let Some(sensors) = on_board else {
        return filter;
    };
    for measurement in &mut filter.measurements {
        measurement.in_scenario = match measurement.given_by.0 {
            Giver::Gnss => Some(sensors.gnss.is_some()),
            Giver::Barometer => Some(sensors.baro.is_some()),
            Giver::Magnetometer => Some(sensors.mag.is_some()),
            Giver::AirspeedSensor => Some(sensors.airspeed.is_some()),
            Giver::RangeFinder => Some(sensors.range.is_some()),
            Giver::Imu => Some(!sensors.imu.is_empty()),
            // Another source can be a ground station, a camera or the autopilot itself.
            _ => None,
        };
    }
    filter
}

/// What a setting of `[estimator]` adds to the filter: a block of states, and how many it has.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct AddedBlock {
    /// Its name, such as `barometer bias`.
    pub block: &'static str,
    /// The number of its states.
    pub states: usize,
}

/// What the filter has with the switch `key` of `[estimator]` on that it hasn't with all switches off.
///
/// Another switch can bring the same: a filter with the bias of a barometer has that of a magnetometer, too. A switch that is of no use
/// by itself adds nothing. The schemas of the configs carry all this.
///
/// # Errors
///
/// Returns a [`StatesError`] if `key` isn't such a switch.
pub fn added_by(key: &str) -> Result<Vec<AddedBlock>, StatesError> {
    let states_with = |is_on: bool| {
        let text = format!("kind = 'ekf'\n{key} = {is_on}");
        let config: EstimatorConfig = from_toml(Path::new("[estimator]"), &text)?;
        Ok::<_, StatesError>(FilterReport::of(&config).map(|filter| filter.states))
    };
    let (Ok(without), Ok(with)) = (states_with(false)?, states_with(true)?) else {
        return Ok(Vec::new());
    };
    let mut added: Vec<AddedBlock> = Vec::new();
    for state in with {
        let is_new = without
            .iter()
            .all(|other| (other.block, other.component) != (state.block, state.component));
        match added.iter_mut().find(|added| added.block == state.block) {
            Some(added) if is_new => added.states = added.states.saturating_add(1),
            None if is_new => added.push(AddedBlock {
                block: state.block,
                states: 1,
            }),
            _ => {}
        }
    }
    Ok(added)
}

/// The tables of these `filters`, for a person. Filters that are alike are there once.
pub fn text_of(filters: &[FilterOfImu]) -> String {
    let [first, others @ ..] = filters else {
        return String::new();
    };
    if others.is_empty() {
        return first.filter.to_string();
    }
    if others.iter().all(|other| other.filter == first.filter) {
        return format!(
            "Each of the {} IMUs has such a filter.\n\n{}",
            filters.len(),
            first.filter
        );
    }
    let of_one = |one: &FilterOfImu| format!("IMU {}\n\n{}", one.imu.unwrap_or_default(), one.filter);
    filters.iter().map(of_one).collect::<Vec<_>>().join("\n")
}

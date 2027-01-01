//! Every number that the filters of a vehicle work with, for a program that builds the same filters for its microcontroller.
//!
//! A config says little about a filter. The rest are defaults, numbers of data sheets and rules that lead from one to the other, such as
//! what the noise of a sensor in `[sensors]` means for `[estimator]`. [`read`] gives what comes of all that. A filter of
//! [strapdown] that is made of these numbers gives the solutions of the simulated one, to the last bit, if it is built with
//! the same versions of all crates. Those are in [`LOCK_FILE`].

use std::path::Path;

use serde_json::{Value, json};
use strapdown_cli::settings::EstimatorSettings;
use strapdown_cli::table::table;

use crate::config::{DriveSource, default_hardware_estimator};
use crate::extension::Extension;
use crate::states::{AnyConfig, StatesError};

/// The `Cargo.lock` that this program was built with.
pub const LOCK_FILE: &str = include_str!(concat!(env!("OUT_DIR"), "/Cargo.lock"));

/// The commit of Brant that this program was built from. `None` if nobody knows, or if its files were changed since.
pub const COMMIT: Option<&str> = {
    let commit = env!("BRANT_COMMIT");
    if commit.is_empty() { None } else { Some(commit) }
};

/// Where the source of this program is, for one that builds on it: Brant's repository, the [`COMMIT`] and the [`LOCK_FILE`].
pub fn source() -> Value {
    json!({"repository": env!("CARGO_PKG_REPOSITORY"), "commit": COMMIT, "lock_file": LOCK_FILE})
}

/// Why the settings of a config can't be told.
#[derive(Debug, thiserror::Error)]
pub enum SettingsError {
    /// The config can't be read or used.
    #[error(transparent)]
    Config(#[from] StatesError),
    /// The filter isn't one that a config sets.
    #[error(
        "the vehicle of this config has the navigator for a local frame, or that for a robot on a plane, and not a filter with \
         settings in `[estimator]`"
    )]
    OtherNavigator,
}

/// What the filters of the vehicle in the config at `path` work with: a flight, a drive or a trip. The table of the
/// `extension` is passed over, and its blocks can be in the filter.
///
/// # Errors
///
/// Returns a [`SettingsError`] if the file can't be read, isn't such a config, has an estimator with a setting that can't be used, or
/// if the vehicle has a navigator without such settings.
pub fn read(path: &Path, extension: Option<&dyn Extension>) -> Result<Vec<EstimatorSettings>, SettingsError> {
    let estimators = match AnyConfig::read(path, extension)? {
        AnyConfig::Flight(config) if config.local_frame.is_none() => config.estimators(),
        AnyConfig::Sail(config) if config.local_frame.is_none() => {
            let sensors = config.sensors_on_board();
            sensors.estimators(&config.estimator, &config.for_every_imu)
        }
        AnyConfig::Drive(config) if matches!(config.source, DriveSource::Hardware { .. }) => {
            vec![config.estimator.unwrap_or_else(default_hardware_estimator)]
        }
        _ => return Err(SettingsError::OtherNavigator),
    };
    let filters: Result<_, _> = estimators.iter().map(EstimatorSettings::of).collect();
    Ok(filters.map_err(StatesError::from)?)
}

/// The tables of these `filters`, for a person. Filters that are alike are there once.
pub fn text_of(filters: &[EstimatorSettings]) -> String {
    let [first, others @ ..] = filters else {
        return String::new();
    };
    if others.is_empty() {
        return text_of_one(first);
    }
    if others.iter().all(|other| other == first) {
        return format!(
            "Each of the {} IMUs has such a filter.\n\n{}",
            filters.len(),
            text_of_one(first)
        );
    }
    let of_one = |(imu, one)| format!("IMU {imu}\n\n{}", text_of_one(one));
    filters.iter().enumerate().map(of_one).collect::<Vec<_>>().join("\n")
}

/// The numbers of one filter in a table, each under the name that it has as JSON.
fn text_of_one(filter: &EstimatorSettings) -> String {
    let mut rows = Vec::new();
    // Such numbers and names are always JSON.
    add_rows(&mut rows, "", &json!(filter));
    format!(
        "{}: a filter of {} states. Everything is in SI units.\n\n{}",
        filter.name,
        filter.states,
        table(["setting", "value"], &rows)
    )
}

fn add_rows(rows: &mut Vec<[String; 2]>, name: &str, value: &Value) {
    match value {
        Value::Object(fields) => {
            for (field, value) in fields {
                let name = if name.is_empty() {
                    field.clone()
                } else {
                    format!("{name}.{field}")
                };
                add_rows(rows, &name, value);
            }
        }
        Value::Array(blocks) if blocks.iter().any(Value::is_object) => {
            for block in blocks {
                let role = if block["is_considered"] == true {
                    "considered"
                } else {
                    "estimated"
                };
                rows.push([format!("{name}.{}", text(&block["name"])), role.to_owned()]);
            }
        }
        value => rows.push([name.to_owned(), text(value)]),
    }
}

fn text(value: &Value) -> String {
    match value {
        Value::Null => "-".to_owned(),
        Value::String(text) => text.clone(),
        Value::Array(numbers) => numbers.iter().map(text).collect::<Vec<_>>().join(", "),
        value => value.to_string(),
    }
}

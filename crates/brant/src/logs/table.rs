//! What any log format comes down to: named tables of numbers over time.

use std::collections::BTreeMap;

use crate::logs::series::Series;

/// Microseconds in a second.
const MICROSECONDS: f64 = 1e6;

/// All rows of one kind of message, from one instance of what sends it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Table {
    /// The kind of message, as the autopilot calls it, such as `vehicle_gps_position` or `XKF4`.
    pub name: String,
    /// Which one it is, if there are several senders. The first is 0.
    pub instance: u8,
    /// The time of each row, in microseconds since the autopilot started.
    pub time_us: Vec<u64>,
    /// The numbers of each field, by its name. An array has one column for each element, such as `gyro_bias[0]`. Each
    /// column is as long as [`time_us`](Self::time_us).
    pub columns: BTreeMap<String, Vec<f64>>,
}

impl Table {
    /// The numbers of the first of the fields `names` that the table has. Autopilots rename fields between releases.
    pub fn column(&self, names: &[&str]) -> Option<&[f64]> {
        names.iter().find_map(|name| self.columns.get(*name)).map(Vec::as_slice)
    }

    /// The first of the fields `names` that the table has over time, times `scale`. What isn't finite is left out.
    pub fn series(&self, names: &[&str], scale: f64) -> Option<Series> {
        let column = self.column(names)?;
        Some(
            self.seconds()
                .zip(column)
                .map(|(time, number)| (time, number * scale))
                .collect(),
        )
    }

    /// The time of each row, in seconds since the autopilot started.
    pub fn seconds(&self) -> impl Iterator<Item = f64> {
        self.time_us.iter().map(|time| *time as f64 / MICROSECONDS)
    }
}

/// A time in which the logger lost data.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Loss {
    /// When the logger wrote again, in seconds since the autopilot started.
    pub time: f64,
    /// How long it had lost data, in seconds.
    pub duration: f64,
}

/// A message in words.
#[derive(Clone, Debug, PartialEq)]
pub struct Text {
    /// When it was, in seconds since the autopilot started.
    pub time: f64,
    /// What it says.
    pub text: String,
}

/// What of a file could not be read.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Damage {
    /// How many bytes were passed over because they are no message.
    pub skipped_bytes: usize,
    /// Whether the file ends within a message, as it does when the power goes off.
    pub cut_short: bool,
}

/// The tables, parameters and messages of a log file.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Tables {
    /// The tables, in the order in which they begin in the file.
    pub tables: Vec<Table>,
    /// The first value of each of the autopilot's parameters in the file.
    pub parameters: BTreeMap<String, f64>,
    /// Facts on the vehicle and its software, in words.
    pub information: BTreeMap<String, String>,
    /// The messages in words.
    pub texts: Vec<Text>,
    /// When the logger lost data.
    pub losses: Vec<Loss>,
    /// What could not be read.
    pub damage: Damage,
}

impl Tables {
    /// The table called `name` of this `instance`.
    pub fn table(&self, name: &str, instance: u8) -> Option<&Table> {
        self.tables
            .iter()
            .find(|table| table.instance == instance && table.name == name)
    }

    /// Every table called `name`, one for each instance.
    pub fn all<'a>(&'a self, name: &'a str) -> impl Iterator<Item = &'a Table> {
        self.tables.iter().filter(move |table| table.name == name)
    }

    /// The first of the parameters `names` that the log has.
    pub fn parameter(&self, names: &[&str]) -> Option<f64> {
        names.iter().find_map(|name| self.parameters.get(*name)).copied()
    }
}

//! What the messages of each autopilot mean.

pub(super) mod ardupilot;
pub(super) mod brant;
pub(super) mod px4;

use crate::logs::aiding::{AidingSample, Reading};
use crate::logs::flight::Stream;
use crate::logs::recording::ImuSample;
use crate::logs::series::Span;
use crate::logs::table::{Table, Tables};

/// From the first to the last row of any table, or `None` if there are none.
fn logged(log: &Tables) -> Option<Span> {
    let mut whole: Option<Span> = None;
    for time in log.tables.iter().flat_map(Table::seconds) {
        let span = whole.get_or_insert(Span { start: time, end: time });
        span.start = span.start.min(time);
        span.end = span.end.max(time);
    }
    whole
}

/// The times of `table`.
fn stream(table: &Table, is_complete: bool, is_imu: bool) -> Stream {
    let name = if table.instance == 0 {
        table.name.clone()
    } else {
        format!("{} {}", table.name, table.instance)
    };
    Stream {
        name,
        times: table.seconds().collect(),
        is_complete,
        is_imu,
    }
}

/// The length of the vector whose components are in the fields `names` of `table`, over time.
fn length(table: &Table, names: [&str; 3], scale: f64) -> Option<crate::logs::Series> {
    let [x, y, z] = names;
    let (x, y, z) = (table.column(&[x])?, table.column(&[y])?, table.column(&[z])?);
    let lengths = x
        .iter()
        .zip(y)
        .zip(z)
        .map(|((x, y), z)| libm::sqrt(x * x + y * y + z * z) * scale);
    Some(table.seconds().zip(lengths).collect())
}

/// Whether `number`, which the log has as a float like any other, is this whole number `code`.
fn is_code(number: f64, code: f64) -> bool {
    (number - code).abs() < 0.5
}

/// The time in microseconds and the numbers of the fields `names` in each row of `table`. Rows that lack one, or in which
/// one isn't finite, are left out.
fn numbers<'a, const COUNT: usize>(
    table: &'a Table,
    names: [&str; COUNT],
) -> impl Iterator<Item = (u64, [f64; COUNT])> + 'a {
    let columns = names.map(|name| table.column(&[name]).unwrap_or_default());
    table.time_us.iter().enumerate().filter_map(move |(row, time)| {
        let numbers = columns.map(|column| column.get(row).copied().unwrap_or(f64::NAN));
        numbers
            .iter()
            .all(|number| number.is_finite())
            .then_some((*time, numbers))
    })
}

/// The samples of the IMU whose angular rates in rad/s and specific forces in m/s² are in these fields of `table`.
fn imu_samples(table: &Table, rates: [&str; 3], forces: [&str; 3]) -> Vec<ImuSample> {
    let [roll, pitch, yaw] = rates;
    let [forward, right, down] = forces;
    numbers(table, [roll, pitch, yaw, forward, right, down])
        .map(|(time_us, [roll, pitch, yaw, forward, right, down])| ImuSample {
            time_us,
            rate: [roll, pitch, yaw],
            force: [forward, right, down],
        })
        .collect()
}

/// What the numbers of the fields `names` in each row of `table` stand for.
fn readings<'a, const COUNT: usize>(
    table: &'a Table,
    names: [&str; COUNT],
    reading: impl Fn([f64; COUNT]) -> Reading + 'a,
) -> impl Iterator<Item = AidingSample> + 'a {
    numbers(table, names).map(move |(time_us, numbers)| AidingSample {
        time_us,
        reading: reading(numbers),
    })
}

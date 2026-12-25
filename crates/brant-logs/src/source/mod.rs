//! What the messages of each autopilot mean.

pub(crate) mod ardupilot;
pub(crate) mod brant;
pub(crate) mod px4;

use crate::flight::Stream;
use crate::series::Span;
use crate::table::{Table, Tables};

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
fn length(table: &Table, names: [&str; 3], scale: f64) -> Option<crate::Series> {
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

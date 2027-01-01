//! Writes one table as a file of Apache Parquet, after the [description of the format](https://parquet.apache.org/docs/).
//!
//! It writes only what this table needs. Each group of rows has one signal, so the columns with its name and unit hold one
//! text each, however many rows there are, and a reader that looks for a signal can skip the other groups.

use std::io::{self, Write};

use super::Signal;
use super::thrift::{Fields, Kind, binary, int, push_unsigned};

/// What a file starts and ends with.
const MAGIC: &[u8; 4] = b"PAR1";
/// The most rows in a group, so that a reader needn't hold more at once.
const MOST_ROWS: usize = 1 << 17;

// Numbers that the format gives to its types, encodings and so on.
const DOUBLE: i32 = 5;
const BYTE_ARRAY: i32 = 6;
const PLAIN: i32 = 0;
const RUNS: i32 = 3;
const DICTIONARY: i32 = 8;
const DATA_PAGE: i32 = 0;
const DICTIONARY_PAGE: i32 = 2;
const REQUIRED: i32 = 0;
const UTF8: i32 = 0;
const UNCOMPRESSED: i32 = 0;

/// The columns, with the type of each.
const COLUMNS: [(&str, i32); 4] = [
    ("signal", BYTE_ARRAY),
    ("unit", BYTE_ARRAY),
    ("time_s", DOUBLE),
    ("value", DOUBLE),
];

/// Writes `signals` to `output`, and says how many rows that made.
pub(super) fn write(signals: &[Signal], output: impl Write) -> io::Result<usize> {
    let mut file = Counted { output, position: 0 };
    file.put(MAGIC)?;
    let mut groups = Vec::new();
    let mut rows: usize = 0;
    for signal in signals {
        let times = signal.series.times().chunks(MOST_ROWS);
        for (times, values) in times.zip(signal.series.numbers().chunks(MOST_ROWS)) {
            groups.push(group(&mut file, signal, times, values)?);
            rows = rows.saturating_add(times.len());
        }
    }
    let footer = footer(rows, &groups);
    file.put(&footer)?;
    file.put(&size(footer.len())?.to_le_bytes())?;
    file.put(MAGIC)?;
    file.output.flush()?;
    Ok(rows)
}

/// An output that knows how many bytes it got.
struct Counted<W> {
    output: W,
    position: usize,
}

impl<W: Write> Counted<W> {
    fn put(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.position = self.position.saturating_add(bytes.len());
        self.output.write_all(bytes)
    }
}

/// Writes a group of rows, and gives its description for the footer.
fn group<W: Write>(file: &mut Counted<W>, signal: &Signal, times: &[f64], values: &[f64]) -> io::Result<Vec<u8>> {
    let start = file.position;
    let [name, unit, time, value] = COLUMNS;
    let columns = [
        text_column(file, name, &signal.name, times.len())?,
        text_column(file, unit, signal.unit, times.len())?,
        number_column(file, time, times, range(times))?,
        number_column(file, value, values, None)?,
    ];
    Ok(Fields::default()
        .list(1, Kind::Struct, &columns)
        .int64(2, long(file.position.saturating_sub(start)))
        .int64(3, long(times.len()))
        .finish())
}

/// The first and the last of `times`, which are in order.
fn range(times: &[f64]) -> Option<[[u8; 8]; 2]> {
    Some([times.first()?.to_le_bytes(), times.last()?.to_le_bytes()])
}

/// Writes a column that has the same `text` in all of its `rows`: a dictionary with this text, and one run of its number.
fn text_column<W: Write>(file: &mut Counted<W>, column: (&str, i32), text: &str, rows: usize) -> io::Result<Vec<u8>> {
    let start = file.position;
    let mut words = size(text.len())?.to_le_bytes().to_vec();
    words.extend_from_slice(text.as_bytes());
    let about = Fields::default().int32(1, 1).int32(2, PLAIN);
    page(file, DICTIONARY_PAGE, 7, about, &words)?;

    // The numbers of the texts have 1 bit each. Then there is the length of the run, and its number, 0.
    let mut run = vec![1];
    push_unsigned(&mut run, (rows as u64) << 1);
    run.push(0);
    let data = file.position;
    page(file, DATA_PAGE, 5, about_data(rows, DICTIONARY)?, &run)?;

    let encodings = [int(PLAIN), int(RUNS), int(DICTIONARY)];
    let description = describe(column, &encodings, rows, file.position.saturating_sub(start))
        .int64(9, long(data))
        .int64(11, long(start))
        .structure(12, statistics(text.as_bytes(), text.as_bytes()));
    Ok(chunk(start, description))
}

/// Writes a column of `numbers`. Its smallest and largest are in `range`, if a reader can use them.
fn number_column<W: Write>(
    file: &mut Counted<W>,
    column: (&str, i32),
    numbers: &[f64],
    range: Option<[[u8; 8]; 2]>,
) -> io::Result<Vec<u8>> {
    let start = file.position;
    let bytes: Vec<u8> = numbers.iter().flat_map(|number| number.to_le_bytes()).collect();
    page(file, DATA_PAGE, 5, about_data(numbers.len(), PLAIN)?, &bytes)?;
    let encodings = [int(PLAIN), int(RUNS)];
    let length = file.position.saturating_sub(start);
    let mut description = describe(column, &encodings, numbers.len(), length).int64(9, long(start));
    if let Some([smallest, largest]) = range {
        description = description.structure(12, statistics(&smallest, &largest));
    }
    Ok(chunk(start, description))
}

/// Writes a page. What its kind needs to say `about` it is in the field with that number.
fn page<W: Write>(file: &mut Counted<W>, kind: i32, number: u8, about: Fields, data: &[u8]) -> io::Result<()> {
    let length = size(data.len())?;
    let header = Fields::default()
        .int32(1, kind)
        .int32(2, length)
        .int32(3, length)
        .structure(number, about);
    file.put(&header.finish())?;
    file.put(data)
}

/// What a page with data says of itself. No value is missing or a list, so the two last encodings are of nothing.
fn about_data(rows: usize, encoding: i32) -> io::Result<Fields> {
    Ok(Fields::default()
        .int32(1, size(rows)?)
        .int32(2, encoding)
        .int32(3, RUNS)
        .int32(4, RUNS))
}

/// The start of the description of a column within a group.
fn describe((name, kind): (&str, i32), encodings: &[Vec<u8>], rows: usize, length: usize) -> Fields {
    Fields::default()
        .int32(1, kind)
        .list(2, Kind::Int32, encodings)
        .list(3, Kind::Binary, &[binary(name.as_bytes())])
        .int32(4, UNCOMPRESSED)
        .int64(5, long(rows))
        .int64(6, long(length))
        .int64(7, long(length))
}

/// No value is missing, and all are between these two.
fn statistics(smallest: &[u8], largest: &[u8]) -> Fields {
    Fields::default().int64(3, 0).binary(5, largest).binary(6, smallest)
}

/// Where a column of a group begins, with its description.
fn chunk(start: usize, description: Fields) -> Vec<u8> {
    Fields::default()
        .int64(2, long(start))
        .structure(3, description)
        .finish()
}

/// The description of the whole file.
fn footer(rows: usize, groups: &[Vec<u8>]) -> Vec<u8> {
    let root = Fields::default()
        .binary(4, b"schema")
        .int32(5, i32::try_from(COLUMNS.len()).unwrap_or(i32::MAX))
        .finish();
    let schema: Vec<Vec<u8>> = std::iter::once(root).chain(COLUMNS.map(column_schema)).collect();
    // Says that the smallest and largest value are by the usual order of each type.
    let usual_order = Fields::default().structure(1, Fields::default()).finish();
    Fields::default()
        .int32(1, 1)
        .list(2, Kind::Struct, &schema)
        .int64(3, long(rows))
        .list(4, Kind::Struct, groups)
        .binary(6, b"brant-logs")
        .list(7, Kind::Struct, &vec![usual_order; COLUMNS.len()])
        .finish()
}

fn column_schema((name, kind): (&str, i32)) -> Vec<u8> {
    let column = Fields::default()
        .int32(1, kind)
        .int32(3, REQUIRED)
        .binary(4, name.as_bytes());
    if kind == BYTE_ARRAY {
        let text = Fields::default().structure(1, Fields::default());
        return column.int32(6, UTF8).structure(10, text).finish();
    }
    column.finish()
}

/// A length of which the format has 31 bits.
fn size(length: usize) -> io::Result<i32> {
    i32::try_from(length).map_err(|_| io::Error::other("too much data for a Parquet file"))
}

/// A length or a place in the file.
fn long(length: usize) -> i64 {
    i64::try_from(length).unwrap_or(i64::MAX)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn signal(name: &str, unit: &'static str, points: &[(f64, f64)]) -> Signal {
        Signal {
            name: name.into(),
            unit,
            series: points.iter().copied().collect(),
        }
    }

    fn written(signals: &[Signal]) -> (usize, Vec<u8>) {
        let mut bytes = Vec::new();
        (write(signals, &mut bytes).unwrap(), bytes)
    }

    /// pyarrow, polars and DuckDB all read the file in `tests/data` as this table. If a change to the writer changes the
    /// bytes, read the new file with them before it replaces the old one.
    #[test]
    fn a_table_is_the_file_that_other_readers_have_read() {
        let signals = [
            signal("imu.rate.x", "rad/s", &[(0.5, 0.25), (1.0, -0.125), (1.5, 3.0)]),
            signal("throttle", "", &[(0.75, 1.0)]),
        ];
        let (rows, bytes) = written(&signals);
        assert_eq!(rows, 4);
        assert!(
            bytes == include_bytes!("../../../tests/logs/data/two_signals.parquet"),
            "the bytes have changed: {bytes:?}"
        );
    }

    #[test]
    fn a_long_signal_is_in_several_groups() {
        let points: Vec<(f64, f64)> = (0..=u32::try_from(MOST_ROWS).unwrap())
            .map(|count| (f64::from(count), 0.0))
            .collect();
        let (rows, bytes) = written(&[signal("throttle", "", &points)]);
        assert_eq!(rows, MOST_ROWS + 1);
        let names = bytes.windows(8).filter(|part| part == b"throttle").count();
        assert_eq!(names, 6, "in the data, and twice in the statistics, of each group");
    }
}

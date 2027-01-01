//! Writes the numbers of a log into one table, for tools that analyse data.

mod parquet;
mod signals;
mod thrift;

use std::fmt;
use std::io::BufWriter;
use std::path::{Path, PathBuf};

use signals::Signal;
use strapdown_cli::files::{FileError, Unfinished, io_error};

use crate::logs::ReadError;

/// Why a log can't be exported.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum ExportError {
    /// The log could not be read.
    #[error(transparent)]
    Read(#[from] ReadError),
    /// The log has nothing that is a number over time.
    #[error("{}: the log has no numbers to export", .0.display())]
    Nothing(PathBuf),
    /// The table would replace the log.
    #[error("{}: the table can't replace the log that it is from", .0.display())]
    SameFile(PathBuf),
    /// The table could not be written.
    #[error(transparent)]
    Write(#[from] FileError),
}

/// What an export wrote. It prints as one line each.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Export {
    /// How many signals there are.
    pub signals: usize,
    /// How many rows there are, which is one for each number.
    pub rows: usize,
}

impl fmt::Display for Export {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(f, "signals: {}", self.signals)?;
        writeln!(f, "rows: {}", self.rows)
    }
}

/// Writes the numbers in the `log` of PX4, ArduPilot or Brant to `output`, as one table in a Parquet file, and replaces
/// any file there. The table appears only once it is complete.
///
/// It has a row for each number, with the columns `signal`, `unit`, `time_s` and `value`. The names of the signals are the
/// same for every autopilot. The rows are sorted by time within each signal. Units and frames are those of a
/// [`Flight`](crate::logs::Flight), and numbers that aren't finite are left out.
///
/// From a log of Brant, what the IMU measured and the attitude are left out.
///
/// # Errors
///
/// Returns an [`ExportError`] if the log can't be read or has no numbers, or if the table can't be written.
///
/// # Examples
///
/// ```no_run
/// use std::path::Path;
///
/// let export = brant::logs::export(Path::new("flight.ulg"), Path::new("flight.parquet"))?;
/// print!("{export}");
/// # Ok::<(), brant::logs::ExportError>(())
/// ```
pub fn export(log: &Path, output: &Path) -> Result<Export, ExportError> {
    let signals = match crate::logs::read_recording(log)? {
        Some(recording) => signals::signals(&recording.flight, &recording.imu, &recording.attitudes),
        None => signals::signals(&crate::logs::read_flight(log)?, &[], &[]),
    };
    if signals.is_empty() {
        return Err(ExportError::Nothing(log.to_owned()));
    }
    if is_same_file(log, output) {
        return Err(ExportError::SameFile(log.to_owned()));
    }
    let rows = write_whole(&signals, output)?;
    Ok(Export {
        signals: signals.len(),
        rows,
    })
}

/// Whether both paths lead to one file. One that isn't there yet is no other.
fn is_same_file(one: &Path, other: &Path) -> bool {
    matches!((one.canonicalize(), other.canonicalize()), (Ok(one), Ok(other)) if one == other)
}

/// Writes the table under a temporary name beside `output`, which it gets once it is complete.
fn write_whole(signals: &[Signal], output: &Path) -> Result<usize, FileError> {
    let (unfinished, file) = Unfinished::create(output)?;
    let rows = parquet::write(signals, BufWriter::new(file)).map_err(io_error(unfinished.path()))?;
    unfinished.put_in_place()?;
    Ok(rows)
}

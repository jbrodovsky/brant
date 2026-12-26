//! Reads what flight logs say about the navigation, in one form for every autopilot.
//!
//! [`read_flight`] takes a log of PX4 (ULog, `.ulg`), of ArduPilot (DataFlash, `.bin`) or of Brant (`.mcap`), and gives
//! a [`Flight`]. Which one it is, the file itself says, whatever its name.
//!
//! The names that PX4 changed between its releases are mapped, from release 1.6 on. A damaged or shortened file gives
//! what can be read of it, and [`Flight::damage`] says how much couldn't.
//!
//! [`convert`] writes what the sensors measured into a log for `strapdown replay`, and [`export`] writes all numbers over
//! time into a Parquet file.
//!
//! [`read_events`] gives all that the sensors measured in a log of Brant, also while no estimator was running.
//!
//! The readers of the two foreign formats give any other message as a [`Table`], too: see [`ulog`] and [`dataflash`].
//!
//! # Examples
//!
//! ```no_run
//! use std::path::Path;
//!
//! let flight = brant_logs::read_flight(Path::new("flight.ulg"))?;
//! println!("{} logged {:.0} s", flight.autopilot, flight.logged.duration());
//! # Ok::<(), brant_logs::ReadError>(())
//! ```

mod aiding;
mod bytes;
mod convert;
mod error;
mod export;
mod flight;
mod format;
mod raw;
mod recording;
mod series;
mod source;
mod table;

use std::fs::{self, File};
use std::io::{self, Read as _};
use std::path::Path;

pub use convert::{Conversion, ConvertError, Run, SampleCount, convert, read_runs};
pub use error::ReadError;
pub use export::{Export, ExportError, export};
pub use flight::{
    Autopilot, Bias, BiasOf, Event, EventKind, Flight, GnssFix, Innovations, Measurement, Refusals, SetDelay, State,
    Stream, Threat, Vibration,
};
pub use format::{dataflash, ulog};
pub use raw::{raw_item, read_events};
pub use series::{Series, Span, is_within};
pub use table::{Damage, Loss, Table, Tables, Text};

use aiding::AidingSample;
use recording::{Attitude, ImuSample, Recording};

/// How a log of Brant starts, as every MCAP file does.
const MCAP: [u8; 5] = [0x89, b'M', b'C', b'A', b'P'];

/// Reads what the log at `path` says about the navigation.
///
/// # Errors
///
/// Returns a [`ReadError`] if the file can't be read, is of no format that this crate knows, or says nothing on
/// navigation.
pub fn read_flight(path: &Path) -> Result<Flight, ReadError> {
    let flight = match read_foreign(path)? {
        Some(foreign) => foreign.flight(),
        None => source::brant::flight(path)?,
    };
    flight.ok_or_else(|| ReadError::Empty { path: path.to_owned() })
}

/// Reads what the log at `path` says about the navigation, with all that its sensors measured. `None` if it is a log of
/// Brant.
fn read_recording(path: &Path) -> Result<Option<Recording>, ReadError> {
    let Some(foreign) = read_foreign(path)? else {
        return Ok(None);
    };
    let flight = foreign
        .flight()
        .ok_or_else(|| ReadError::Empty { path: path.to_owned() })?;
    let (imu, mut attitudes) = foreign.motion();
    attitudes.sort_by_key(|attitude| attitude.time_us);
    let mut aiding = foreign.aiding();
    aiding.sort_by_key(|sample| sample.time_us);
    Ok(Some(Recording {
        flight,
        imu,
        attitudes,
        aiding,
    }))
}

/// The tables of a log of another autopilot.
enum Foreign {
    Px4(Tables),
    ArduPilot(Tables),
}

impl Foreign {
    fn flight(&self) -> Option<Flight> {
        match self {
            Self::Px4(log) => source::px4::flight(log),
            Self::ArduPilot(log) => source::ardupilot::flight(log),
        }
    }

    /// What the IMU measured, and the attitude that the estimator had.
    fn motion(&self) -> (Vec<ImuSample>, Vec<Attitude>) {
        match self {
            Self::Px4(log) => (source::px4::imu(log), source::px4::attitudes(log)),
            Self::ArduPilot(log) => (source::ardupilot::imu(log), source::ardupilot::attitudes(log)),
        }
    }

    /// What the barometer, the magnetometer and the airspeed sensor measured, one sensor after the other.
    fn aiding(&self) -> Vec<AidingSample> {
        match self {
            Self::Px4(log) => source::px4::aiding(log),
            Self::ArduPilot(log) => source::ardupilot::aiding(log),
        }
    }
}

/// Reads the log at `path`, or gives `None` if it is one of Brant.
fn read_foreign(path: &Path) -> Result<Option<Foreign>, ReadError> {
    let failed = |cause| ReadError::Io {
        path: path.to_owned(),
        cause,
    };
    let start = first_bytes(path).map_err(failed)?;
    if start.starts_with(&MCAP) {
        return Ok(None);
    }
    if start.starts_with(&ulog::MAGIC) {
        let log = ulog::read(&fs::read(path).map_err(failed)?, source::px4::TOPICS)
            .map_err(|_| ReadError::Incompatible { path: path.to_owned() })?;
        return Ok(Some(Foreign::Px4(log)));
    }
    if start.starts_with(&dataflash::MAGIC) {
        let bytes = fs::read(path).map_err(failed)?;
        let log = dataflash::read(&bytes, source::ardupilot::MESSAGES);
        return Ok(Some(Foreign::ArduPilot(log)));
    }
    Err(ReadError::UnknownFormat { path: path.to_owned() })
}

/// The first bytes of the file at `path`, which say what it is.
fn first_bytes(path: &Path) -> io::Result<Vec<u8>> {
    let mut start = Vec::new();
    File::open(path)?.take(16).read_to_end(&mut start)?;
    Ok(start)
}

/// The README, so that its examples are compiled with the documentation tests.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct Readme;

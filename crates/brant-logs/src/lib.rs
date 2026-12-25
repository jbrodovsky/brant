//! Reads what flight logs say about the navigation, in one form for every autopilot.
//!
//! [`read_flight`] takes a log of PX4 (ULog, `.ulg`), of ArduPilot (DataFlash, `.bin`) or of Brant (`.mcap`), and gives
//! a [`Flight`]. Which one it is, the file itself says, whatever its name.
//!
//! The names that PX4 changed between its releases are mapped, from release 1.6 on. A damaged or shortened file gives
//! what can be read of it, and [`Flight::damage`] says how much couldn't.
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

mod bytes;
mod error;
mod flight;
mod format;
mod series;
mod source;
mod table;

use std::fs::{self, File};
use std::io::{self, Read as _};
use std::path::Path;

pub use error::ReadError;
pub use flight::{
    Autopilot, Bias, BiasOf, Event, EventKind, Flight, GnssFix, Innovations, Measurement, Refusals, SetDelay, State,
    Stream, Threat, Vibration,
};
pub use format::{dataflash, ulog};
pub use series::{Series, Span, is_within};
pub use table::{Damage, Loss, Table, Tables, Text};

/// How a log of Brant starts, as every MCAP file does.
const MCAP: [u8; 5] = [0x89, b'M', b'C', b'A', b'P'];

/// Reads what the log at `path` says about the navigation.
///
/// # Errors
///
/// Returns a [`ReadError`] if the file can't be read, is of no format that this crate knows, or says nothing on
/// navigation.
pub fn read_flight(path: &Path) -> Result<Flight, ReadError> {
    let failed = |cause| ReadError::Io {
        path: path.to_owned(),
        cause,
    };
    let start = first_bytes(path).map_err(failed)?;
    let flight = if start.starts_with(&MCAP) {
        source::brant::flight(path)?
    } else if start.starts_with(&ulog::MAGIC) {
        let log = ulog::read(&fs::read(path).map_err(failed)?, source::px4::TOPICS)
            .map_err(|_| ReadError::Incompatible { path: path.to_owned() })?;
        source::px4::flight(&log)
    } else if start.starts_with(&dataflash::MAGIC) {
        let bytes = fs::read(path).map_err(failed)?;
        source::ardupilot::flight(&dataflash::read(&bytes, source::ardupilot::MESSAGES))
    } else {
        return Err(ReadError::UnknownFormat { path: path.to_owned() });
    };
    flight.ok_or_else(|| ReadError::Empty { path: path.to_owned() })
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

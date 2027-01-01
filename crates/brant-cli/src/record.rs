//! Reads the sensors of a Linux computer, navigates with them, and writes a log that can be replayed.
//!
//! [`record`] opens an IMU, and a GNSS receiver and motion capture if [`RecordConfig`] names them.
//! The vehicle has to stand at first. Once it has stood for 10 s and its place is known, from a sensor or from the config, an
//! estimator starts. The
//! log has everything that the estimator gets and what came of it, so `brant doctor compare` can run other filters over it.
//!
//! **None of this has read a real device yet**, only simulated ones that send the same bytes.
//!
//! What the sensors measure while no estimator is running is in the log too, but a replay passes over it.
//! [`read_events`](brant::logs::read_events) gives it.
//!
//! If the estimator fails, for example after a long hole in the IMU data, the vehicle has to stand again, and the same log
//! goes on with another run.

mod devices;
mod error;
mod mocap;
mod navigator;
mod notes;
mod start;
mod summary;
#[cfg(test)]
mod tests;

use std::path::Path;

#[cfg(target_os = "linux")]
use brant_drivers::serial::Clock;
use strapdown::Micros;

pub use error::RecordError;
pub use summary::RecordSummary;

use crate::config::RecordConfig;
use devices::{Devices, Line, Sensor};
use navigator::Navigator;
use notes::Notes;

/// Reads the devices of `config` until `is_over`, and writes the log to a new file at `output`.
///
/// `tell` gets a line of text now and then: what the start is still waiting for, where the vehicle is, and which device has
/// stopped working. No device ends the recording by falling silent, and one that comes back is used again.
///
/// # Errors
///
/// Returns a [`RecordError`] if a setting can't be used, if there is a file at `output` already, if the IMU or the
/// motion-capture socket can't be set up at the start, or if the log can't be written.
#[cfg(target_os = "linux")]
pub fn record(
    config: &RecordConfig,
    output: &Path,
    is_over: impl Fn() -> bool,
    tell: impl FnMut(&str),
) -> Result<RecordSummary, RecordError> {
    if output.symlink_metadata().is_ok() {
        return Err(RecordError::Exists {
            path: output.to_owned(),
        });
    }
    let clock = Clock::start();
    let devices = devices::open(config)?;
    run(config, output, devices, || clock.now(), is_over, tell)
}

/// There is no such thing on other systems than Linux.
///
/// # Errors
///
/// Returns [`RecordError::NotLinux`].
#[cfg(not(target_os = "linux"))]
pub fn record(
    _: &RecordConfig,
    _: &Path,
    _: impl Fn() -> bool,
    _: impl FnMut(&str),
) -> Result<RecordSummary, RecordError> {
    Err(RecordError::NotLinux)
}

fn run<L: Line, S: Sensor>(
    config: &RecordConfig,
    output: &Path,
    mut devices: Devices<L, S>,
    now: impl Fn() -> Micros,
    is_over: impl Fn() -> bool,
    mut tell: impl FnMut(&str),
) -> Result<RecordSummary, RecordError> {
    // A chip that doesn't answer leaves no file behind.
    devices.set_up(now())?;
    devices.open_mocap(config.mocap.as_ref())?;
    let mut navigator = Navigator::new(config, output)?;
    tell("Let the vehicle stand, or speed up and turn if it can't. Ctrl-C ends the recording.");
    if let Some(warning) = start::warning(config) {
        tell(warning);
    }
    let mut notes = Notes::default();
    while !is_over() {
        for event in devices.read(&now) {
            navigator.handle(&event)?;
        }
        let time = now();
        navigator.start_if_ready(time)?;
        for line in notes.lines(time, &devices, &mut navigator) {
            tell(&line);
        }
    }
    navigator.finish()
}

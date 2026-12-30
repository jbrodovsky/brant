//! Trips on simulated water: a boat goes through a whole mission, from its pier back to it.
//!
//! This is [`fly`](mod@crate::fly) for a boat. It takes the same mission files, runs the same commander and navigation, and its
//! [`run`] writes the same kinds of files to the output folder:
//!
//! - `sail.mcap`, a [log](strapdown_cli::log) that `strapdown replay` can replay.
//! - `track.svg`, a plot of the way from above.
//! - `speed-heading.svg`, a plot of the speed over the ground and of the heading over time.
//!
//! A trip that ends badly leaves those of an older one as they were, and its log is `failed-sail.mcap`.
//!
//! The boat is moored until it knows where it is and is armed. Then its mooring is let go. Its water has a current and waves, but no
//! wind, no shore and no other boats.

use crate::config::SailConfig;
use crate::extension::{Extension, Table};
use crate::fly::{FlightError, FlightSummary, boat};

/// Sails as `config` says, and writes the results to its output folder. See the [module](self) for what these are.
///
/// # Errors
///
/// Returns a [`FlightError`]. Before the start, that is if a setting can't be used, if the mission file can't be read, or if the boat
/// can't hold its own against the current. After it, that is a [`FlightError::EndedBadly`] if the boat takes more than twice as long
/// as it should, or if a part fails. Then the log is kept, and the error has the summary up to there.
///
/// # Examples
///
/// ```no_run
/// use std::path::Path;
///
/// use brant_cli::config::SailConfig;
/// use brant_cli::fly::FlightError;
/// use brant_cli::sail::run;
///
/// let config = SailConfig::read(Path::new("examples/sail.toml"))?;
/// println!("{}", run(&config)?);
/// # Ok::<(), FlightError>(())
/// ```
pub fn run(config: &SailConfig) -> Result<FlightSummary, FlightError> {
    boat::run(config)
}

/// [`run`], with an [extension](crate::extension) that takes part. `table` is what the config file has for it, and
/// [`SailConfig::read_extended`] reads both.
///
/// # Errors
///
/// Those of [`run`]. It is also a [`FlightError::Setting`] if the extension can't use its `table`, and a
/// [`BadEnd::Extension`](crate::fly::BadEnd::Extension) if it can't go on.
pub fn run_extended(
    config: &SailConfig,
    extension: &dyn Extension,
    table: Table,
) -> Result<FlightSummary, FlightError> {
    boat::run_extended(config, extension, table)
}

/// Whether the boat can sail as `config` says, as far as that can be told before the start. Nothing is written, and the section
/// `[output]` isn't checked.
///
/// # Errors
///
/// Returns the [`FlightError`] that [`run`] would return before the start.
pub fn check(config: &SailConfig) -> Result<(), FlightError> {
    boat::check(config)
}

/// How long the trip of `config` will be and how large its log gets, if it takes more than an hour of simulated time.
///
/// # Errors
///
/// Returns a [`FlightError`] if the start or the mission can't be used.
pub fn warning(config: &SailConfig) -> Result<Option<String>, FlightError> {
    boat::warning(config)
}

/// Sails as [`run`] does and calls `warn` before a long simulation.
///
/// # Errors
///
/// Returns a [`FlightError`] if the trip can't be prepared or completed.
pub fn run_with_warning(config: &SailConfig, warn: impl FnOnce(&str)) -> Result<FlightSummary, FlightError> {
    boat::run_with_warning(config, warn)
}

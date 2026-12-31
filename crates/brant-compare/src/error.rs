//! What can go wrong with a comparison.

use std::error::Error;
use std::io;
use std::path::PathBuf;

use brant_cli::config::ConfigError;
use brant_cli::fly::FlightError;
use strapdown::NavError;
use strapdown_cli::log::LogError;

/// Why a flight can't be compared. An autopilot that crashes or gives up is no such error: that is a result.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum CompareError {
    /// The config or the mission file can't be used.
    #[error(transparent)]
    Config(#[from] ConfigError),
    /// Brant refuses the config, or could not write its log.
    #[error(transparent)]
    Flight(#[from] FlightError),
    /// Brant's log can't be read.
    #[error(transparent)]
    Log(#[from] LogError),
    /// The simulation failed.
    #[error("the simulation failed: {0}")]
    Simulation(#[from] NavError),
    /// The mission has something that can't be compared.
    #[error("the mission can't be compared: {0}")]
    Mission(&'static str),
    /// PX4 can't be started, or doesn't connect.
    #[error("PX4 at {}: {problem}", path.display())]
    Px4 {
        /// Its program, or the folder for its files.
        path: PathBuf,
        /// What is wrong.
        problem: String,
    },
    /// The connection to PX4 broke.
    #[error("the connection to PX4: {0}")]
    Connection(#[from] io::Error),
    /// The program on the computer beside PX4 can't go on.
    #[error("the companion computer: {0}")]
    Companion(Box<dyn Error + Send + Sync>),
}

//! What can go wrong with a recording.

use std::path::PathBuf;

use strapdown::NavError;
use strapdown_cli::log::LogError;

/// Why there is no recording, or why it ended.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum RecordError {
    /// A setting can't be used.
    #[error("{section}: {problem}")]
    Setting {
        /// The section of the config.
        section: &'static str,
        /// Which key, and why.
        problem: String,
    },
    /// There is a file already, and a recording can't be made again.
    #[error("{}: there is such a file already, and it stays as it is. Choose another name", path.display())]
    Exists {
        /// The file.
        path: PathBuf,
    },
    /// The file for the log couldn't be made.
    #[error("{}: {cause}", path.display())]
    File {
        /// The file.
        path: PathBuf,
        /// What the operating system said.
        cause: std::io::Error,
    },
    /// The bus of the IMU couldn't be opened, or the chip doesn't answer as it should.
    #[error("[imu]: {}: {problem}", bus.display())]
    Imu {
        /// The bus.
        bus: PathBuf,
        /// What is wrong.
        problem: String,
    },
    /// The log couldn't be written.
    #[error(transparent)]
    Log(#[from] LogError),
    /// Only Linux gives a program its SPI buses.
    #[error("only a Linux computer can record, as only there a program can read an SPI bus")]
    NotLinux,
}

impl RecordError {
    /// What the filter says of the settings in `section`.
    pub(super) fn setting(section: &'static str) -> impl Fn(NavError) -> Self {
        move |problem| Self::Setting {
            section,
            problem: problem.to_string(),
        }
    }
}

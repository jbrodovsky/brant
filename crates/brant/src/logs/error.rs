//! Why a log can't be read.

use std::path::PathBuf;

use strapdown_cli::log::LogError;

/// Why a log can't be read.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum ReadError {
    /// The file could not be opened or read.
    #[error("{}: {cause}", path.display())]
    Io {
        /// The file.
        path: PathBuf,
        /// What the operating system said.
        cause: std::io::Error,
    },
    /// The file starts like no log that this module knows.
    #[error("{}: not a PX4 ULog, an ArduPilot DataFlash log or a Brant log", path.display())]
    UnknownFormat {
        /// The file.
        path: PathBuf,
    },
    /// The ULog says that only a newer reader understands it.
    #[error("{}: this ULog has features that this version can't read", path.display())]
    Incompatible {
        /// The file.
        path: PathBuf,
    },
    /// The file has no message that says anything on navigation.
    #[error("{}: there is nothing on navigation in this log", path.display())]
    Empty {
        /// The file.
        path: PathBuf,
    },
    /// The log of Brant can't be read.
    #[error(transparent)]
    Brant(#[from] LogError),
}

//! What can go wrong with a map.

use std::io;
use std::path::PathBuf;

use strapdown::NavError;

/// Why a map can't be made or written.
#[derive(Debug, thiserror::Error)]
pub enum MapError {
    /// A file can't be written.
    #[error("can't use {path}: {source}")]
    File {
        /// The file.
        path: PathBuf,
        /// Why not.
        source: io::Error,
    },
    /// There is nothing to save, or no name to save it under.
    #[error("the map can't be saved: {0}")]
    Unsaved(&'static str),
    /// The map would need more cells than it may have. One wrong pose, far away, does that.
    #[error("the map would have more than {most} cells")]
    TooLarge {
        /// How many it may have.
        most: usize,
    },
    /// A number can't be used.
    #[error(transparent)]
    Number(#[from] NavError),
}

/// Checks that a number is finite and more than zero.
pub(crate) const fn check_positive(number: f64, what: &'static str) -> Result<(), NavError> {
    if !number.is_finite() {
        return Err(NavError::NonFinite { what });
    }
    if number <= 0.0 {
        return Err(NavError::Invalid { what });
    }
    Ok(())
}

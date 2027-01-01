//! What can go wrong with a simulated room.

use std::io;
use std::path::{Path, PathBuf};

use strapdown::NavError;

use crate::world::SurroundingsError;

/// Why a floor plan or surroundings can't be read, or a sensor can't be simulated.
#[derive(Debug, thiserror::Error)]
pub enum WorldError {
    /// A file can't be read.
    #[error("can't read {path}: {source}")]
    Read {
        /// The file.
        path: PathBuf,
        /// Why not.
        source: io::Error,
    },
    /// A picture isn't one.
    #[error("can't read {path}: {source}")]
    Picture {
        /// The file.
        path: PathBuf,
        /// Why not.
        source: image::ImageError,
    },
    /// The TOML of a floor plan or of surroundings isn't right.
    #[error("the file isn't right: {0}")]
    Toml(#[from] toml::de::Error),
    /// TOML has no word for a part of the surroundings.
    #[error("the surroundings can't be written: {0}")]
    Write(#[from] toml::ser::Error),
    /// A part of the surroundings can't be.
    #[error(transparent)]
    Surroundings(#[from] SurroundingsError),
    /// A number can't be used.
    #[error(transparent)]
    Number(#[from] NavError),
}

/// The text of a file.
pub(super) fn read(path: &Path) -> Result<String, WorldError> {
    std::fs::read_to_string(path).map_err(|source| WorldError::Read {
        path: path.to_owned(),
        source,
    })
}

/// Checks that a number is finite and more than zero.
pub(super) fn check_positive(number: f64, what: &'static str) -> Result<(), NavError> {
    check_not_negative(number, what)?;
    if number <= 0.0 {
        return Err(NavError::Invalid { what });
    }
    Ok(())
}

/// Checks that a number is finite and not negative.
pub(super) const fn check_not_negative(number: f64, what: &'static str) -> Result<(), NavError> {
    if !number.is_finite() {
        return Err(NavError::NonFinite { what });
    }
    if number < 0.0 {
        return Err(NavError::Invalid { what });
    }
    Ok(())
}

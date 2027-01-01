//! What can go wrong before anything is seen.

use thiserror::Error;

/// Why a picture, a camera or a tag can't be used.
#[derive(Clone, Debug, PartialEq, Error)]
#[non_exhaustive]
pub enum TagError {
    /// The picture doesn't have the size that it should have.
    #[error("a picture of {width} times {height} pixels can't have {pixels}")]
    PictureSize {
        /// Its pixels in a row.
        width: usize,
        /// Its rows.
        height: usize,
        /// How many pixels came.
        pixels: usize,
    },
    /// The calibration doesn't have what it takes.
    #[error("the calibration of the camera has no usable `{0}`")]
    Calibration(&'static str),
    /// The camera has a lens that this crate has no model for.
    #[error("the calibration is for the lens model `{0}`, and only `plumb_bob` is known")]
    LensModel(String),
    /// A number can't be right.
    #[error("{0}")]
    Setting(&'static str),
    /// Two tags have the same number.
    #[error("two tags have the number {0}, so nobody can tell them apart")]
    SameNumber(u16),
}

//! What can go wrong while a config file is set up.

use std::io;
use std::path::{Path, PathBuf};

/// Why there is no new config file.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum SetupError {
    /// There is a file of this name, which may be somebody's work.
    #[error("{} is there already, and stays as it is: choose another name", path.display())]
    Exists {
        /// The file.
        path: PathBuf,
    },
    /// The file can't be written.
    #[error("can't write {}: {cause}", path.display())]
    Write {
        /// The file.
        path: PathBuf,
        /// Why not.
        cause: io::Error,
    },
    /// The answers ended before the last question.
    #[error("the answers ended before the last question, so no file was written")]
    Ended,
    /// A question can't be asked, or its answer can't be read.
    #[error("can't ask any further, so no file was written: {0}")]
    Talk(io::Error),
    /// The template lacks what an answer is for. That is a mistake in this program.
    #[error("the template has no `{key}` in `{section}`: please report this")]
    Template {
        /// The section, with its brackets.
        section: &'static str,
        /// The key.
        key: &'static str,
    },
}

impl SetupError {
    /// Fails if there is something at `file` already.
    pub(super) fn refuse_existing(file: Option<&Path>) -> Result<(), Self> {
        file.filter(|path| path.exists())
            .map_or(Ok(()), |path| Err(Self::Exists { path: path.to_owned() }))
    }
}

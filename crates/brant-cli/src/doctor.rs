//! Says what is wrong with the navigation in a flight log.

use std::fs;
use std::io;
use std::path::{Path, PathBuf};

use brant::doctor::{Diagnosis, diagnose, report};
use brant::logs::read_flight;
use thiserror::Error;

/// Why a log could not be examined, or a report not be written.
#[derive(Debug, Error)]
#[non_exhaustive]
pub enum DoctorError {
    /// The log could not be read.
    #[error(transparent)]
    Log(#[from] brant::logs::ReadError),
    /// A report could not be written.
    #[error("{}: {cause}", path.display())]
    Write {
        /// The file.
        path: PathBuf,
        /// What the operating system said.
        cause: io::Error,
    },
    /// A report could not be made.
    #[error("the diagnosis has no form in JSON: {0}")]
    Json(#[from] serde_json::Error),
    /// The report would replace the log.
    #[error("{}: this is the log itself, so no report is written there", .0.display())]
    IsTheLog(PathBuf),
}

/// Reads the log at `path`, and looks for what is wrong with the navigation.
///
/// # Errors
///
/// Returns [`DoctorError::Log`] if there is no log that can be read.
pub fn examine(path: &Path) -> Result<Diagnosis, DoctorError> {
    Ok(diagnose(&read_flight(path)?))
}

/// Writes `diagnosis` of the `log` as an HTML page to `path`.
///
/// # Errors
///
/// Returns [`DoctorError::Write`] if the file can't be written, and [`DoctorError::IsTheLog`] if it is the log.
pub fn write_html(diagnosis: &Diagnosis, log: &Path, path: &Path) -> Result<(), DoctorError> {
    let title = log.file_name().unwrap_or(log.as_os_str()).to_string_lossy();
    write(log, path, &report::html(diagnosis, &title))
}

/// Writes `diagnosis` of the `log` as JSON to `path`.
///
/// # Errors
///
/// Returns [`DoctorError::Json`] if the diagnosis can't be put into JSON, [`DoctorError::Write`] if the file can't be
/// written, and [`DoctorError::IsTheLog`] if it is the log.
pub fn write_json(diagnosis: &Diagnosis, log: &Path, path: &Path) -> Result<(), DoctorError> {
    let mut text = report::json(diagnosis)?;
    text.push('\n');
    write(log, path, &text)
}

/// Writes a plain-text summary as a standalone HTML report.
///
/// # Errors
///
/// Returns [`DoctorError::Write`] if the file can't be written, or [`DoctorError::IsTheLog`] if it is the input.
pub fn write_summary_html(title: &str, summary: &str, input: &Path, path: &Path) -> Result<(), DoctorError> {
    let escape = |text: &str| text.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;");
    let title = escape(title);
    let summary = escape(summary);
    let page = format!(
        "<!doctype html>\n<html lang=\"en\"><meta charset=\"utf-8\">\n<title>{title}</title>\n<h1>{title}</h1>\n<pre>{summary}</pre>\n</html>\n"
    );
    write(input, path, &page)
}

/// Writes `text` to `path`, unless that is the `log`.
pub(crate) fn write(log: &Path, path: &Path, text: &str) -> Result<(), DoctorError> {
    if crate::results::is_same_file(log, path) {
        return Err(DoctorError::IsTheLog(path.to_owned()));
    }
    fs::write(path, text).map_err(|cause| DoctorError::Write {
        path: path.to_owned(),
        cause,
    })
}

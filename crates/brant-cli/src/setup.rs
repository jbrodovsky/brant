//! New config files, for somebody who has none to start from.
//!
//! [`FileKind::template`] is a file that works as it is. It has all options, and those that aren't needed are commented
//! out, with their defaults. [`guide`] asks a few questions about a flight, and fills the answers in. [`guide_route`] and
//! [`guide_mission`] do so for the other two files of a flight.
//!
//! **An option that is commented out has its `#` right in front of the key**, and an explanation has a space after it.
//! The tests go by that: they take each option in, and compare it with the default. They also ask the types of
//! [`config`](crate::config) for their keys, and fail if one isn't in the template.

mod console;
mod error;
mod guided;
mod mission;
mod route;
mod template;

use std::fs::{self, File};
use std::io::{self, Write};
use std::path::Path;

pub use error::SetupError;
pub use guided::{Guided, guide};
pub use mission::guide_mission;
pub use route::guide_route;

/// A kind of config file.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FileKind {
    /// A [`FlightConfig`](crate::config::FlightConfig), for `brant fly`.
    Flight,
    /// A [`RouteConfig`](crate::config::RouteConfig), for `[route].file`.
    Route,
    /// A [`MissionConfig`](crate::config::MissionConfig), which a flight names.
    Mission,
    /// A [`DriveFile`](crate::config::DriveFile), for `brant drive`.
    Drive,
    /// A [`SailConfig`](crate::config::SailConfig), for `brant sail`.
    Sail,
    /// A [`RecordConfig`](crate::config::RecordConfig), for a hardware recording.
    Record,
    /// A [`TagsConfig`](crate::config::TagsConfig), for AprilTag localization.
    Tags,
}

impl FileKind {
    /// A file of this kind that works as it is, with every option and what it does.
    ///
    /// # Examples
    ///
    /// ```
    /// use brant_cli::config::{FlightConfig, VehicleKind};
    /// use brant_cli::setup::FileKind;
    ///
    /// let config: FlightConfig = toml::from_str(FileKind::Flight.template())?;
    /// assert_eq!(config.vehicle.kind(), VehicleKind::Multirotor);
    /// # Ok::<(), toml::de::Error>(())
    /// ```
    pub const fn template(self) -> &'static str {
        match self {
            Self::Flight => include_str!("../templates/flight.toml"),
            Self::Route => include_str!("../templates/route.toml"),
            Self::Mission => include_str!("../templates/mission.toml"),
            Self::Drive => include_str!("../templates/drive.toml"),
            Self::Sail => include_str!("../templates/sail.toml"),
            Self::Record => include_str!("../templates/record.toml"),
            Self::Tags => include_str!("../templates/tags.toml"),
        }
    }
}

/// Writes `text` to a new file at `path`.
///
/// # Errors
///
/// Returns a [`SetupError`] if there is such a file already, which stays as it is, or if it can't be written.
pub fn write_new(path: &Path, text: &str) -> Result<(), SetupError> {
    let written = File::create_new(path).and_then(|mut file| {
        let written = file.write_all(text.as_bytes());
        if written.is_err() {
            // Half a file would be in the way of the next try. If it can't be removed, the first error still says more.
            fs::remove_file(path).ok();
        }
        written
    });
    written.map_err(|cause| match cause.kind() {
        io::ErrorKind::AlreadyExists => SetupError::Exists { path: path.to_owned() },
        _ => SetupError::Write {
            path: path.to_owned(),
            cause,
        },
    })
}

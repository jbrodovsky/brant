//! What a flight does: the world that it is in, the autopilot's parts, the mission and where its output goes. What a
//! mission is planned for. And which devices a recording reads, and where tags hang.
//!
//! `brant fly` takes a [`FlightConfig`], `brant drive` a [`DriveFile`], `brant sail` a [`SailConfig`], `brant plan` a [`RouteConfig`], `brant record` a
//! [`RecordConfig`], and `brant tags` a [`TagsConfig`]. Each is made in code or read from a TOML file, with the same result.
//!
//! **A path in a config is relative to the folder in which the program runs**, not to that of the
//! config file. An unknown key or part is an error.
//!
//! **The name of a key ends in the unit of its number**, if it has one: `_m_s` stands for m/s, and `_ut` for microteslas.
//!
//! The estimator and the output of a flight have the settings of those of a replay, so their types are from
//! [`strapdown_cli::config`].

mod drive;
mod flight;
mod local;
mod mavlink;
mod mission;
mod navigation;
mod pace;
mod record;
mod route;
mod sail;
mod sections;
mod sensors;
mod tags;

use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};

use serde::de::value::MapAccessDeserializer;
use serde::de::{DeserializeOwned, DeserializeSeed, IntoDeserializer, MapAccess, Visitor};
use serde::{Deserialize, Deserializer};

use crate::extension::Table;

use drive::DriveSections;
use flight::FlightFile;
use sail::SailFile;

pub use drive::{DriveFile, MapConfig, PlaceConfig, RobotConfig, RobotKind, RoomsSource, ZoneConfig};
pub use flight::{
    ArmingConfig, ControllerConfig, ControllerKind, FlightConfig, GuidanceConfig, ImuFailureConfig, ImuFailureKind,
    LegConfig, MissionSource, OrbitDirection, OutageConfig, SimulatorKind, SimulatorSource, StartConfig, VehicleConfig,
    VehicleKind, WindConfig,
};
pub use local::{LocalFrameConfig, LocalStartConfig, PoseSensorConfig};
pub use mavlink::{MavlinkConfig, OdometryConfig};
pub(crate) use mission::geofences;
pub use mission::{FenceConfig, FenceError, FenceKind, HeightsConfig, ItemConfig, MissionConfig};
pub use navigation::{FrameKind, NavigationConfig, NavigationStartConfig, OriginConfig, PoseConfig, PoseKind};
pub use pace::{PaceControl, PaceError};
pub use record::{ImuChipConfig, ReceiverConfig, RecordConfig, SensorAxis, StartHeadingConfig};
pub use route::{GoalConfig, GroundConfig, HillConfig, RouteConfig, RouteStartConfig};
pub use sail::{BoatConfig, BoatKind, CurrentConfig, SailConfig, WaterSource, WavesConfig};
pub use sensors::{
    AirspeedConfig, BaroConfig, BaroModel, GnssConfig, GnssModel, ImuConfig, ImuKey, LastingErrorConfig, LidarModel,
    LidarSensorConfig, MagConfig, MagModel, OdometryKind, OdometrySensorConfig, RangeConfig, SensorsConfig,
};
pub use strapdown_cli::config::{Date, EstimatorConfig, EstimatorKind, LateMeasurements, Output};
pub use tags::{MountingConfig, Surface, TagConfig, TagUncertaintyConfig, TagsConfig};

/// Why a config file cannot be used. A command checks the values after it has read them, and has its own errors for
/// those.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum ConfigError {
    /// The file could not be read.
    #[error("{}: {cause}", path.display())]
    Io {
        /// The config file.
        path: PathBuf,
        /// What the operating system said.
        cause: std::io::Error,
    },
    /// The file is not TOML, lacks a key, or has a key or a part that is not known.
    // The text of a TOML error ends in a line break.
    #[error("{}: {}", path.display(), cause.to_string().trim_end())]
    Toml {
        /// The config file.
        path: PathBuf,
        /// Where it is wrong, and how.
        cause: toml::de::Error,
    },
    /// The file is for a replay, which `strapdown replay` does.
    #[error(
        "{}: `kind = \"recording\"` in `[source]` is for a replay: use `strapdown replay`",
        path.display()
    )]
    IsAReplay {
        /// The config file.
        path: PathBuf,
    },
    /// The section `[navigation]` can't be used as it is.
    #[error("{}: {problem}", path.display())]
    Navigation {
        /// The config file.
        path: PathBuf,
        /// Which setting, and what to do.
        problem: String,
    },
    /// The [extension](crate::extension) of the program has the name of a section that a flight, a drive or a trip has anyway.
    #[error("an extension can't be called `{name}`: that is a section of the config files of `brant` itself")]
    ReservedName {
        /// The name of the extension.
        name: String,
    },
}

/// What a config file says, and a warning about what of it isn't used.
type Read<C> = Result<(C, Option<String>), ConfigError>;

/// The kind of a replay's source, for which there is another program.
const REPLAY: &str = "recording";

/// Reads the TOML file at `path`.
fn read_file<C: DeserializeOwned>(path: &Path) -> Result<C, ConfigError> {
    from_toml(path, &text_of(path)?)
}

fn text_of(path: &Path) -> Result<String, ConfigError> {
    fs::read_to_string(path).map_err(|cause| ConfigError::Io {
        path: path.to_owned(),
        cause,
    })
}

/// Reads the `text` of the file at `path`.
fn from_toml<C: DeserializeOwned>(path: &Path, text: &str) -> Result<C, ConfigError> {
    toml::from_str(text).map_err(|cause| ConfigError::Toml {
        path: path.to_owned(),
        cause,
    })
}

/// Reads the config file of a flight or a drive at `path`. If it is for a replay, the error says so.
fn read_flight<C: DeserializeOwned>(path: &Path) -> Result<C, ConfigError> {
    from_toml(path, &text_of_flight(path)?)
}

/// The same, and the table of this `name`, if there is one. It isn't a part of the flight. The name can't be that of a section of any
/// file in which an extension can have a table, or the extension would get what is meant for the flight.
fn read_flight_and<C: DeserializeOwned>(path: &Path, name: &str) -> Result<(C, Option<Table>), ConfigError> {
    let taken = [
        sections::names::<FlightFile>(),
        sections::names::<DriveSections>(),
        sections::names::<SailFile>(),
    ];
    if taken.concat().contains(&name) {
        return Err(ConfigError::ReservedName { name: name.to_owned() });
    }
    let text = text_of_flight(path)?;
    let refuse = |cause| ConfigError::Toml {
        path: path.to_owned(),
        cause,
    };
    let mut file: Table = from_toml(path, &text)?;
    let Some(value) = file.remove(name) else {
        // Its errors name the line.
        return Ok((from_toml(path, &text)?, None));
    };
    let table = value.try_into().map_err(refuse)?;
    Ok((file.try_into().map_err(refuse)?, Some(table)))
}

fn text_of_flight(path: &Path) -> Result<String, ConfigError> {
    let text = text_of(path)?;
    if source_kind(&text).as_deref() == Some(REPLAY) {
        return Err(ConfigError::IsAReplay { path: path.to_owned() });
    }
    Ok(text)
}

/// The `kind` in the `[source]` of a config file, if the text has one.
fn source_kind(text: &str) -> Option<String> {
    let file: toml::Table = toml::from_str(text).ok()?;
    Some(file.get("source")?.get("kind")?.as_str()?.to_owned())
}

/// The key of the one setting of an estimator whose default is another one in a flight than in a replay.
const LATE_MEASUREMENTS: &str = "late_measurements";
/// What a flight does with late measurements if its file doesn't say. The fixes of every real receiver come late.
const LATE_BY_DEFAULT: LateMeasurements = LateMeasurements::Rollback;

/// The one `[estimator]` section of a flight as it is written. The error for `[[estimator]]` says what to write.
#[derive(Clone, Debug, PartialEq)]
struct EstimatorSection {
    config: EstimatorConfig,
    /// The keys that the section has. For the others, the config has the default of a replay.
    stated: Vec<String>,
}

impl EstimatorSection {
    fn is_stated(&self, key: &str) -> bool {
        self.stated.iter().any(|stated| stated == key)
    }

    /// The keys about the IMU that the section has.
    fn about_every_imu(&self) -> Vec<ImuKey> {
        ImuKey::ALL
            .into_iter()
            .filter(|key| self.is_stated(key.name()))
            .collect()
    }

    /// The settings for a flight. What the section leaves out is as the `sensors` are, if the flight describes them.
    fn for_flight(self, sensors: Option<&SensorsConfig>) -> EstimatorConfig {
        let mut config = self.config.clone();
        if !self.is_stated(LATE_MEASUREMENTS) {
            config.late_measurements = LATE_BY_DEFAULT;
        }
        if let Some(sensors) = sensors {
            sensors.describe_to(&mut config, |key| self.is_stated(key));
        }
        config
    }
}

/// Passes the keys of a section on, and notes them.
struct Noting<'seen, A> {
    keys: A,
    stated: &'seen mut Vec<String>,
}

impl<'de, A: MapAccess<'de>> MapAccess<'de> for Noting<'_, A> {
    type Error = A::Error;

    fn next_key_seed<K: DeserializeSeed<'de>>(&mut self, seed: K) -> Result<Option<K::Value>, A::Error> {
        let Some(key) = self.keys.next_key::<String>()? else {
            return Ok(None);
        };
        self.stated.push(key.clone());
        seed.deserialize(key.into_deserializer()).map(Some)
    }

    fn next_value_seed<V: DeserializeSeed<'de>>(&mut self, seed: V) -> Result<V::Value, A::Error> {
        self.keys.next_value_seed(seed)
    }
}

impl<'de> Deserialize<'de> for EstimatorSection {
    fn deserialize<D: Deserializer<'de>>(section: D) -> Result<Self, D::Error> {
        struct Section;

        impl<'de> Visitor<'de> for Section {
            type Value = EstimatorSection;

            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("one section: write `[estimator]`, with single brackets, above the keys of the estimator")
            }

            fn visit_map<A: MapAccess<'de>>(self, keys: A) -> Result<Self::Value, A::Error> {
                let mut stated = Vec::new();
                let keys = Noting {
                    keys,
                    stated: &mut stated,
                };
                let config = EstimatorConfig::deserialize(MapAccessDeserializer::new(keys))?;
                Ok(EstimatorSection { config, stated })
            }
        }

        section.deserialize_map(Section)
    }
}

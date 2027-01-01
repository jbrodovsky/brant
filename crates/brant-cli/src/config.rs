//! What a flight, drive or boat trip does: the world, recording or hardware source, the autopilot's parts, the mission
//! or route, and where its output goes.
//!
//! `brant fly` takes a [`FlightConfig`], `brant drive` a [`DriveFile`], and `brant sail` a [`SailConfig`]. Standalone
//! route, recording and tag configs ([`RouteConfig`], [`RecordConfig`], [`TagsConfig`]) are also available in Rust and
//! embedded under `[route]`, `[source] kind = "hardware"` and `[sensors.tags]`. Each is made in code or read from a
//! TOML file, with the same result.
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
mod limits;
mod local;
mod mavlink;
mod mission;
mod navigation;
mod pace;
mod parts;
mod record;
mod robot;
mod route;
mod sail;
mod sections;
mod sensors;
mod signals;
mod tags;

use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};

use serde::de::value::MapAccessDeserializer;
use serde::de::{DeserializeOwned, DeserializeSeed, IntoDeserializer, MapAccess, Visitor};
use serde::{Deserialize, Deserializer};
use strapdown_physics::sensors::ImuModel;

use crate::extension::{Extension, Table};

use drive::DriveSections;
use flight::FlightFile;
use sail::SailFile;

pub use drive::{
    CoverConfig, DockConfig, DriveFile, DriveSource, LaneConfig, MapConfig, PlaceConfig, RobotConfig, RobotKind,
    ZoneConfig,
};
pub use flight::{
    ControllerConfig, FixedWingResponseConfig, FlightConfig, FlightSource, FlightVehicleConfig, GUIDANCE_PARAMETERS,
    GnssDriftConfig, GuidanceConfig, ImuFailureConfig, ImuFailureKind, LegConfig, MissionSource,
    MultirotorResponseConfig, OrbitDirection, OutageConfig, StartConfig, StartUncertaintyConfig, VehicleConfig,
    VehicleKind, WindConfig, guidance_parameter,
};
pub use limits::{ArmingConfig, FailsafeConfig};
pub use local::{LocalFrameConfig, LocalStartConfig, PoseSensorConfig};
pub use mavlink::{AxisDirection, MavlinkConfig, OdometryConfig, OdometryMountingConfig, OdometryStartConfig};
pub(crate) use mission::geofences;
pub use mission::{FenceConfig, FenceError, FenceKind, FenceProblem, HeightsConfig, ItemConfig, MissionConfig};
pub use navigation::{FrameKind, NavigationConfig, NavigationStartConfig, OriginConfig, PoseConfig, PoseKind};
pub use pace::{PaceControl, PaceError};
pub(crate) use parts::files_of;
pub use record::{ImuChipConfig, KnownStartConfig, MocapConfig, MocapUp, ReceiverConfig, RecordConfig, SensorAxis};
pub use robot::{DriveRouteConfig, LocalizationConfig, ManoeuvresConfig, MappingConfig, UnseenGround};
pub use route::{
    GoalConfig, GroundConfig, HillConfig, InlineRouteConfig, RouteConfig, RoutePlanConfig, RouteStartConfig,
};
pub use sail::{
    BoatConfig, BoatKind, CurrentConfig, SailConfig, SailGoalConfig, SailRouteConfig, SailSource, SteeringConfig,
    WavesConfig,
};
pub use sensors::{
    AirspeedConfig, BaroConfig, BaroModel, CameraSensorConfig, GnssConfig, GnssModel, ImuConfig, ImuKey,
    LastingErrorConfig, LidarModel, LidarSensorConfig, MagConfig, MagModel, OdometryKind, OdometrySensorConfig,
    RangeConfig, SensorsConfig, ToldImuConfig,
};
pub use signals::SignalsConfig;
pub use strapdown_cli::config::{
    BiasBlock, BlockRole, BlocksConfig, Date, EstimatorConfig, EstimatorKind, GnssDelayBlock, GnssErrorBlock,
    LateMeasurements, LeverArmBlock, MisalignmentBlock, Output, ScaleBlock, Scheme, WaterCurrentBlock, WindBlock,
};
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
    /// The file that `parts` names can't be used: it can't be read, or a part of it is wrong.
    #[error(transparent)]
    Parts(strapdown_cli::config::ConfigError),
    /// The section `[navigation]` can't be used as it is.
    #[error("{}: {problem}", path.display())]
    Navigation {
        /// The config file.
        path: PathBuf,
        /// Which setting, and what to do.
        problem: String,
    },
    /// A [block](crate::extension::BlockKind) of the program has the name of one that every config can have.
    #[error("a block of states of one's own can't be called `{key}`: `[estimator.blocks]` has such a block itself")]
    ReservedBlock {
        /// The name of the block.
        key: String,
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

/// Reads the TOML file at `path`.
fn read_file<C: DeserializeOwned>(path: &Path) -> Result<C, ConfigError> {
    from_toml(path, &text_of(path)?)
}

pub(crate) fn text_of(path: &Path) -> Result<String, ConfigError> {
    fs::read_to_string(path).map_err(|cause| ConfigError::Io {
        path: path.to_owned(),
        cause,
    })
}

/// Reads the `text` of the file at `path`.
pub(crate) fn from_toml<C: DeserializeOwned>(path: &Path, text: &str) -> Result<C, ConfigError> {
    toml::from_str(text).map_err(|cause| ConfigError::Toml {
        path: path.to_owned(),
        cause,
    })
}

/// A config file that can have an `[estimator]`.
trait HasEstimator {
    /// The section, if the file has one.
    fn estimator(&mut self) -> Option<&mut EstimatorSection>;
}

/// Reads the config file at `path`, with the `number` under its key if there is one, and the table of the `extension`. That isn't a part of the flight. Its name can't be that
/// of a section of any file in which an extension can have a table, or the extension would get what is meant for the flight.
fn read_file_and<C: DeserializeOwned + HasEstimator>(
    path: &Path,
    number: Option<(&str, f64)>,
    extension: Option<&dyn Extension>,
) -> Result<(C, Option<Table>), ConfigError> {
    let Some(extension) = extension else {
        return parts::read_file_and(path, number, None).map(|(config, _)| (config, None));
    };
    let taken = [
        sections::names::<FlightFile>(),
        sections::names::<DriveSections>(),
        sections::names::<SailFile>(),
    ];
    let name = extension.name();
    if taken.concat().contains(&name) {
        return Err(ConfigError::ReservedName { name: name.to_owned() });
    }
    let blocks = extension.blocks();
    let reserved = sections::names::<BlocksConfig>();
    if let Some(block) = blocks.iter().find(|block| reserved.contains(&block.key())) {
        return Err(ConfigError::ReservedBlock {
            key: block.key().to_owned(),
        });
    }
    let (mut config, taken) = parts::read_file_and::<C>(path, number, Some((name, &blocks)))?;
    if let Some(section) = config.estimator() {
        section.config.own_states = taken.own_states;
    }
    Ok((config, taken.table))
}

/// The file at `path`, whatever is in it.
pub(crate) fn table_of(path: &Path) -> Result<Table, ConfigError> {
    read_file(path)
}

/// Whether this config describes the drive of a robot. Only a drive can leave out its vehicle and still be simulated.
pub(crate) fn looks_like_drive(file: &Table) -> bool {
    let kind_of = |section: &str| file.get(section)?.get("kind")?.as_str();
    let has_none = !file.contains_key("vehicle");
    kind_of("vehicle") == Some("differential-drive") || (has_none && kind_of("source") == Some("simulator"))
}

/// Whether this config could be that of any vehicle: it plays a recording back and names neither its vehicle nor an estimator, which a drive has no
/// use for.
pub(crate) fn fits_every_vehicle(file: &Table) -> bool {
    let source = file.get("source").and_then(|source| source.get("kind")?.as_str());
    source == Some("recording")
        && !["vehicle", "estimator"]
            .iter()
            .any(|section| file.contains_key(*section))
}

/// Whether this config describes a boat trip.
pub(crate) fn looks_like_sail(file: &toml::Table) -> bool {
    let vehicle_kind = file
        .get("vehicle")
        .and_then(|vehicle| vehicle.get("kind"))
        .and_then(toml::Value::as_str);
    if vehicle_kind == Some("two-propellers") {
        return true;
    }
    let source = file.get("source");
    source.and_then(|source| source.get("current")).is_some() || source.and_then(|source| source.get("waves")).is_some()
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

/// The keys that say how the IMU measures. If a hardware recording omits all of them, it uses the ICM-42688-P model.
const HARDWARE_NOISE_KEYS: [&str; 3] = ["imu", "accel_noise_m_s2_per_sqrt_hz", "gyro_noise_rad_s_per_sqrt_hz"];

/// Default estimator for hardware recording: an EKF with the ICM-42688-P noise model and rollback for late fixes.
pub(crate) fn default_hardware_estimator() -> EstimatorConfig {
    let mut config = EstimatorConfig::new(EstimatorKind::Ekf);
    config.imu = Some(ImuModel::Icm42688p.into());
    config.late_measurements = LATE_BY_DEFAULT;
    config
}

impl EstimatorSection {
    /// The default EKF estimator used when a recording config omits `[estimator]`.
    const fn default_ekf() -> Self {
        Self {
            config: EstimatorConfig::new(EstimatorKind::Ekf),
            stated: Vec::new(),
        }
    }

    /// Estimator settings for a `[source] kind = "hardware"` recording, matching [`RecordConfig`].
    ///
    /// # Errors
    ///
    /// Says so if the section asks for several navigators, which need more receivers than a recording has.
    pub(super) fn for_hardware(section: Option<Self>) -> Result<EstimatorConfig, String> {
        if let Some(problem) = section.as_ref().and_then(Self::refuse_scheme) {
            return Err(problem);
        }
        Ok(section.map_or_else(default_hardware_estimator, |section| {
            let says_noise = HARDWARE_NOISE_KEYS.iter().any(|key| section.is_stated(key));
            let mut config = section.for_flight(None);
            if !says_noise {
                config.imu = Some(ImuModel::Icm42688p.into());
            }
            config
        }))
    }

    /// What is wrong with the `scheme` for something that has one GNSS receiver at most. `None` if nothing is.
    pub(super) fn refuse_scheme(&self) -> Option<String> {
        let scheme = self.config.scheme;
        (scheme != Scheme::Single).then(|| {
            format!(
                "scheme in `[estimator]`: `{}` is for a vehicle with several GNSS receivers, and this one can't have them. \
                 Remove it",
                scheme.name()
            )
        })
    }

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
        // A cascade refuses them.
        if !self.is_stated(LATE_MEASUREMENTS) && config.scheme != Scheme::Cascaded {
            config.late_measurements = LATE_BY_DEFAULT;
        }
        if let Some(sensors) = sensors {
            sensors.describe_to(&mut config, |key| self.is_stated(key));
        }
        config
    }

    /// The same for a replay, which has one estimator: that of the first IMU.
    fn for_replay(self, sensors: Option<&SensorsConfig>) -> EstimatorConfig {
        let mut config = self.for_flight(sensors);
        if let Some(sensors) = sensors {
            sensors.tell_of_the_first(&mut config);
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

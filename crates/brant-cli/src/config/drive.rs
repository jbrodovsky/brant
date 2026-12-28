//! What a drive does: the simulated rooms or recorded log, the robot, and the places to go to.

use std::path::{Path, PathBuf};

use serde::de::Error as _;
use serde::{Deserialize, Deserializer};

use super::sections::{numbered_sections, part_section};
use super::sensors::SensorsSection;
use super::{ConfigError, Output, SensorsConfig, read_file};

/// The settings of a drive through simulated rooms, or of a replay of a recorded drive log. The sections have the names
/// of those of a [`FlightConfig`](super::FlightConfig).
///
/// [`DriveConfig`](crate::drive::DriveConfig) is what [`run`](crate::drive::run) takes, and this can be turned into it
/// when `[source]` is simulated. When `[source]` has `kind = "recording"`, simulation-only sections (`[vehicle]`,
/// `[[goal]]`, `[[zone]]`) may be omitted.
///
/// # Examples
///
/// ```
/// use std::path::PathBuf;
///
/// use brant_cli::config::{
///     DriveFile, DriveSource, LidarModel, LidarSensorConfig, OdometryKind, OdometrySensorConfig, PlaceConfig,
///     SensorsConfig,
/// };
///
/// let mut config = DriveFile::new(PathBuf::from("target/drive"));
/// config.source = DriveSource::Simulator { seed: 7, rooms: None };
/// config.sensors = Some(SensorsConfig {
///     odometry: vec![OdometrySensorConfig::new(OdometryKind::Visual)],
///     lidar: Some(LidarSensorConfig { model: LidarModel::Ld19 }),
///     ..SensorsConfig::default()
/// });
/// config.goal = vec![PlaceConfig { north_m: 7.5, east_m: 9.5 }];
/// let file = r#"
///     [source]
///     kind = "simulator"
///     seed = 7
///
///     [vehicle]
///     kind = "differential-drive"
///
///     [[sensors.odometry]]
///     kind = "visual"
///
///     [sensors.lidar]
///     model = "ld19"
///
///     [[goal]]
///     north_m = 7.5
///     east_m = 9.5
///
///     [output]
///     folder = "target/drive"
/// "#;
/// assert_eq!(toml::from_str::<DriveFile>(file)?, config);
/// # Ok::<(), toml::de::Error>(())
/// ```
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(try_from = "DriveSections")]
pub struct DriveFile {
    /// The simulated rooms or a recorded drive log to replay.
    /// Unit: none (dimensionless or a table). Default: required.
    pub source: DriveSource,
    /// The robot. Required when `[source]` is `"simulator"`; omitted when replaying a recording.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub vehicle: RobotConfig,
    /// What the robot carries. `None` is [the standard one](SensorsConfig::standard_robot). A file can name another file
    /// here, which [`read`](Self::read) reads.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub sensors: Option<SensorsConfig>,
    /// Where to go, one after the other.
    /// Unit: none (dimensionless or a table). Default: empty list.
    pub goal: Vec<PlaceConfig>,
    /// Parts of the floor that are closed, or where the robot has to be slow. They hold once it has mapped the rooms.
    /// Unit: none (dimensionless or a table). Default: empty list.
    pub zone: Vec<ZoneConfig>,
    /// Where the results go.
    /// Unit: none (dimensionless or a table). Default: required.
    pub output: Output,
}

impl DriveFile {
    /// A drive through the office with the first seed and the results in `folder`. It has no goal yet.
    pub const fn new(folder: PathBuf) -> Self {
        Self {
            source: DriveSource::Simulator { seed: 1, rooms: None },
            vehicle: RobotConfig {
                kind: RobotKind::DifferentialDrive,
            },
            sensors: None,
            goal: Vec::new(),
            zone: Vec::new(),
            output: Output::new(folder),
        }
    }

    /// A replay of the recorded drive log at `path`, with the results in `folder`.
    pub const fn recording(path: PathBuf, folder: PathBuf) -> Self {
        Self {
            source: DriveSource::Recording { path },
            vehicle: RobotConfig {
                kind: RobotKind::DifferentialDrive,
            },
            sensors: None,
            goal: Vec::new(),
            zone: Vec::new(),
            output: Output::new(folder),
        }
    }

    /// Reads the config file at `path`, and the file of its sensors if it names one.
    ///
    /// # Errors
    ///
    /// Returns a [`ConfigError`] if a file cannot be read, is not TOML, lacks a key, or has a key or a part that is not
    /// known. [`run`](crate::drive::run) checks the values.
    pub fn read(path: &Path) -> Result<Self, ConfigError> {
        let mut file: DriveSections = read_file(path)?;
        let sensors = file.sensors.take().map(SensorsSection::read).transpose()?;
        file.into_config(sensors).map_err(|message| ConfigError::Toml {
            path: path.to_owned(),
            cause: toml::de::Error::custom(message),
        })
    }

    /// The sensors that the robot carries, also if the file doesn't say.
    pub fn sensors_on_board(&self) -> SensorsConfig {
        self.sensors.clone().unwrap_or_else(SensorsConfig::standard_robot)
    }
}

/// A drive as its file has it, before the file of the sensors is read.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct DriveSections {
    /// Unit: none (dimensionless or a table). Default: required.
    source: DriveSource,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    vehicle: Option<RobotConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    sensors: Option<SensorsSection>,
    #[serde(default, deserialize_with = "goal_sections")]
    /// Unit: none (dimensionless or a table). Default: `[]`.
    goal: Vec<PlaceConfig>,
    #[serde(default, deserialize_with = "zone_sections")]
    /// Unit: none (dimensionless or a table). Default: `[]`.
    zone: Vec<ZoneConfig>,
    /// Unit: none (dimensionless or a table). Default: required.
    output: Output,
}

impl DriveSections {
    fn into_config(self, sensors: Option<SensorsConfig>) -> Result<DriveFile, String> {
        let vehicle = match &self.source {
            DriveSource::Simulator { .. } => self.vehicle.ok_or_else(|| "missing field `vehicle`".to_owned())?,
            DriveSource::Recording { .. } => self.vehicle.unwrap_or(RobotConfig {
                kind: RobotKind::DifferentialDrive,
            }),
        };
        Ok(DriveFile {
            source: self.source,
            vehicle,
            sensors,
            goal: self.goal,
            zone: self.zone,
            output: self.output,
        })
    }
}

impl TryFrom<DriveSections> for DriveFile {
    type Error = String;

    fn try_from(mut file: DriveSections) -> Result<Self, String> {
        let sensors = file.sensors.take();
        let sensors = sensors.map(|sensors| sensors.inline("DriveFile::read"));
        file.into_config(sensors.transpose()?)
    }
}

fn goal_sections<'de, D: Deserializer<'de>>(sections: D) -> Result<Vec<PlaceConfig>, D::Error> {
    numbered_sections(sections, "goal")
}

fn zone_sections<'de, D: Deserializer<'de>>(sections: D) -> Result<Vec<ZoneConfig>, D::Error> {
    numbered_sections(sections, "zone")
}

/// Where a drive gets its measurements from: simulated rooms or a recorded log. In a config file, `kind` says which.
#[derive(Clone, Debug, PartialEq, Eq, Deserialize)]
#[serde(remote = "Self", rename_all = "lowercase", deny_unknown_fields)]
pub enum DriveSource {
    /// The simulated rooms, with their random numbers.
    Simulator {
        /// Which random numbers the sensors get. The same config with the same seed gives the same drive, bit for bit.
        /// Unit: none (dimensionless or a table). Default: required.
        seed: u64,
        /// The [floor plan](brant_world::FloorPlan) of the rooms. The path is relative to the folder in which the
        /// program runs. `None` is the [office](brant_world::FloorPlan::office) that comes with it.
        #[serde(default)]
        /// Unit: path. Default: omitted; see the description for its effect.
        rooms: Option<PathBuf>,
    },
    /// A recorded `.mcap` drive log (with odometry and lidar scans) to replay through the planar navigator and mapper.
    Recording {
        /// The recorded log file, relative to the folder in which the program runs.
        /// Unit: path. Default: required.
        path: PathBuf,
    },
}

impl<'de> Deserialize<'de> for DriveSource {
    fn deserialize<D: Deserializer<'de>>(section: D) -> Result<Self, D::Error> {
        part_section(section, Self::deserialize)
    }
}

/// The robot of a drive.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobotConfig {
    /// Which one it is.
    /// Unit: none (dimensionless or a table). Default: required.
    pub kind: RobotKind,
}

/// The robots that can drive.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum RobotKind {
    /// A small round robot with two driven wheels: a [`LidarRobot`](brant_world::LidarRobot).
    DifferentialDrive,
}

/// A place in the rooms.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PlaceConfig {
    /// How far to the north it is on the floor plan, in metres.
    /// Unit: metres. Default: required.
    pub north_m: f64,
    /// How far to the east it is, in metres.
    /// Unit: metres. Default: required.
    pub east_m: f64,
}

/// A part of the floor with a rule of its own: a [`Zone`](brant_route::Zone).
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ZoneConfig {
    /// Its corners in their order around it, each as `[north, east]` on the floor plan, in metres.
    /// Unit: metres. Default: required.
    pub corners_m: Vec<[f64; 2]>,
    /// The fastest that the robot may drive there, in m/s. `None` closes the zone.
    #[serde(default)]
    /// Unit: m/s. Default: omitted; see the description for its effect.
    pub speed_m_s: Option<f64>,
}

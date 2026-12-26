//! What a drive through simulated rooms does: the rooms, the robot, and the places to go to.

use std::path::{Path, PathBuf};

use serde::{Deserialize, Deserializer};

use super::sections::numbered_sections;
use super::{ConfigError, Output, SimulatorKind, read_flight};

/// The settings of a drive through simulated rooms, as a file has them. The sections have the names of those of a
/// [`FlightConfig`](super::FlightConfig).
///
/// [`DriveConfig`](crate::drive::DriveConfig) is what [`run`](crate::drive::run) takes, and this can be turned into it. That
/// reads the floor plan.
///
/// # Examples
///
/// ```
/// use std::path::PathBuf;
///
/// use brant_cli::config::{DriveFile, LidarKind, PlaceConfig};
///
/// let mut config = DriveFile::new(PathBuf::from("target/drive"));
/// config.source.seed = 7;
/// config.source.sensors.lidar = LidarKind::Ld19;
/// config.goal = vec![PlaceConfig { north_m: 7.5, east_m: 9.5 }];
/// let file = r#"
///     [source]
///     kind = "simulator"
///     seed = 7
///
///     [source.sensors]
///     lidar = "ld19"
///
///     [vehicle]
///     kind = "differential-drive"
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
#[serde(deny_unknown_fields)]
pub struct DriveFile {
    /// The simulated rooms.
    pub source: RoomsSource,
    /// The robot.
    pub vehicle: RobotConfig,
    /// Where to go, one after the other.
    #[serde(default, deserialize_with = "goal_sections")]
    pub goal: Vec<PlaceConfig>,
    /// Parts of the floor that are closed, or where the robot has to be slow. They hold once it has mapped the rooms.
    #[serde(default, deserialize_with = "zone_sections")]
    pub zone: Vec<ZoneConfig>,
    /// Where the results go.
    pub output: Output,
}

impl DriveFile {
    /// A drive through the office with the first seed and the results in `folder`. It has no goal yet.
    pub const fn new(folder: PathBuf) -> Self {
        Self {
            source: RoomsSource {
                kind: SimulatorKind::Simulator,
                seed: 1,
                rooms: None,
                sensors: RobotSensorsConfig {
                    lidar: LidarKind::Small,
                },
            },
            vehicle: RobotConfig {
                kind: RobotKind::DifferentialDrive,
            },
            goal: Vec::new(),
            zone: Vec::new(),
            output: Output::new(folder),
        }
    }

    /// Reads the config file at `path`.
    ///
    /// # Errors
    ///
    /// Returns a [`ConfigError`] if the file cannot be read, is not TOML, lacks a key, has a key or a part that is not
    /// known, or is for a replay. [`run`](crate::drive::run) checks the values.
    pub fn read(path: &Path) -> Result<Self, ConfigError> {
        read_flight(path)
    }
}

fn goal_sections<'de, D: Deserializer<'de>>(sections: D) -> Result<Vec<PlaceConfig>, D::Error> {
    numbered_sections(sections, "goal")
}

fn zone_sections<'de, D: Deserializer<'de>>(sections: D) -> Result<Vec<ZoneConfig>, D::Error> {
    numbered_sections(sections, "zone")
}

/// The simulated rooms, with their random numbers and what the robot sees of them.
#[derive(Clone, Debug, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RoomsSource {
    /// What kind of source it is. A drive has only this one.
    pub kind: SimulatorKind,
    /// Which random numbers the sensors get. The same config with the same seed gives the same drive, bit for bit.
    pub seed: u64,
    /// The [floor plan](brant_world::FloorPlan) of the rooms. The path is relative to the folder in which the program runs.
    /// `None` is the [office](brant_world::FloorPlan::office) that comes with it.
    #[serde(default)]
    pub rooms: Option<PathBuf>,
    /// The sensors.
    #[serde(default)]
    pub sensors: RobotSensorsConfig,
}

/// The sensors of a robot in rooms. Its wheels have encoders, too.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobotSensorsConfig {
    /// The lidar.
    #[serde(default)]
    pub lidar: LidarKind,
}

/// Which lidar a robot has.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum LidarKind {
    /// The kind that small robots have: [`LidarConfig::small`](brant_world::LidarConfig::small).
    #[default]
    Small,
    /// About what an LD19 does: [`LidarConfig::ld19`](brant_world::LidarConfig::ld19).
    Ld19,
}

/// The robot of a drive.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobotConfig {
    /// Which one it is.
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
    pub north_m: f64,
    /// How far to the east it is, in metres.
    pub east_m: f64,
}

/// A part of the floor with a rule of its own: a [`Zone`](brant_route::Zone).
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ZoneConfig {
    /// Its corners in their order around it, each as `[north, east]` on the floor plan, in metres.
    pub corners_m: Vec<[f64; 2]>,
    /// The fastest that the robot may drive there, in m/s. `None` closes the zone.
    #[serde(default)]
    pub speed_m_s: Option<f64>,
}

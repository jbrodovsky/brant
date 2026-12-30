//! What a drive through simulated rooms does: the rooms, the robot, and the places to go to.

use std::path::{Path, PathBuf};

use serde::{Deserialize, Deserializer};

use super::navigation::not_on_the_earth;
use super::sections::numbered_sections;
use super::sensors::SensorsSection;
use super::{
    ConfigError, FrameKind, MavlinkConfig, NavigationConfig, Output, Read, SensorsConfig, SimulatorKind, read_flight,
    read_flight_and,
};
use crate::extension::Extended;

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
/// use brant_cli::config::{DriveFile, LidarModel, LidarSensorConfig, OdometryKind, OdometrySensorConfig, PlaceConfig, SensorsConfig};
///
/// let mut config = DriveFile::new(PathBuf::from("target/drive"));
/// config.source.seed = 7;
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
    /// The simulated rooms.
    /// Unit: none (dimensionless or a table). Default: required.
    pub source: RoomsSource,
    /// In which frame the robot navigates. By default, that is the one of its floor plan, which is nowhere on the Earth.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub navigation: NavigationConfig,
    /// The robot.
    /// Unit: none (dimensionless or a table). Default: required.
    pub vehicle: RobotConfig,
    /// What the robot carries. `None` is [the standard one](SensorsConfig::standard_robot). A file can name another file
    /// here, which [`read`](Self::read) reads.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub sensors: Option<SensorsConfig>,
    /// A map of the rooms that the robot has already, and where it stands on it. `None` lets it map them first, from the start of the
    /// floor plan.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub map: Option<MapConfig>,
    /// Where to go, one after the other.
    /// Unit: none (dimensionless or a table). Default: empty list.
    pub goal: Vec<PlaceConfig>,
    /// Parts of the floor that are closed, or where the robot has to be slow. They hold once it drives to its goals.
    /// Unit: none (dimensionless or a table). Default: empty list.
    pub zone: Vec<ZoneConfig>,
    /// The ground station that plans a mission or steers the robot, in place of the goals.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub mavlink: Option<MavlinkConfig>,
    /// Where the results go.
    /// Unit: none (dimensionless or a table). Default: required.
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
                surroundings: None,
            },
            navigation: NavigationConfig {
                frame: None,
                start: None,
                origin: None,
                pose: None,
                pose_outage: None,
                height_outage: None,
            },
            vehicle: RobotConfig {
                kind: RobotKind::DifferentialDrive,
            },
            sensors: None,
            map: None,
            goal: Vec::new(),
            zone: Vec::new(),
            mavlink: None,
            output: Output::new(folder),
        }
    }

    /// Reads the config file at `path`, and the file of its sensors if it names one.
    ///
    /// # Errors
    ///
    /// Returns a [`ConfigError`] if a file cannot be read, is not TOML, lacks a key, has a key or a part that is not
    /// known, or is for a replay. [`run`](crate::drive::run) checks the values.
    pub fn read(path: &Path) -> Result<Self, ConfigError> {
        Self::read_in(path, None).map(|(file, _)| file)
    }

    /// Reads the config file at `path` as [`read`](Self::read) does, for the frame that somebody `asked` for, whatever its `[navigation]`
    /// says. Also returns a warning if the file has settings that mean nothing in that frame.
    ///
    /// # Errors
    ///
    /// As [`read`](Self::read).
    pub fn read_in(path: &Path, asked: Option<FrameKind>) -> Read<Self> {
        read_flight::<DriveSections>(path)?.read_sensors(asked)
    }

    /// Reads the config file at `path` as [`read_in`](Self::read_in) does, for a drive in which the
    /// [extension](crate::extension) of this `name` can take part. Also returns the table of that name, if the file has it.
    ///
    /// # Errors
    ///
    /// As [`read`](Self::read). It is also an error if the name is that of a section of `brant` itself, whether or not the file has it.
    /// What is in the table isn't checked. If the file has it, an error about another table names the key, but not the line.
    pub fn read_extended(path: &Path, asked: Option<FrameKind>, name: &str) -> Result<Extended<Self>, ConfigError> {
        let (file, table) = read_flight_and::<DriveSections>(path, name)?;
        let (config, unused) = file.read_sensors(asked)?;
        Ok(Extended { config, unused, table })
    }

    /// The sensors that the robot carries, also if the file doesn't say.
    pub fn sensors_on_board(&self) -> SensorsConfig {
        self.sensors.clone().unwrap_or_else(SensorsConfig::standard_robot)
    }
}

/// A drive as its file has it, before the file of the sensors is read.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct DriveSections {
    /// Unit: none (dimensionless or a table). Default: required.
    source: RoomsSource,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    navigation: Option<NavigationConfig>,
    /// Unit: none (dimensionless or a table). Default: required.
    vehicle: RobotConfig,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    sensors: Option<SensorsSection>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    map: Option<MapConfig>,
    #[serde(default, deserialize_with = "goal_sections")]
    /// Unit: none (dimensionless or a table). Default: `[]`.
    goal: Vec<PlaceConfig>,
    #[serde(default, deserialize_with = "zone_sections")]
    /// Unit: none (dimensionless or a table). Default: `[]`.
    zone: Vec<ZoneConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    mavlink: Option<MavlinkConfig>,
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    output: Output,
}

impl DriveSections {
    /// The drive, with the file of its sensors if it names one.
    fn read_sensors(mut self, asked: Option<FrameKind>) -> Read<DriveFile> {
        let sensors = self.sensors.take().map(SensorsSection::read).transpose()?;
        let mut file = self.with_sensors(sensors);
        let left_out = file.navigation.ask_for_a_drive(asked);
        let place = [("`[navigation.origin]`", file.navigation.origin.is_some())];
        let is_local = file.navigation.is_local(FrameKind::Local);
        let unused = if is_local { not_on_the_earth(&place) } else { left_out };
        Ok((file, unused))
    }

    fn with_sensors(self, sensors: Option<SensorsConfig>) -> DriveFile {
        DriveFile {
            source: self.source,
            navigation: self.navigation.unwrap_or_default(),
            vehicle: self.vehicle,
            sensors,
            map: self.map,
            goal: self.goal,
            zone: self.zone,
            mavlink: self.mavlink,
            output: self.output,
        }
    }
}

impl TryFrom<DriveSections> for DriveFile {
    type Error = String;

    fn try_from(mut file: DriveSections) -> Result<Self, String> {
        let sensors = file.sensors.take();
        let sensors = sensors.map(|sensors| sensors.inline("DriveFile::read"));
        Ok(file.with_sensors(sensors.transpose()?))
    }
}

fn goal_sections<'de, D: Deserializer<'de>>(sections: D) -> Result<Vec<PlaceConfig>, D::Error> {
    numbered_sections(sections, "goal")
}

fn zone_sections<'de, D: Deserializer<'de>>(sections: D) -> Result<Vec<ZoneConfig>, D::Error> {
    numbered_sections(sections, "zone")
}

/// The simulated rooms, with their random numbers.
#[derive(Clone, Debug, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RoomsSource {
    /// What kind of source it is. A drive has only this one.
    /// Unit: none (dimensionless or a table). Default: required.
    pub kind: SimulatorKind,
    /// Which random numbers the sensors get. The same config with the same seed gives the same drive, bit for bit.
    /// Unit: none (dimensionless or a table). Default: required.
    pub seed: u64,
    /// The [floor plan](brant_world::FloorPlan) of the rooms. The path is relative to the folder in which the program runs.
    /// `None` is the [office](brant_world::FloorPlan::office) that comes with it.
    #[serde(default)]
    /// Unit: path. Default: omitted; see the description for its effect.
    pub rooms: Option<PathBuf>,
    /// A file that says what is around the vehicle: walls, pillars, buildings and hills, and how the water moves. It is a
    /// [`Surroundings`](brant_world::Surroundings). The path is relative to the folder in which the program runs.
    ///
    /// Places are measured from the origin of the floor plan, and heights from the floor. The lidar sees what is at its height, 17 cm, and the
    /// robot touches all that is lower than 19 cm. The hills and the water mean nothing here.
    #[serde(default)]
    /// Unit: path. Default: omitted; see the description for its effect.
    pub surroundings: Option<PathBuf>,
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

/// A map that a robot has before it sets out, and where it stands on it.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MapConfig {
    /// The `map.yaml` of another drive, or of a tool that writes the same format. The path is relative to the folder in which the
    /// program runs.
    /// Unit: path. Default: required.
    pub file: PathBuf,
    /// How far to the north of the origin of the map the robot stands, in metres, as far as you know.
    /// Unit: metres. Default: required.
    pub north_m: f64,
    /// How far to the east of it, in metres.
    /// Unit: metres. Default: required.
    pub east_m: f64,
    /// Where it points, from north towards east. From -360 to 360.
    /// Unit: degrees. Default: required.
    pub heading_deg: f64,
    /// How far the place may be off along each axis, as a standard deviation. At most 0.3.
    /// Unit: metres. Default: `0.1`.
    #[serde(default = "MapConfig::default_position_sigma_m")]
    pub position_sigma_m: f64,
    /// How far the heading may be off, as a standard deviation. At most 10.
    /// Unit: degrees. Default: `5.0`.
    #[serde(default = "MapConfig::default_heading_sigma_deg")]
    pub heading_sigma_deg: f64,
}

impl MapConfig {
    /// The largest [`position_sigma_m`](Self::position_sigma_m), in metres. When the robot trusts its navigation follows from it.
    pub const LARGEST_POSITION_SIGMA_M: f64 = 0.3;
    /// The largest [`heading_sigma_deg`](Self::heading_sigma_deg), in degrees.
    pub const LARGEST_HEADING_SIGMA_DEG: f64 = 10.0;

    /// How far off a place is that somebody has marked on the floor, or read from the map, in metres.
    #[must_use]
    pub const fn default_position_sigma_m() -> f64 {
        0.1
    }

    /// How far off the heading of a robot is that somebody has put down along a wall, in degrees.
    #[must_use]
    pub const fn default_heading_sigma_deg() -> f64 {
        5.0
    }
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

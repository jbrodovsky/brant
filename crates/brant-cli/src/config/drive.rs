//! What a drive does: the simulated rooms, recorded log or hardware source, the robot, and the places to go to.

use std::path::{Path, PathBuf};

use serde::de::Error as _;
use serde::{Deserialize, Deserializer};

use super::navigation::not_on_the_earth;
use super::sections::{numbered_sections, part_section};
use super::sensors::SensorsSection;
use super::{
    ArmingConfig, ConfigError, Date, DriveRouteConfig, EstimatorConfig, EstimatorSection, FailsafeConfig, FrameKind,
    HasEstimator, ImuChipConfig, KnownStartConfig, LocalizationConfig, ManoeuvresConfig, MappingConfig, MavlinkConfig,
    MocapConfig, NavigationConfig, OutageConfig, Output, Read, ReceiverConfig, SensorsConfig, SignalsConfig, parts,
    read_file_and,
};
use crate::extension::{Extended, Extension};

/// The settings of a drive through simulated rooms, a replay of a recorded drive log, or hardware recording on Linux.
/// The sections have the names of those of a [`FlightConfig`](super::FlightConfig).
///
/// [`DriveConfig`](crate::drive::DriveConfig) is what [`run`](crate::drive::run) takes, and this can be turned into it
/// when `[source]` is simulated. When `[source]` has `kind = "recording"` or `kind = "hardware"`, simulation-only
/// sections (`[vehicle]`, `[[goal]]`, `[[zone]]`, `[[lane]]`, `[cover]`, `[dock]`, `[route]`, `[localization]`,
/// `[manoeuvres]`) may be omitted.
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
/// config.source = DriveSource::Simulator { seed: 7, date: None, rooms: None, surroundings: None, gnss_outage: None };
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
    /// The frame of the simulation. By default this is the local frame of the floor plan.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub navigation: NavigationConfig,
    /// A previously saved map, and optionally the robot's start on it.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub map: Option<MapConfig>,
    /// The robot. Required when `[source]` is `"simulator"`; omitted when replaying a recording.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub vehicle: RobotConfig,
    /// What the robot carries. `None` is [the standard one](SensorsConfig::standard_robot). A file can name another file
    /// here, which [`read`](Self::read) reads.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub sensors: Option<SensorsConfig>,
    /// The estimator used when recording real hardware (`[source] kind = "hardware"`). Omitted for simulated drives and
    /// replays; when recording hardware without it, defaults to an EKF with the ICM-42688-P noise model and rollback.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub estimator: Option<EstimatorConfig>,
    /// Where to go, one after the other.
    /// Unit: none (dimensionless or a table). Default: empty list.
    pub goal: Vec<PlaceConfig>,
    /// Parts of the floor that are closed, or where the robot has to be slow. They hold once it has mapped the rooms.
    /// Unit: none (dimensionless or a table). Default: empty list.
    pub zone: Vec<ZoneConfig>,
    /// Lanes to which the robot keeps on its way to a goal, where there are any. They hold once it has mapped the rooms.
    /// Unit: none (dimensionless or a table). Default: empty list.
    pub lane: Vec<LaneConfig>,
    /// A tool that the robot brings over the whole floor once it has been at its goals. With it, no goal is needed.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub cover: Option<CoverConfig>,
    /// Where the robot docks in the end, such as on its charger. With it, no goal is needed.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub dock: Option<DockConfig>,
    /// The ground station that plans a mission or steers the robot, in place of the goals.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub mavlink: Option<MavlinkConfig>,
    /// How the robot plans its way on the map and drives along it.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub route: Option<DriveRouteConfig>,
    /// How it makes its map.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub mapping: Option<MappingConfig>,
    /// How it finds itself on a map that it has.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub localization: Option<LocalizationConfig>,
    /// How its autopilot drives the mission of a ground station, and when the robot counts as still.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub manoeuvres: Option<ManoeuvresConfig>,
    /// How well the robot has to know where it is before it sets out.
    /// Unit: none (dimensionless or a table). Default: `ArmingConfig::default()`.
    pub arming: ArmingConfig,
    /// How uncertain its navigation can get on the way before it stops.
    /// Unit: none (dimensionless or a table). Default: `FailsafeConfig::default()`.
    pub failsafe: FailsafeConfig,
    /// Writes what is on the wires of the control loops into the log, for a program that shows them. Without it, the log
    /// has nothing about them.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub signals: Option<SignalsConfig>,
    /// Where the results go.
    /// Unit: none (dimensionless or a table). Default: required.
    pub output: Output,
}

impl DriveFile {
    /// The other files that it reads: its rooms and its map. No report may overwrite them.
    pub(crate) fn files(&self) -> Vec<&Path> {
        let rooms = match &self.source {
            DriveSource::Simulator { rooms, .. } => rooms.as_deref(),
            DriveSource::Recording { .. } | DriveSource::Hardware { .. } => None,
        };
        let map = self.map.as_ref().map(|map| map.file.as_path());
        rooms.into_iter().chain(map).collect()
    }

    /// A drive through the office with the first seed and the results in `folder`. It has no goal yet.
    pub const fn new(folder: PathBuf) -> Self {
        Self {
            source: DriveSource::Simulator {
                seed: 1,
                date: None,
                rooms: None,
                surroundings: None,
                gnss_outage: None,
            },
            vehicle: RobotConfig {
                kind: RobotKind::DifferentialDrive,
            },
            navigation: NavigationConfig {
                frame: None,
                start: None,
                origin: None,
                pose: None,
                pose_outage: None,
                height_outage: None,
            },
            map: None,
            sensors: None,
            estimator: None,
            goal: Vec::new(),
            zone: Vec::new(),
            lane: Vec::new(),
            cover: None,
            dock: None,
            mavlink: None,
            route: None,
            mapping: None,
            localization: None,
            manoeuvres: None,
            arming: ArmingConfig::USUAL,
            failsafe: FailsafeConfig::USUAL,
            signals: None,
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
            navigation: NavigationConfig {
                frame: None,
                start: None,
                origin: None,
                pose: None,
                pose_outage: None,
                height_outage: None,
            },
            map: None,
            sensors: None,
            estimator: None,
            goal: Vec::new(),
            zone: Vec::new(),
            lane: Vec::new(),
            cover: None,
            dock: None,
            mavlink: None,
            route: None,
            mapping: None,
            localization: None,
            manoeuvres: None,
            arming: ArmingConfig::USUAL,
            failsafe: FailsafeConfig::USUAL,
            signals: None,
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
        Self::read_in(path, None).map(|(config, _)| config)
    }

    /// Reads the config with the optional frame override, and returns a warning about unused settings.
    ///
    /// # Errors
    ///
    /// As [`Self::read`].
    pub fn read_in(path: &Path, asked: Option<FrameKind>) -> Read<Self> {
        parts::read_file::<DriveSections>(path)?.read_sensors(path, asked)
    }

    /// Reads the config file at `path` with `number` in place of what it has under `key`, such as `estimator.imu_noise_scale`. In a list of sections,
    /// such as the IMUs of `[[sensors.imu]]`, each gets the number.
    ///
    /// # Errors
    ///
    /// As [`read`](Self::read), and a [`ConfigError`] if there is no section for the key.
    pub fn read_with(path: &Path, key: &str, number: f64) -> Result<Self, ConfigError> {
        let file = parts::read_file_with::<DriveSections>(path, key, number)?;
        file.read_sensors(path, None).map(|(config, _)| config)
    }

    /// Reads the config file at `path` as [`read_in`](Self::read_in) does, for a drive in which the
    /// `extension` can take part and whose filter can have one of its [blocks](Extension::blocks). Also returns the table of the extension, if the file has it.
    ///
    /// # Errors
    ///
    /// As [`read`](Self::read). It is also an error if the name of the extension is that of a section of `brant` itself, or the key of a block
    /// that of a block of `strapdown`, whether or not the file has it.
    /// What is in the table isn't checked.
    pub fn read_extended(
        path: &Path,
        asked: Option<FrameKind>,
        extension: &dyn Extension,
    ) -> Result<Extended<Self>, ConfigError> {
        let (file, table) = read_file_and::<DriveSections>(path, extension)?;
        let (config, unused) = file.read_sensors(path, asked)?;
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
    source: DriveSource,
    /// A file with sensors of your own, which the config can then name as those that `strapdown parts` lists. Its path is relative
    /// to the folder in which the program runs.
    #[serde(default)]
    /// Unit: path. Default: omitted; see the description for its effect.
    parts: Option<PathBuf>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    navigation: Option<NavigationConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    map: Option<MapConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    vehicle: Option<RobotConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    sensors: Option<SensorsSection>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    estimator: Option<EstimatorSection>,
    #[serde(default, deserialize_with = "goal_sections")]
    /// Unit: none (dimensionless or a table). Default: `[]`.
    goal: Vec<PlaceConfig>,
    #[serde(default, deserialize_with = "zone_sections")]
    /// Unit: none (dimensionless or a table). Default: `[]`.
    zone: Vec<ZoneConfig>,
    #[serde(default, deserialize_with = "lane_sections")]
    /// Unit: none (dimensionless or a table). Default: `[]`.
    lane: Vec<LaneConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    cover: Option<CoverConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    dock: Option<DockConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    mavlink: Option<MavlinkConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    route: Option<DriveRouteConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    mapping: Option<MappingConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    localization: Option<LocalizationConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    manoeuvres: Option<ManoeuvresConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    arming: ArmingConfig,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    failsafe: FailsafeConfig,
    #[serde(default)]
    /// Writes what is on the wires of the control loops into the log, for a program that shows them. Without it, the log
    /// has nothing about them.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    signals: Option<SignalsConfig>,
    /// Unit: none (dimensionless or a table). Default: required.
    output: Output,
}

impl HasEstimator for DriveSections {
    fn estimator(&mut self) -> Option<&mut EstimatorSection> {
        self.estimator.as_mut()
    }
}

impl DriveSections {
    /// The drive in the file at `path`, with the file of its sensors if it names one.
    fn read_sensors(mut self, path: &Path, asked: Option<FrameKind>) -> Read<DriveFile> {
        let sensors = self.sensors.take().map(SensorsSection::read).transpose()?;
        let mut config = self.into_config(sensors).map_err(|message| ConfigError::Toml {
            path: path.to_owned(),
            cause: toml::de::Error::custom(message),
        })?;
        if !matches!(config.source, DriveSource::Simulator { .. }) && asked.is_some() {
            return Err(ConfigError::Navigation {
                path: path.to_owned(),
                problem: "choose a navigation frame only for a simulation".to_owned(),
            });
        }
        let unused = config.navigation.ask_for_a_drive(asked);
        let place = [("`[navigation.origin]`", config.navigation.origin.is_some())];
        let warning = if config.navigation.is_local(FrameKind::Local) {
            not_on_the_earth(&place)
        } else {
            unused
        };
        Ok((config, warning))
    }

    fn into_config(self, sensors: Option<SensorsConfig>) -> Result<DriveFile, String> {
        let mut imus = sensors.iter().flat_map(|sensors| &sensors.imu);
        if imus.any(|imu| imu.estimator.is_some()) {
            return Err("`[sensors.imu.estimator]`: the navigation of a drive knows its IMU as it is".to_owned());
        }
        let refused = self.estimator.as_ref().and_then(EstimatorSection::refuse_scheme);
        if let Some(problem) = refused {
            return Err(problem);
        }
        let (vehicle, estimator) = match &self.source {
            DriveSource::Simulator { .. } => (
                self.vehicle.ok_or_else(|| "missing field `vehicle`".to_owned())?,
                self.estimator.map(|section| section.for_flight(sensors.as_ref())),
            ),
            DriveSource::Recording { .. } => (
                self.vehicle.unwrap_or(RobotConfig {
                    kind: RobotKind::DifferentialDrive,
                }),
                self.estimator.map(|section| section.for_flight(sensors.as_ref())),
            ),
            DriveSource::Hardware { .. } => (
                self.vehicle.unwrap_or(RobotConfig {
                    kind: RobotKind::DifferentialDrive,
                }),
                Some(EstimatorSection::for_hardware(self.estimator)?),
            ),
        };
        Ok(DriveFile {
            source: self.source,
            navigation: self.navigation.unwrap_or_default(),
            map: self.map,
            vehicle,
            sensors,
            estimator,
            goal: self.goal,
            zone: self.zone,
            lane: self.lane,
            cover: self.cover,
            dock: self.dock,
            mavlink: self.mavlink,
            route: self.route,
            mapping: self.mapping,
            localization: self.localization,
            manoeuvres: self.manoeuvres,
            arming: self.arming,
            failsafe: self.failsafe,
            signals: self.signals,
            output: self.output,
        })
    }
}

impl TryFrom<DriveSections> for DriveFile {
    type Error = String;

    fn try_from(mut file: DriveSections) -> Result<Self, String> {
        parts::refuse_unread(file.parts.as_deref(), "DriveFile::read")?;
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

fn lane_sections<'de, D: Deserializer<'de>>(sections: D) -> Result<Vec<LaneConfig>, D::Error> {
    numbered_sections(sections, "lane")
}

/// Where a drive gets its measurements from: simulated rooms, a recorded log or real hardware on Linux. In a config
/// file, `kind` says which.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(remote = "Self", rename_all = "lowercase", deny_unknown_fields)]
pub enum DriveSource {
    /// The simulated rooms, with their random numbers.
    Simulator {
        /// Which random numbers the sensors get. The same config with the same seed gives the same drive, bit for bit.
        /// Unit: none (dimensionless or a table). Default: required.
        seed: u64,
        /// The day of the drive, for the [Earth's magnetic field](strapdown_cli::magnetic_field). Only a robot with a magnetometer
        /// needs it.
        #[serde(default)]
        /// Unit: calendar date. Default: omitted; required with `[sensors.mag]`.
        date: Option<Date>,
        /// The [floor plan](brant_world::FloorPlan) of the rooms. The path is relative to the folder in which the
        /// program runs. `None` is the [office](brant_world::FloorPlan::office) that comes with it.
        #[serde(default)]
        /// Unit: path. Default: omitted; see the description for its effect.
        rooms: Option<PathBuf>,
        /// A file that says what is around the vehicle: walls, pillars, buildings and hills, and how the water moves. It is a
        /// [`Surroundings`](brant_world::Surroundings). The path is relative to the folder in which the program runs.
        ///
        /// Places are measured from the origin of the floor plan, and heights from the floor. The lidar sees what is at its height,
        /// 17 cm, and the robot touches all that is lower than 19 cm. The hills and the water mean nothing here.
        #[serde(default)]
        /// Unit: path. Default: omitted; see the description for its effect.
        surroundings: Option<PathBuf>,
        /// A time without fixes of the GNSS receiver, such as in a building. Without `[sensors.gnss]` there are none at any time.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
        gnss_outage: Option<OutageConfig>,
    },
    /// A recorded `.mcap` drive log (with odometry and lidar scans) to replay through the planar navigator and mapper.
    Recording {
        /// The recorded log file, relative to the folder in which the program runs.
        /// Unit: path. Default: required.
        path: PathBuf,
    },
    /// Real sensors connected to a Linux computer, recorded to a `.mcap` log while navigating live.
    Hardware {
        /// The GNSS receiver, if there is one. Without it, motion capture shows the position, or `start` says where the robot stands.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
        gnss: Option<ReceiverConfig>,
        /// The IMU.
        /// Unit: none (dimensionless or a table). Default: required.
        imu: ImuChipConfig,
        /// Where the robot stands at the start and which way it points, as far as somebody knows. A heading that nobody states is
        /// taken from motion capture without a receiver, or else found once the robot moves.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
        start: Option<KnownStartConfig>,
        /// Optional OptiTrack motion capture in a surveyed hall.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
        mocap: Option<MocapConfig>,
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

/// A line on the floor that the robot follows: a [`Lane`](brant_route::Lane).
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LaneConfig {
    /// The points of the line in its middle, each as `[north, east]` on the floor plan, in metres. Robots drive from the first to the
    /// last if it is one-way. Such a lane must not cross itself.
    /// Unit: metres. Default: required.
    pub points_m: Vec<[f64; 2]>,
    /// How wide it is, in metres.
    /// Unit: metres. Default: required.
    pub width_m: f64,
    /// Whether robots may only drive in the direction of the points. By default they may drive both ways.
    /// Unit: none (dimensionless or a table). Default: `false`.
    #[serde(default)]
    pub one_way: bool,
}

/// What the robot brings over the whole floor, such as a brush or a sensor that looks down: see [`Coverage`](brant_route::Coverage).
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CoverConfig {
    /// How wide the tool is, in metres. It is round and in the middle of the robot. It must not reach farther to the side than the robot
    /// and the clearance that it keeps.
    /// Unit: metres. Default: required.
    pub tool_width_m: f64,
    /// The corners of the part of the floor to cover, in their order around it, each as `[north, east]` on the floor plan, in metres. The
    /// robot has to be in there when it begins, so name a goal there. `None` is the whole floor.
    /// Unit: metres. Default: omitted; see the description for its effect.
    #[serde(default)]
    pub corners_m: Option<Vec<[f64; 2]>>,
}

/// Where the robot docks, and what its lidar sees of the dock: see [`Docking`](brant_route::Docking).
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DockConfig {
    /// How far to the north the docked robot is on the floor plan, in metres.
    /// Unit: metres. Default: required.
    pub north_m: f64,
    /// How far to the east it is, in metres.
    /// Unit: metres. Default: required.
    pub east_m: f64,
    /// Where it points then, from north towards east, in degrees.
    /// Unit: degrees. Default: required.
    pub heading_deg: f64,
    /// The corners of the line that the lidar sees of the dock, one after the other, as `[ahead, right]` of the docked robot, in metres.
    /// The simulated rooms get a dock of this shape. It needs a bend. Without a shape, the robot docks by its map alone, and there is
    /// no dock in the rooms.
    /// Unit: metres. Default: omitted; see the description for its effect.
    #[serde(default)]
    pub shape_m: Option<Vec<[f64; 2]>>,
    /// Whether the robot backs onto it. By default it drives on forwards.
    /// Unit: none (dimensionless or a table). Default: `false`.
    #[serde(default)]
    pub backwards: bool,
}

/// A map that a robot has before it sets out, and where it stands on it.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MapConfig {
    /// The `map.yaml` of another drive, or of a tool that writes the same format. Or the `map.record` of another drive: then the robot
    /// maps on once it knows where it is, and writes a new map. The path is relative to the folder in which the program runs.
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

//! What a trip on simulated water does: the water, the boat, the autopilot's parts, and the mission.

use std::path::{Path, PathBuf};

use serde::Deserialize;

use super::sensors::SensorsSection;
use super::{
    ArmingConfig, ConfigError, Date, EstimatorConfig, EstimatorSection, FrameKind, GuidanceConfig, ImuKey,
    LocalFrameConfig, MavlinkConfig, MissionSource, NavigationConfig, OutageConfig, Output, Read, SensorsConfig,
    SimulatorKind, StartConfig, read_flight, read_flight_and,
};
use crate::extension::Extended;

/// The settings of a trip on simulated water. The sections have the names of those of a [`FlightConfig`](super::FlightConfig), and
/// the mission is in the same kind of file.
///
/// There is no `[controller]`, because a boat has no attitude to choose one for, and no `[source.wind]`: the simulated boat doesn't
/// feel the wind.
///
/// # Examples
///
/// ```
/// use std::path::PathBuf;
///
/// use brant_cli::config::{CurrentConfig, SailConfig, StartConfig, WavesConfig};
///
/// let mut config = SailConfig::new(PathBuf::from("mission.toml"), PathBuf::from("target/sail"));
/// config.source.seed = 7;
/// config.source.start = Some(StartConfig {
///     latitude_deg: 45.6,
///     longitude_deg: 10.6,
///     height_m: 113.0,
///     course_deg: 0.0,
///     speed_m_s: None,
/// });
/// config.source.current = CurrentConfig { to_north_m_s: 0.0, to_east_m_s: 0.5 };
/// config.source.waves = Some(WavesConfig { height_m: 0.2, period_s: 2.5, towards_deg: 90.0 });
/// let file = r#"
///     [source]
///     kind = "simulator"
///     seed = 7
///     date = 2026-06-21
///
///     [source.start]
///     latitude_deg = 45.6
///     longitude_deg = 10.6
///     height_m = 113.0
///     course_deg = 0.0
///
///     [source.current]
///     to_north_m_s = 0.0
///     to_east_m_s = 0.5
///
///     [source.waves]
///     height_m = 0.2
///     period_s = 2.5
///     towards_deg = 90.0
///
///     [vehicle]
///     kind = "two-propellers"
///
///     [estimator]
///     kind = "ekf"
///
///     [guidance]
///     kind = "integral-line-of-sight"
///
///     [mission]
///     file = "mission.toml"
///
///     [output]
///     folder = "target/sail"
/// "#;
/// assert_eq!(toml::from_str::<SailConfig>(file)?, config);
/// # Ok::<(), toml::de::Error>(())
/// ```
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(try_from = "SailFile")]
pub struct SailConfig {
    /// The simulated water.
    /// Unit: none (dimensionless or a table). Default: required.
    pub source: WaterSource,
    /// The boat.
    /// Unit: none (dimensionless or a table). Default: required.
    pub vehicle: BoatConfig,
    /// The sensors on board. `None` is [the usual ones](SensorsConfig::afloat). In a file, `[sensors]` is as in that of a flight.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub sensors: Option<SensorsConfig>,
    /// The estimator with which the autopilot sails. Its defaults are those of a flight.
    /// Unit: none (dimensionless or a table). Default: required.
    pub estimator: EstimatorConfig,
    /// What of [`estimator`](Self::estimator) holds for the estimator of every IMU, if there are several. Those of the others are
    /// told of their own IMU for the rest. In a file, that is what `[estimator]` says of the IMU.
    /// Unit: none (dimensionless or a table). Default: required.
    pub for_every_imu: Vec<ImuKey>,
    /// How well the boat has to know where it is before it is let go.
    /// Unit: none (dimensionless or a table). Default: `ArmingConfig::default()`.
    pub arming: ArmingConfig,
    /// The law that steers along a line.
    /// Unit: none (dimensionless or a table). Default: required.
    pub guidance: GuidanceConfig,
    /// Where to go. A trip has this or [`mavlink`](Self::mavlink).
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub mission: Option<MissionSource>,
    /// The ground station that plans the mission instead, and commands the boat.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub mavlink: Option<MavlinkConfig>,
    /// A harbour in place of the Earth, for a trip without GNSS. In a file, that is [`[navigation]`](NavigationConfig) with
    /// `frame = "local"`.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub local_frame: Option<LocalFrameConfig>,
    /// Where the results go.
    /// Unit: none (dimensionless or a table). Default: required.
    pub output: Output,
}

impl SailConfig {
    /// Sails the `mission` in this file in still water, with the results in `folder`.
    pub fn new(mission: PathBuf, folder: PathBuf) -> Self {
        Self {
            source: WaterSource {
                kind: SimulatorKind::Simulator,
                seed: 1,
                date: Some(Date {
                    year: 2026,
                    month: 6,
                    day: 21,
                }),
                start: Some(StartConfig {
                    latitude_deg: 45.0,
                    longitude_deg: 10.0,
                    height_m: 0.0,
                    course_deg: 0.0,
                    speed_m_s: None,
                }),
                surroundings: None,
                current: CurrentConfig {
                    to_north_m_s: 0.0,
                    to_east_m_s: 0.0,
                },
                waves: None,
                gnss_outage: None,
            },
            vehicle: BoatConfig {
                kind: BoatKind::TwoPropellers,
            },
            sensors: None,
            estimator: EstimatorConfig {
                late_measurements: super::LATE_BY_DEFAULT,
                ..EstimatorConfig::new(super::EstimatorKind::Ekf)
            },
            for_every_imu: Vec::new(),
            arming: ArmingConfig::default(),
            guidance: GuidanceConfig::IntegralLineOfSight {
                lookahead_m: None,
                integral_gain_m_s: None,
            },
            mission: Some(MissionSource { file: mission }),
            mavlink: None,
            local_frame: None,
            output: Output::new(folder),
        }
    }

    /// Reads the config file at `path`, and the file of its sensors if it names one.
    ///
    /// # Errors
    ///
    /// Returns a [`ConfigError`] if a file cannot be read, is not TOML, lacks a key, has a key or a part that is not
    /// known, is for a replay, or has settings in `[navigation]` that its frame doesn't have. [`run`](crate::sail::run) checks the
    /// values.
    pub fn read(path: &Path) -> Result<Self, ConfigError> {
        Self::read_in(path, None).map(|(config, _)| config)
    }

    /// Reads the config file at `path` as [`read`](Self::read) does, for the frame that somebody `asked` for, whatever its `[navigation]`
    /// says. Also returns a warning if the file has settings that mean nothing in that frame.
    ///
    /// # Errors
    ///
    /// As [`read`](Self::read).
    pub fn read_in(path: &Path, asked: Option<FrameKind>) -> Read<Self> {
        read_flight::<SailFile>(path)?.read_sensors(path, asked)
    }

    /// Reads the config file at `path` as [`read_in`](Self::read_in) does, for a trip in which the
    /// [extension](crate::extension) of this `name` can take part. Also returns the table of that name, if the file has it.
    ///
    /// # Errors
    ///
    /// As [`read`](Self::read). It is also an error if the name is that of a section of `brant` itself, whether or not the file has it.
    /// What is in the table isn't checked. If the file has it, an error about another table names the key, but not the line.
    pub fn read_extended(path: &Path, asked: Option<FrameKind>, name: &str) -> Result<Extended<Self>, ConfigError> {
        let (file, table) = read_flight_and::<SailFile>(path, name)?;
        let (config, unused) = file.read_sensors(path, asked)?;
        Ok(Extended { config, unused, table })
    }

    /// The sensors on board, also if the config doesn't say.
    pub fn sensors_on_board(&self) -> SensorsConfig {
        let usual = || match self.local_frame {
            Some(_) => SensorsConfig::only_imu(),
            None => SensorsConfig::afloat(),
        };
        self.sensors.clone().unwrap_or_else(usual)
    }
}

/// A trip as its file has it, before the estimator is told of the sensors.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct SailFile {
    /// Unit: none (dimensionless or a table). Default: required.
    source: WaterSource,
    /// In which frame the boat navigates.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    navigation: Option<NavigationConfig>,
    /// Unit: none (dimensionless or a table). Default: required.
    vehicle: BoatConfig,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    sensors: Option<SensorsSection>,
    /// Unit: none (dimensionless or a table). Default: required.
    estimator: EstimatorSection,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: `{"height_m":1.5,"most_imu_noise":null,"position_m":1.5}`.
    arming: ArmingConfig,
    /// Unit: none (dimensionless or a table). Default: required.
    guidance: GuidanceConfig,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    mission: Option<MissionSource>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    mavlink: Option<MavlinkConfig>,
    /// Unit: none (dimensionless or a table). Default: required.
    output: Output,
}

impl SailFile {
    /// The trip in the file at `path`, with the file of its sensors if it names one.
    fn read_sensors(mut self, path: &Path, asked: Option<FrameKind>) -> Read<SailConfig> {
        let sensors = self.sensors.take().map(SensorsSection::read).transpose()?;
        self.with_sensors(sensors, asked)
            .map_err(|problem| ConfigError::Navigation {
                path: path.to_owned(),
                problem,
            })
    }

    /// Also returns what to say about settings that aren't used.
    fn with_sensors(
        self,
        sensors: Option<SensorsConfig>,
        asked: Option<FrameKind>,
    ) -> Result<(SailConfig, Option<String>), String> {
        let (local_frame, unused) = self.navigation.unwrap_or_default().frame_of_a_mission(
            asked,
            &[
                ("`[source.start]`", self.source.start.is_some()),
                ("`date` in `[source]`", self.source.date.is_some()),
            ],
        )?;
        let config = SailConfig {
            source: self.source,
            vehicle: self.vehicle,
            for_every_imu: self.estimator.about_every_imu(),
            estimator: self.estimator.for_flight(sensors.as_ref()),
            sensors,
            arming: self.arming,
            guidance: self.guidance,
            mission: self.mission,
            mavlink: self.mavlink,
            local_frame,
            output: self.output,
        };
        Ok((config, unused))
    }
}

impl TryFrom<SailFile> for SailConfig {
    type Error = String;

    fn try_from(mut file: SailFile) -> Result<Self, String> {
        let sensors = file.sensors.take();
        let sensors = sensors.map(|sensors| sensors.inline("SailConfig::read"));
        file.with_sensors(sensors.transpose()?, None).map(|(config, _)| config)
    }
}

/// The simulated water: its random numbers, its date, the start, how it moves and what goes wrong.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WaterSource {
    /// What kind of source it is. A trip has only this one.
    /// Unit: none (dimensionless or a table). Default: required.
    pub kind: SimulatorKind,
    /// Which random numbers the sensors and the waves get. The same config with the same seed gives the same trip, bit for bit.
    /// Unit: none (dimensionless or a table). Default: required.
    pub seed: u64,
    /// The day of the trip, for the [Earth's magnetic field](strapdown_cli::magnetic_field). A trip on the Earth needs it, and one in a
    /// local frame doesn't use it.
    #[serde(default)]
    /// Unit: calendar date. Default: omitted; see the description for its effect.
    pub date: Option<Date>,
    /// Where the boat is moored. Its height is that of the water, its course is where the nose points, and it has no speed. A trip on
    /// the Earth needs it, and one in a local frame doesn't use it.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub start: Option<StartConfig>,
    /// A file that says what is around the vehicle: walls, pillars, buildings and hills, and how the water moves. It is a
    /// [`Surroundings`](brant_world::Surroundings). The path is relative to the folder in which the program runs.
    ///
    /// The trip ends badly if the boat touches something of that. It doesn't see any of it: the fences of its mission are what it knows.
    /// Places and heights are measured from where the boat is moored, or in a local frame from its origin. If the file has a `[water]`,
    /// leave out `current` and `waves` here.
    #[serde(default)]
    /// Unit: path. Default: omitted; see the description for its effect.
    pub surroundings: Option<PathBuf>,
    /// How the water flows. By default, it stands still.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: `{"to_east_m_s":0.0,"to_north_m_s":0.0}`.
    pub current: CurrentConfig,
    /// The waves. By default, there are none.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub waves: Option<WavesConfig>,
    /// A time in which the GNSS receiver gives nothing.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub gnss_outage: Option<OutageConfig>,
}

/// How the water flows, the same everywhere. It is given by where it flows to.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CurrentConfig {
    /// How fast it flows to the north, in m/s.
    /// Unit: m/s. Default: required.
    pub to_north_m_s: f64,
    /// How fast it flows to the east, in m/s.
    /// Unit: m/s. Default: required.
    pub to_east_m_s: f64,
}

/// [Waves](strapdown_physics::Waves) that all go the same way.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WavesConfig {
    /// The mean height of the highest third of them, from trough to crest, in metres.
    /// Unit: metres. Default: required.
    pub height_m: f64,
    /// The time from one crest to the next of the strongest ones, in seconds.
    /// Unit: seconds. Default: required.
    pub period_s: f64,
    /// Where they go, in degrees clockwise from north.
    /// Unit: degrees. Default: required.
    pub towards_deg: f64,
}

/// The boat that sails.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BoatConfig {
    /// Which one.
    /// Unit: none (dimensionless or a table). Default: required.
    pub kind: BoatKind,
}

/// The boats to choose from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum BoatKind {
    /// The Otter, a boat of 2 m with two hulls, which steers with its two propellers.
    TwoPropellers,
}

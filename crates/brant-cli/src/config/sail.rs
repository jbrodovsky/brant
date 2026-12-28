//! What a trip on water does: the water or recording that feeds it, the boat, the autopilot's parts, and the mission.

use std::path::{Path, PathBuf};

use serde::de::Error as _;
use serde::{Deserialize, Deserializer};

use super::sections::part_section;
use super::sensors::SensorsSection;
use super::{
    ArmingConfig, ConfigError, Date, EstimatorConfig, EstimatorKind, EstimatorSection, GuidanceConfig, ImuKey,
    LATE_BY_DEFAULT, MissionSource, OutageConfig, Output, SensorsConfig, StartConfig, read_file,
};

/// The settings of a trip on simulated water, or of a single-estimator replay of a recorded log. The sections have the
/// names of those of a [`FlightConfig`](super::FlightConfig), and the mission is in the same kind of file.
///
/// There is no `[controller]`, because a boat has no attitude to choose one for, and no `[source.wind]`: the simulated boat doesn't
/// feel the wind. When `[source]` has `kind = "recording"`, simulation-only sections (`[vehicle]`, `[guidance]`,
/// `[mission]`) and `[estimator]` may be omitted; `[estimator]` then defaults to an EKF with rollback for late
/// measurements.
///
/// # Examples
///
/// ```
/// use std::path::PathBuf;
///
/// use brant_cli::config::{CurrentConfig, SailConfig, SailSource, WavesConfig};
///
/// let mut config = SailConfig::new(PathBuf::from("mission.toml"), PathBuf::from("target/sail"));
/// if let SailSource::Simulator {
///     seed,
///     start,
///     current,
///     waves,
///     ..
/// } = &mut config.source
/// {
///     *seed = 7;
///     start.latitude_deg = 45.6;
///     start.longitude_deg = 10.6;
///     start.height_m = 113.0;
///     *current = CurrentConfig { to_north_m_s: 0.0, to_east_m_s: 0.5 };
///     *waves = Some(WavesConfig { height_m: 0.2, period_s: 2.5, towards_deg: 90.0 });
/// }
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
    /// The simulated water or a recorded log to replay.
    /// Unit: none (dimensionless or a table). Default: required.
    pub source: SailSource,
    /// The boat. Required when `[source]` is `"simulator"`; omitted when replaying a recording.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub vehicle: BoatConfig,
    /// The sensors on board. `None` is [the usual ones](SensorsConfig::afloat). In a file, `[sensors]` is as in that of a flight.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub sensors: Option<SensorsConfig>,
    /// The estimator with which the autopilot sails, or that replays a recording. Its defaults are those of a flight.
    /// Required when `[source]` is `"simulator"`; when replaying a recording, omitting it selects an EKF with rollback.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub estimator: EstimatorConfig,
    /// What of [`estimator`](Self::estimator) holds for the estimator of every IMU, if there are several. Those of the others are
    /// told of their own IMU for the rest. In a file, that is what `[estimator]` says of the IMU.
    /// Unit: none (dimensionless or a table). Default: empty list.
    pub for_every_imu: Vec<ImuKey>,
    /// How well the boat has to know where it is before it is let go.
    /// Unit: none (dimensionless or a table). Default: `ArmingConfig::default()`.
    pub arming: ArmingConfig,
    /// The law that steers along a line. Required when `[source]` is `"simulator"`; omitted when replaying a recording.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub guidance: GuidanceConfig,
    /// Where to go. Required when `[source]` is `"simulator"`; omitted when replaying a recording.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub mission: MissionSource,
    /// Where the results go.
    /// Unit: none (dimensionless or a table). Default: required.
    pub output: Output,
}

impl SailConfig {
    /// Sails the `mission` in this file in still water, with the results in `folder`.
    pub fn new(mission: PathBuf, folder: PathBuf) -> Self {
        Self {
            source: SailSource::Simulator {
                seed: 1,
                date: Date {
                    year: 2026,
                    month: 6,
                    day: 21,
                },
                start: StartConfig {
                    latitude_deg: 45.0,
                    longitude_deg: 10.0,
                    height_m: 0.0,
                    course_deg: 0.0,
                    speed_m_s: None,
                },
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
                late_measurements: LATE_BY_DEFAULT,
                ..EstimatorConfig::new(EstimatorKind::Ekf)
            },
            for_every_imu: Vec::new(),
            arming: ArmingConfig::default(),
            guidance: GuidanceConfig::IntegralLineOfSight {
                lookahead_m: None,
                integral_gain_m_s: None,
            },
            mission: MissionSource { file: mission },
            output: Output::new(folder),
        }
    }

    /// A recording replay of `path` with the default EKF estimator and the results in `folder`.
    pub fn recording(path: PathBuf, folder: PathBuf) -> Self {
        Self {
            source: SailSource::Recording {
                path,
                date: None,
                align: false,
            },
            ..Self::new(PathBuf::new(), folder)
        }
    }

    /// Reads the config file at `path`, and the file of its sensors if it names one.
    ///
    /// # Errors
    ///
    /// Returns a [`ConfigError`] if a file cannot be read, is not TOML, lacks a key, or has a key or a part that is not
    /// known. [`run`](crate::sail::run) checks the values.
    pub fn read(path: &Path) -> Result<Self, ConfigError> {
        let mut file: SailFile = read_file(path)?;
        let sensors = file.sensors.take().map(SensorsSection::read).transpose()?;
        file.into_config(sensors).map_err(|message| ConfigError::Toml {
            path: path.to_owned(),
            cause: toml::de::Error::custom(message),
        })
    }

    /// The sensors on board, also if the config doesn't say.
    pub fn sensors_on_board(&self) -> SensorsConfig {
        self.sensors.clone().unwrap_or_else(SensorsConfig::afloat)
    }
}

/// A trip as its file has it, before the estimator is told of the sensors.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SailFile {
    /// Unit: none (dimensionless or a table). Default: required.
    source: SailSource,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    vehicle: Option<BoatConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    sensors: Option<SensorsSection>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    estimator: Option<EstimatorSection>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: `{"height_m":1.5,"most_imu_noise":5.0,"position_m":1.5}`.
    arming: ArmingConfig,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    guidance: Option<GuidanceConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    mission: Option<MissionSource>,
    /// Unit: none (dimensionless or a table). Default: required.
    output: Output,
}

impl SailFile {
    fn into_config(self, sensors: Option<SensorsConfig>) -> Result<SailConfig, String> {
        let (vehicle, estimator, guidance, mission) = match &self.source {
            SailSource::Simulator { .. } => (
                self.vehicle.ok_or_else(|| "missing field `vehicle`".to_owned())?,
                self.estimator.ok_or_else(|| "missing field `estimator`".to_owned())?,
                self.guidance.ok_or_else(|| "missing field `guidance`".to_owned())?,
                self.mission.ok_or_else(|| "missing field `mission`".to_owned())?,
            ),
            SailSource::Recording { .. } => (
                self.vehicle.unwrap_or(BoatConfig {
                    kind: BoatKind::TwoPropellers,
                }),
                self.estimator.unwrap_or_else(EstimatorSection::default_ekf),
                self.guidance.unwrap_or(GuidanceConfig::IntegralLineOfSight {
                    lookahead_m: None,
                    integral_gain_m_s: None,
                }),
                self.mission.unwrap_or(MissionSource { file: PathBuf::new() }),
            ),
        };
        Ok(SailConfig {
            source: self.source,
            vehicle,
            for_every_imu: estimator.about_every_imu(),
            estimator: estimator.for_flight(sensors.as_ref()),
            sensors,
            arming: self.arming,
            guidance,
            mission,
            output: self.output,
        })
    }
}

impl TryFrom<SailFile> for SailConfig {
    type Error = String;

    fn try_from(mut file: SailFile) -> Result<Self, String> {
        let sensors = file.sensors.take();
        let sensors = sensors.map(|sensors| sensors.inline("SailConfig::read"));
        file.into_config(sensors.transpose()?)
    }
}

/// Where a trip gets its measurements from: simulated water or a recorded log. In a config file, `kind` says which.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(remote = "Self", rename_all = "lowercase", deny_unknown_fields)]
pub enum SailSource {
    /// The simulated water: its random numbers, its date, the start, how it moves and what goes wrong.
    Simulator {
        /// Which random numbers the sensors and the waves get. The same config with the same seed gives the same trip,
        /// bit for bit.
        /// Unit: none (dimensionless or a table). Default: required.
        seed: u64,
        /// The day of the trip, for the [Earth's magnetic field](strapdown_cli::magnetic_field).
        /// Unit: calendar date. Default: required.
        date: Date,
        /// Where the boat is moored. Its height is that of the water, its course is where the nose points, and it has
        /// no speed.
        /// Unit: none (dimensionless or a table). Default: required.
        start: StartConfig,
        /// How the water flows. By default, it stands still.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: `{"to_east_m_s":0.0,"to_north_m_s":0.0}`.
        current: CurrentConfig,
        /// The waves. By default, there are none.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
        waves: Option<WavesConfig>,
        /// A time in which the GNSS receiver gives nothing.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
        gnss_outage: Option<OutageConfig>,
    },
    /// A recorded `.mcap` log to replay through the estimator.
    Recording {
        /// The recorded log file, relative to the folder in which the program runs.
        /// Unit: path. Default: required.
        path: PathBuf,
        /// The day of the trip, for the [Earth's magnetic field](strapdown_cli::magnetic_field), when the estimator uses
        /// a magnetometer.
        #[serde(default)]
        /// Unit: calendar date. Default: omitted; see the description for its effect.
        date: Option<Date>,
        /// Whether to align the estimator from stationary samples at the start of the recording instead of using its
        /// recorded start state.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: `false`.
        align: bool,
    },
}

impl<'de> Deserialize<'de> for SailSource {
    fn deserialize<D: Deserializer<'de>>(section: D) -> Result<Self, D::Error> {
        part_section(section, Self::deserialize)
    }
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

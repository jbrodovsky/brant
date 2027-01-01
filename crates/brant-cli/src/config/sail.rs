//! What a trip on water does: the water, recording or hardware source, the boat, the autopilot's parts, and the
//! mission or route.

use std::path::{Path, PathBuf};

use serde::{Deserialize, Deserializer};

use super::mission::fence_sections;
use super::sections::part_section;
use super::sensors::SensorsSection;
use super::{
    ArmingConfig, ConfigError, Date, EstimatorConfig, EstimatorKind, EstimatorSection, FailsafeConfig, FenceConfig,
    FrameKind, GuidanceConfig, HasEstimator, ImuChipConfig, ImuKey, KnownStartConfig, LATE_BY_DEFAULT,
    LocalFrameConfig, MavlinkConfig, MissionSource, MocapConfig, NavigationConfig, OutageConfig, Output, Read,
    ReceiverConfig, SensorsConfig, SignalsConfig, StartConfig, StartUncertaintyConfig, parts, read_file_and,
};
use crate::extension::{Extended, Extension};

/// The settings of a simulated trip, a replay, or a hardware recording on Linux.
///
/// The sections match those of a [`FlightConfig`](super::FlightConfig) and use the same mission file format.
///
/// There is no `[controller]`, because a boat has no attitude to choose one for, and no `[source.wind]`: the simulated boat doesn't
/// feel the wind. When `[source]` has `kind = "recording"` or `kind = "hardware"`, simulation-only sections
/// (`[vehicle]`, `[guidance]`, `[mission]`, `[route]`) and `[estimator]` may be omitted; `[estimator]` then defaults to
/// an EKF with rollback for late measurements (and the ICM-42688-P noise model for hardware).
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
///     let start = start.as_mut().unwrap();
///     start.latitude_deg = 45.6;
///     start.longitude_deg = 10.6;
///     start.height_m = 113.0;
///     *current = Some(CurrentConfig { to_north_m_s: 0.0, to_east_m_s: 0.5 });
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
    /// How uncertain its navigation can get on the way before it stops.
    /// Unit: none (dimensionless or a table). Default: `FailsafeConfig::default()`.
    pub failsafe: FailsafeConfig,
    /// How far the estimator's start may be from the truth, as it is told.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub start_uncertainty: StartUncertaintyConfig,
    /// The law that steers along a line. Required when `[source]` is `"simulator"`; omitted when replaying a recording.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub guidance: GuidanceConfig,
    /// Where to go, as a mission file. A simulated trip has one of `[mission]`, `[route]` and `[mavlink]`.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub mission: Option<MissionSource>,
    /// A route to plan automatically around fences on the water, in place of `[mission]`.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub route: Option<SailRouteConfig>,
    /// The ground station that plans the mission instead, and commands the boat.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub mavlink: Option<MavlinkConfig>,
    /// Configuration for a simulation in a local frame, if selected.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub local_frame: Option<LocalFrameConfig>,
    /// Writes what is on the wires of the control loops into the log, for a program that shows them. Without it, the log
    /// has nothing about them.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub signals: Option<SignalsConfig>,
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
                current: None,
                waves: None,
                gnss_outage: None,
            },
            vehicle: BoatConfig::from(BoatKind::TwoPropellers),
            sensors: None,
            estimator: EstimatorConfig {
                late_measurements: LATE_BY_DEFAULT,
                ..EstimatorConfig::new(EstimatorKind::Ekf)
            },
            for_every_imu: Vec::new(),
            arming: ArmingConfig::default(),
            failsafe: FailsafeConfig::default(),
            start_uncertainty: StartUncertaintyConfig::default(),
            guidance: GuidanceConfig::IntegralLineOfSight {
                lookahead_m: None,
                integral_gain_m_s: None,
            },
            mission: Some(MissionSource { file: mission }),
            route: None,
            mavlink: None,
            local_frame: None,
            signals: None,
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
            mission: None,
            route: None,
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
        Self::read_in(path, None).map(|(config, _)| config)
    }

    /// Reads the config with the optional frame override, and returns any warning about unused settings.
    ///
    /// # Errors
    ///
    /// As [`Self::read`].
    pub fn read_in(path: &Path, asked: Option<FrameKind>) -> Read<Self> {
        parts::read_file::<SailFile>(path)?.read_sensors(path, asked)
    }

    /// Reads the config file at `path` with `number` in place of what it has under `key`, such as `estimator.imu_noise_scale`. In a list of sections,
    /// such as the IMUs of `[[sensors.imu]]`, each gets the number.
    ///
    /// # Errors
    ///
    /// As [`read`](Self::read), and a [`ConfigError`] if there is no section for the key.
    pub fn read_with(path: &Path, key: &str, number: f64) -> Result<Self, ConfigError> {
        let file = parts::read_file_with::<SailFile>(path, key, number)?;
        file.read_sensors(path, None).map(|(config, _)| config)
    }

    /// Reads the config file at `path` as [`read_in`](Self::read_in) does, for a trip in which the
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
        let (file, table) = read_file_and::<SailFile>(path, extension)?;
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
    source: SailSource,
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
    failsafe: FailsafeConfig,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    start_uncertainty: StartUncertaintyConfig,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    guidance: Option<GuidanceConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    mission: Option<MissionSource>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    route: Option<SailRouteConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    mavlink: Option<MavlinkConfig>,
    #[serde(default)]
    /// Writes what is on the wires of the control loops into the log, for a program that shows them. Without it, the log
    /// has nothing about them.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    signals: Option<SignalsConfig>,
    /// Unit: none (dimensionless or a table). Default: required.
    output: Output,
}

impl HasEstimator for SailFile {
    fn estimator(&mut self) -> Option<&mut EstimatorSection> {
        self.estimator.as_mut()
    }
}

impl SailFile {
    /// The trip in the file at `path`, with the file of its sensors if it names one.
    fn read_sensors(mut self, path: &Path, asked: Option<FrameKind>) -> Read<SailConfig> {
        let sensors = self.sensors.take().map(SensorsSection::read).transpose()?;
        self.into_config(sensors, asked)
            .map_err(|problem| ConfigError::Navigation {
                path: path.to_owned(),
                problem,
            })
    }

    /// Also returns what to say about settings that aren't used.
    fn into_config(
        self,
        sensors: Option<SensorsConfig>,
        asked: Option<FrameKind>,
    ) -> Result<(SailConfig, Option<String>), String> {
        let (local_frame, warning) = match &self.source {
            SailSource::Simulator { start, date, .. } => self.navigation.unwrap_or_default().frame_of_a_mission(
                asked,
                &[
                    ("`[source.start]`", start.is_some()),
                    ("`date` in `[source]`", date.is_some()),
                ],
            )?,
            _ if self.navigation.is_some() || asked.is_some() => {
                return Err("choose a navigation frame only for a simulation".to_owned());
            }
            _ => (None, None),
        };
        let (vehicle, for_every_imu, estimator, guidance) = match &self.source {
            SailSource::Simulator { .. } => {
                if self.mission.is_none() && self.route.is_none() && self.mavlink.is_none() {
                    return Err("missing field `mission` (or `[route]`, or `[mavlink]`)".to_owned());
                }
                let estimator = self.estimator.ok_or_else(|| "missing field `estimator`".to_owned())?;
                (
                    self.vehicle.ok_or_else(|| "missing field `vehicle`".to_owned())?,
                    estimator.about_every_imu(),
                    estimator.for_flight(sensors.as_ref()),
                    self.guidance.ok_or_else(|| "missing field `guidance`".to_owned())?,
                )
            }
            SailSource::Recording { .. } => {
                let estimator = self.estimator.unwrap_or_else(EstimatorSection::default_ekf);
                (
                    self.vehicle
                        .unwrap_or_else(|| BoatConfig::from(BoatKind::TwoPropellers)),
                    estimator.about_every_imu(),
                    estimator.for_replay(sensors.as_ref()),
                    self.guidance.unwrap_or(GuidanceConfig::IntegralLineOfSight {
                        lookahead_m: None,
                        integral_gain_m_s: None,
                    }),
                )
            }
            SailSource::Hardware { .. } => {
                let for_every_imu = self
                    .estimator
                    .as_ref()
                    .map_or_else(Vec::new, EstimatorSection::about_every_imu);
                (
                    self.vehicle
                        .unwrap_or_else(|| BoatConfig::from(BoatKind::TwoPropellers)),
                    for_every_imu,
                    EstimatorSection::for_hardware(self.estimator)?,
                    self.guidance.unwrap_or(GuidanceConfig::IntegralLineOfSight {
                        lookahead_m: None,
                        integral_gain_m_s: None,
                    }),
                )
            }
        };
        Ok((
            SailConfig {
                source: self.source,
                vehicle,
                for_every_imu,
                estimator,
                sensors,
                arming: self.arming,
                failsafe: self.failsafe,
                start_uncertainty: self.start_uncertainty,
                guidance,
                mission: self.mission,
                route: self.route,
                mavlink: self.mavlink,
                local_frame,
                signals: self.signals,
                output: self.output,
            },
            warning,
        ))
    }
}

impl TryFrom<SailFile> for SailConfig {
    type Error = String;

    fn try_from(mut file: SailFile) -> Result<Self, String> {
        parts::refuse_unread(file.parts.as_deref(), "SailConfig::read")?;
        let sensors = file.sensors.take();
        let sensors = sensors.map(|sensors| sensors.inline("SailConfig::read"));
        file.into_config(sensors.transpose()?, None).map(|(config, _)| config)
    }
}

/// Where a trip gets its measurements from: simulated water, a recorded log or real hardware on Linux. In a config
/// file, `kind` says which.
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
        #[serde(default)]
        /// Unit: calendar date. Default: omitted; required for a geodetic simulation.
        date: Option<Date>,
        /// Where the boat is moored. Its height is that of the water, its course is where the nose points, and it has
        /// no speed.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: omitted; required for a geodetic simulation.
        start: Option<StartConfig>,
        /// A file that says what is around the vehicle: walls, pillars, buildings and hills, and how the water moves. It is a
        /// [`Surroundings`](brant::world::Surroundings). The path is relative to the folder in which the program runs.
        ///
        /// The trip ends badly if the boat touches something of that. It doesn't see any of it: the fences of its mission are
        /// what it knows. Places and heights are measured from where the boat is moored, or in a local frame from its origin. If
        /// the file has a `[water]`, leave out `current` and `waves` here.
        #[serde(default)]
        /// Unit: path. Default: omitted; see the description for its effect.
        surroundings: Option<PathBuf>,
        /// How the water flows. By default, it stands still.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
        current: Option<CurrentConfig>,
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
    /// Real sensors connected to a Linux computer, recorded to a `.mcap` log while navigating live.
    Hardware {
        /// The GNSS receiver, if there is one. Without it, motion capture shows the position, or `start` says where the boat stands.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
        gnss: Option<ReceiverConfig>,
        /// The IMU.
        /// Unit: none (dimensionless or a table). Default: required.
        imu: ImuChipConfig,
        /// Where the boat stands at the start and which way it points, as far as somebody knows. A heading that nobody states is
        /// taken from motion capture without a receiver, or else found once the boat moves.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
        start: Option<KnownStartConfig>,
        /// Optional OptiTrack motion capture in a surveyed hall.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
        mocap: Option<MocapConfig>,
    },
}

/// A route to plan automatically around fences on the water, in place of `[mission]`.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SailRouteConfig {
    /// How close the boat may come to the border of a fence, in metres. The room it needs to turn comes on top.
    /// Unit: metres. Default: required.
    pub clearance_m: f64,
    /// Where the boat is to go.
    /// Unit: none (dimensionless or a table). Default: required.
    pub goal: SailGoalConfig,
    /// Where the boat may be. There can be no fence. The planned mission gets them too.
    #[serde(default, deserialize_with = "fence_sections")]
    /// Unit: none (dimensionless or a table). Default: `[]`.
    pub fence: Vec<FenceConfig>,
}

/// Where a boat route goes, and how long it holds its place there.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SailGoalConfig {
    /// How far north it is, in metres from the mooring.
    /// Unit: metres. Default: required.
    pub north_m: f64,
    /// How far east it is, in metres from the mooring.
    /// Unit: metres. Default: required.
    pub east_m: f64,
    /// How long to hold place there, in seconds. `None` returns straight away.
    #[serde(default)]
    /// Unit: seconds. Default: omitted; see the description for its effect.
    pub loiter_s: Option<f64>,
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
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BoatConfig {
    /// Which one.
    /// Unit: none (dimensionless or a table). Default: required.
    pub kind: BoatKind,
    /// How its autopilot turns it to its heading and keeps its speed.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    #[serde(default)]
    pub steering: SteeringConfig,
}

impl From<BoatKind> for BoatConfig {
    /// A boat of this kind with its usual steering.
    fn from(kind: BoatKind) -> Self {
        Self {
            kind,
            steering: SteeringConfig::default(),
        }
    }
}

/// How the autopilot of a boat turns it to its heading and keeps its speed: by one PID for the turn and one for the speed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SteeringConfig {
    /// An error of the heading shrinks to about a third in this time, in seconds.
    /// Unit: seconds. Default: 2 s.
    pub heading_time_s: Option<f64>,
    /// How much torque each rad/s of a wrong turn asks for, in N m s/rad.
    /// Unit: N m s/rad. Default: 130 N m s/rad.
    pub turn_gain_n_m_s_per_rad: Option<f64>,
    /// How fast that torque grows for each rad/s of a wrong turn, in N m/rad. It can be zero.
    /// Unit: N m/rad. Default: 100 N m/rad.
    pub turn_integral_gain_n_m_per_rad: Option<f64>,
    /// How much thrust each m/s of a wrong speed asks for, in N s/m.
    /// Unit: N s/m. Default: 90 N s/m.
    pub speed_gain_n_s_per_m: Option<f64>,
    /// How fast that thrust grows for each m/s of a wrong speed, in N/m. The drag of the water is steady, so it can't be zero.
    /// Unit: N/m. Default: 60 N/m.
    pub speed_integral_gain_n_per_m: Option<f64>,
}

/// The boats to choose from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum BoatKind {
    /// The Otter, a boat of 2 m with two hulls, which steers with its two propellers.
    TwoPropellers,
}

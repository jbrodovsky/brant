//! What a flight does: the world or recording that feeds it, the autopilot's parts, and the legs or the mission to
//! fly.

use std::path::{Path, PathBuf};

use serde::{Deserialize, Deserializer};
use strapdown::HealthLimits;
use strapdown::uom::si::length;

use super::sections::{numbered_sections, part_section};
use super::sensors::SensorsSection;
use super::{
    ConfigError, Date, EstimatorConfig, EstimatorKind, EstimatorSection, FrameKind, HasEstimator, ImuChipConfig,
    ImuKey, LATE_BY_DEFAULT, LocalFrameConfig, MavlinkConfig, MocapConfig, NavigationConfig, Output, Read,
    ReceiverConfig, RoutePlanConfig, SensorsConfig, SignalsConfig, StartHeadingConfig, parts, read_file_and,
};
use crate::extension::{Extended, Extension};

/// The settings of a flight in the simulator, a single-estimator replay of a recorded log, or hardware recording on
/// Linux.
///
/// The parts that a file leaves out, and their settings, are those with which the autopilot is tested. When `[source]`
/// has `kind = "recording"` or `kind = "hardware"`, simulation-only sections (`[vehicle]`, `[guidance]`, `[controller]`)
/// and `[estimator]` may be omitted; `[estimator]` then defaults to an EKF with rollback for late measurements (and
/// the ICM-42688-P noise model for hardware).
///
/// # Examples
///
/// ```
/// use std::path::PathBuf;
///
/// use brant_cli::config::{
///     ArmingConfig, ControllerConfig, Date, EstimatorConfig, EstimatorKind, FlightConfig,
///     FlightSource, GuidanceConfig, LateMeasurements, LegConfig, Output, StartConfig, StartUncertaintyConfig,
///     FlightVehicleConfig, VehicleKind, WindConfig,
/// };
///
/// let config = FlightConfig {
///     source: FlightSource::Simulator {
///         seed: 1,
///         date: Some(Date { year: 2026, month: 6, day: 21 }),
///         start: Some(StartConfig {
///             latitude_deg: 45.0,
///             longitude_deg: 10.0,
///             height_m: 250.0,
///             course_deg: 0.0,
///             speed_m_s: None,
///         }),
///         surroundings: None,
///         wind: WindConfig::Steady { to_north_m_s: 3.0, to_east_m_s: -4.0 },
///         gnss_outage: None,
///         mag_outage: None,
///         gnss_drift: None,
///         imu_failure: Vec::new(),
///     },
///     sensors: None,
///     vehicle: FlightVehicleConfig::of(VehicleKind::Multirotor),
///     estimator: EstimatorConfig {
///         late_measurements: LateMeasurements::Rollback,
///         ..EstimatorConfig::new(EstimatorKind::Ekf)
///     },
///     for_every_imu: Vec::new(),
///     guidance: GuidanceConfig::LineOfSight { lookahead_m: None },
///     controller: ControllerConfig::GEOMETRIC,
///     leg: vec![LegConfig::Line { north_m: 200.0, east_m: 0.0, height_m: 260.0, speed_m_s: 5.0 }],
///     mission: None,
///     route: None,
///     mavlink: None,
///     arming: ArmingConfig::default(),
///     start_uncertainty: StartUncertaintyConfig::default(),
///     local_frame: None,
///     signals: None,
///     output: Output::new(PathBuf::from("target/flight")),
/// };
/// let file = r#"
///     [source]
///     kind = "simulator"
///     seed = 1
///     date = 2026-06-21
///
///     [source.start]
///     latitude_deg = 45.0
///     longitude_deg = 10.0
///     height_m = 250.0
///     course_deg = 0.0
///
///     [source.wind]
///     kind = "steady"
///     to_north_m_s = 3.0
///     to_east_m_s = -4.0
///
///     [vehicle]
///     kind = "multirotor"
///
///     [estimator]
///     kind = "ekf"
///
///     [guidance]
///     kind = "line-of-sight"
///
///     [controller]
///     kind = "geometric"
///
///     [[leg]]
///     kind = "line"
///     north_m = 200.0
///     east_m = 0.0
///     height_m = 260.0
///     speed_m_s = 5.0
///
///     [output]
///     folder = "target/flight"
/// "#;
/// assert_eq!(toml::from_str::<FlightConfig>(file)?, config);
/// # Ok::<(), toml::de::Error>(())
/// ```
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(try_from = "FlightFile")]
pub struct FlightConfig {
    /// The simulated world or a recorded log to replay.
    /// Unit: none (dimensionless or a table). Default: required.
    pub source: FlightSource,
    /// The vehicle. Required when `[source]` is `"simulator"`; omitted when replaying a recording.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub vehicle: FlightVehicleConfig,
    /// The sensors that the vehicle carries. `None` is the [standard ones](SensorsConfig::standard) of the vehicle.
    ///
    /// In a file, `[sensors]` describes them, or names a [file](SensorsConfig::read) that does: `file = "sensors.toml"`.
    /// That path is relative to the folder in which the program runs, and only [`read`](Self::read) follows it.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub sensors: Option<SensorsConfig>,
    /// The one estimator that the autopilot flies with, or that replays a recording. To compare several filters, use
    /// `brant doctor compare`.
    ///
    /// In a file with `[sensors]`, what this leaves out about them is as they are: the noise of the IMU, the place of the
    /// antenna, and whether there is a barometer and a magnetometer.
    ///
    /// In a file, `late_measurements` is [`Rollback`](crate::config::LateMeasurements::Rollback) by default, because the
    /// fixes of every real receiver come late. In code, [`EstimatorConfig::new`] doesn't use them. Required when `[source]`
    /// is `"simulator"`; when replaying a recording, omitting it selects an EKF with rollback.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub estimator: EstimatorConfig,
    /// What [`estimator`](Self::estimator) says about every IMU, if the vehicle has several. For the rest, the estimator of
    /// each spare one is told of its own IMU in [`sensors`](Self::sensors).
    ///
    /// In a file, these are the keys that `[estimator]` has.
    /// Unit: none (dimensionless or a table). Default: empty list.
    pub for_every_imu: Vec<ImuKey>,
    /// The law that steers along a leg. Required when `[source]` is `"simulator"`; omitted when replaying a recording.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub guidance: GuidanceConfig,
    /// What holds the attitude. Required when `[source]` is `"simulator"`; omitted when replaying a recording.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub controller: ControllerConfig,
    /// The legs, in the order in which they are flown. A flight has legs or a mission, and not both.
    /// Unit: none (dimensionless or a table). Default: empty list.
    pub leg: Vec<LegConfig>,
    /// The mission to fly in place of legs, from the ground to the ground.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub mission: Option<MissionSource>,
    /// A route to plan automatically into a mission, in place of legs, `[mission]` or `[mavlink]`.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub route: Option<RoutePlanConfig>,
    /// Lets a ground station plan the mission and command the vehicle, in place of legs, `[mission]` or `[route]`.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub mavlink: Option<MavlinkConfig>,
    /// How well the vehicle has to know where it is before it takes off. It isn't for legs, which begin in the air.
    /// Unit: none (dimensionless or a table). Default: `ArmingConfig::default()`.
    pub arming: ArmingConfig,
    /// How far the estimator's start may be from the truth, as it is told.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub start_uncertainty: StartUncertaintyConfig,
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

impl FlightConfig {
    /// A recording replay of `path` with the default EKF estimator and the results in `folder`.
    pub fn recording(path: PathBuf, folder: PathBuf) -> Self {
        Self {
            source: FlightSource::Recording {
                path,
                date: None,
                align: false,
            },
            vehicle: FlightVehicleConfig::of(VehicleKind::Multirotor),
            sensors: None,
            estimator: EstimatorConfig {
                late_measurements: LATE_BY_DEFAULT,
                ..EstimatorConfig::new(EstimatorKind::Ekf)
            },
            for_every_imu: Vec::new(),
            guidance: GuidanceConfig::LineOfSight { lookahead_m: None },
            controller: ControllerConfig::GEOMETRIC,
            leg: Vec::new(),
            mission: None,
            route: None,
            mavlink: None,
            arming: ArmingConfig::default(),
            start_uncertainty: StartUncertaintyConfig::default(),
            local_frame: None,
            signals: None,
            output: Output::new(folder),
        }
    }

    /// Reads the config file at `path`, and the file of its sensors if it names one.
    ///
    /// # Errors
    ///
    /// Returns a [`ConfigError`] if a file cannot be read, is not TOML, lacks a key, or has a key or a part that is not
    /// known. [`run`](crate::fly::run) checks the values.
    pub fn read(path: &Path) -> Result<Self, ConfigError> {
        Self::read_in(path, None).map(|(config, _)| config)
    }

    /// Reads the config with the optional frame override, and returns any warning about unused settings.
    ///
    /// # Errors
    ///
    /// As [`Self::read`].
    pub fn read_in(path: &Path, asked: Option<FrameKind>) -> Read<Self> {
        parts::read_file::<FlightFile>(path)?.read_sensors(path, asked)
    }

    /// Reads the config file at `path` with `number` in place of what it has under `key`, such as `estimator.imu_noise_scale`. In a list of sections,
    /// such as the IMUs of `[[sensors.imu]]`, each gets the number.
    ///
    /// # Errors
    ///
    /// As [`read`](Self::read), and a [`ConfigError`] if there is no section for the key.
    pub fn read_with(path: &Path, key: &str, number: f64) -> Result<Self, ConfigError> {
        let file = parts::read_file_with::<FlightFile>(path, key, number)?;
        file.read_sensors(path, None).map(|(config, _)| config)
    }

    /// Reads the config file at `path` as [`read_in`](Self::read_in) does, for a flight in which the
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
        let (file, table) = read_file_and::<FlightFile>(path, extension)?;
        let (config, unused) = file.read_sensors(path, asked)?;
        Ok(Extended { config, unused, table })
    }

    /// What the estimator of each IMU is told, in the order of the IMUs.
    pub fn estimators(&self) -> Vec<EstimatorConfig> {
        self.sensors_on_board().estimators(&self.estimator, &self.for_every_imu)
    }

    /// The sensors that the vehicle carries, also if the config doesn't say.
    pub fn sensors_on_board(&self) -> SensorsConfig {
        let starts_on_the_ground = self.mission.is_some() || self.route.is_some() || self.mavlink.is_some();
        let standard = || match self.local_frame {
            Some(_) => SensorsConfig::indoors(),
            None => SensorsConfig::standard(self.vehicle.kind(), starts_on_the_ground),
        };
        self.sensors.clone().unwrap_or_else(standard)
    }
}

/// A flight as its file has it, before the estimator is told of the sensors.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct FlightFile {
    /// Unit: none (dimensionless or a table). Default: required.
    source: FlightSource,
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
    vehicle: Option<FlightVehicleConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    sensors: Option<SensorsSection>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    estimator: Option<EstimatorSection>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    guidance: Option<GuidanceConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    controller: Option<ControllerConfig>,
    #[serde(default, deserialize_with = "leg_sections")]
    /// Unit: none (dimensionless or a table). Default: `[]`.
    leg: Vec<LegConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    mission: Option<MissionSource>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    route: Option<RoutePlanConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    mavlink: Option<MavlinkConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: `{"height_m":1.5,"most_imu_noise":5.0,"position_m":1.5}`.
    arming: ArmingConfig,
    #[serde(default)]
    /// Writes what is on the wires of the control loops into the log, for a program that shows them. Without it, the log
    /// has nothing about them.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    signals: Option<SignalsConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    start_uncertainty: StartUncertaintyConfig,
    /// Unit: none (dimensionless or a table). Default: required.
    output: Output,
}

impl HasEstimator for FlightFile {
    fn estimator(&mut self) -> Option<&mut EstimatorSection> {
        self.estimator.as_mut()
    }
}

impl FlightFile {
    /// The flight in the file at `path`, with the file of its sensors if it names one.
    fn read_sensors(mut self, path: &Path, asked: Option<FrameKind>) -> Read<FlightConfig> {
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
    ) -> Result<(FlightConfig, Option<String>), String> {
        let (local_frame, warning) = match &self.source {
            FlightSource::Simulator { start, date, .. } => self.navigation.unwrap_or_default().frame_of_a_mission(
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
        let (vehicle, for_every_imu, estimator, guidance, controller) = match &self.source {
            FlightSource::Simulator { .. } => {
                let estimator = self.estimator.ok_or_else(|| "missing field `estimator`".to_owned())?;
                (
                    self.vehicle.ok_or_else(|| "missing field `vehicle`".to_owned())?,
                    estimator.about_every_imu(),
                    estimator.for_flight(sensors.as_ref()),
                    self.guidance.ok_or_else(|| "missing field `guidance`".to_owned())?,
                    self.controller.ok_or_else(|| "missing field `controller`".to_owned())?,
                )
            }
            FlightSource::Recording { .. } => {
                let estimator = self.estimator.unwrap_or_else(EstimatorSection::default_ekf);
                (
                    self.vehicle
                        .unwrap_or_else(|| FlightVehicleConfig::of(VehicleKind::Multirotor)),
                    estimator.about_every_imu(),
                    estimator.for_replay(sensors.as_ref()),
                    self.guidance
                        .unwrap_or(GuidanceConfig::LineOfSight { lookahead_m: None }),
                    self.controller.unwrap_or(ControllerConfig::GEOMETRIC),
                )
            }
            FlightSource::Hardware { .. } => {
                let for_every_imu = self
                    .estimator
                    .as_ref()
                    .map_or_else(Vec::new, EstimatorSection::about_every_imu);
                (
                    self.vehicle
                        .unwrap_or_else(|| FlightVehicleConfig::of(VehicleKind::Multirotor)),
                    for_every_imu,
                    EstimatorSection::for_hardware(self.estimator)?,
                    self.guidance
                        .unwrap_or(GuidanceConfig::LineOfSight { lookahead_m: None }),
                    self.controller.unwrap_or(ControllerConfig::GEOMETRIC),
                )
            }
        };
        Ok((
            FlightConfig {
                source: self.source,
                vehicle,
                for_every_imu,
                estimator,
                sensors,
                guidance,
                controller,
                leg: self.leg,
                mission: self.mission,
                route: self.route,
                mavlink: self.mavlink,
                arming: self.arming,
                start_uncertainty: self.start_uncertainty,
                local_frame,
                signals: self.signals,
                output: self.output,
            },
            warning,
        ))
    }
}

impl TryFrom<FlightFile> for FlightConfig {
    type Error = String;

    fn try_from(mut file: FlightFile) -> Result<Self, String> {
        parts::refuse_unread(file.parts.as_deref(), "FlightConfig::read")?;
        let sensors = file.sensors.take();
        let sensors = sensors.map(|sensors| sensors.inline("FlightConfig::read"));
        file.into_config(sensors.transpose()?, None).map(|(config, _)| config)
    }
}

/// How well a vehicle on the ground has to know where it is, by its own account, before it takes off.
///
/// The defaults are those of [`HealthLimits`], which an ordinary receiver meets. A worse one is off by more for minutes on
/// end. The estimator states that, by its `gnss_lasting_error_ned_m`, and then the vehicle only takes off if these numbers
/// allow for it.
///
/// It also says how much noisier than stated the IMU may be.
///
/// In a local frame, the vehicle has limits of its own, which are those of a room or a harbour. `position_m` and `height_m` only count
/// there if they are stricter than these.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ArmingConfig {
    /// The largest standard deviation of the position on the level, to the north and to the east together, in metres.
    /// Unit: metres. Default: from `HealthLimits::default()`.
    pub position_m: f64,
    /// The largest standard deviation of the height, in metres.
    /// Unit: metres. Default: from `HealthLimits::default()`.
    pub height_m: f64,
    /// How many times the noise that `[estimator]` states each IMU may have, while the vehicle stands. The estimator is
    /// told the noise that was measured then, if that is more. With 1, no noise is measured, and an IMU that
    /// is clearly noisier keeps the vehicle on the ground. `None` is [5](Self::USUAL_MOST_IMU_NOISE).
    ///
    /// It can't be set in a local frame, because no noise is measured there.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub most_imu_noise: Option<f64>,
}

impl ArmingConfig {
    /// The [`most_imu_noise`](Self::most_imu_noise) on the Earth if nobody says another.
    pub const USUAL_MOST_IMU_NOISE: f64 = 5.0;

    /// How many times its stated noise an IMU may have on the Earth.
    pub(crate) fn most_noise(&self) -> f64 {
        self.most_imu_noise.unwrap_or(Self::USUAL_MOST_IMU_NOISE)
    }

    /// Whether every number is the usual one, also if it is written out.
    pub(crate) fn is_usual(&self) -> bool {
        let written_out = Self {
            most_imu_noise: Some(self.most_noise()),
            ..*self
        };
        let usual = Self {
            most_imu_noise: Some(Self::USUAL_MOST_IMU_NOISE),
            ..Self::default()
        };
        written_out == usual
    }
}

impl Default for ArmingConfig {
    fn default() -> Self {
        let limits = HealthLimits::default();
        Self {
            position_m: limits.position.get::<length::meter>(),
            height_m: limits.height.get::<length::meter>(),
            most_imu_noise: None,
        }
    }
}

/// How far the estimator's start may be from the truth, as standard deviations that it is told.
///
/// It is what the estimator believes. The start and the biases of the simulated sensors stay as they are, so that a study can
/// tell it too little or too much. Every number is more than zero.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct StartUncertaintyConfig {
    /// Of the position along each axis, in metres. Only for legs: a vehicle that waits for a mission measures where it is.
    /// Unit: metres. Default: 2 m.
    pub position_m: Option<f64>,
    /// Of the velocity along each axis, in m/s. Only for legs.
    /// Unit: m/s. Default: 0.2 m/s.
    pub velocity_m_s: Option<f64>,
    /// Of how it leans, in degrees. Only for legs.
    /// Unit: degrees. Default: 1 degree.
    pub tilt_deg: Option<f64>,
    /// Of the heading, in degrees. Only for legs.
    /// Unit: degrees. Default: 2 degrees.
    pub heading_deg: Option<f64>,
    /// Of the bias of each accelerometer, in m/s².
    /// Unit: m/s². Default: 0.03 m/s².
    pub accel_bias_m_s2: Option<f64>,
    /// Of the bias of each gyroscope, in rad/s. A vehicle that waits for a mission measures the bias, and uses this
    /// number to tell a bias from a movement.
    /// Unit: rad/s. Default: 0.001 rad/s.
    pub gyro_bias_rad_s: Option<f64>,
    /// Of the bias of the barometer, as a height in metres. A vehicle that waits for a mission on the Earth measures it.
    /// Unit: metres. Default: 42 m.
    pub baro_bias_m: Option<f64>,
    /// Of the bias of the magnetometer along each axis, in microtesla. Not in a local frame, which has none.
    /// Unit: microtesla. Default: 1 µT.
    pub mag_bias_ut: Option<f64>,
}

/// Where a flight has its mission from.
#[derive(Clone, Debug, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MissionSource {
    /// The mission file, which [`MissionConfig`](super::MissionConfig) describes. The path is relative to the folder in
    /// which the program runs.
    /// Unit: path. Default: required.
    pub file: PathBuf,
}

fn leg_sections<'de, D: Deserializer<'de>>(sections: D) -> Result<Vec<LegConfig>, D::Error> {
    numbered_sections(sections, "leg")
}

/// Where a flight gets its measurements from: the simulator, a recorded log or real hardware on Linux. In a config
/// file, `kind` says which.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(remote = "Self", rename_all = "lowercase", deny_unknown_fields)]
pub enum FlightSource {
    /// The simulated world: its random numbers, its date, the start, the wind and what goes wrong.
    Simulator {
        /// Which random numbers the sensors and the gusts get. The same config with the same seed gives the same flight,
        /// bit for bit.
        /// Unit: none (dimensionless or a table). Default: required.
        seed: u64,
        /// The day of the flight, for the [Earth's magnetic field](strapdown_cli::magnetic_field).
        #[serde(default)]
        /// Unit: calendar date. Default: omitted; required for a geodetic simulation.
        date: Option<Date>,
        /// Where the flight starts, and how.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: omitted; required for a geodetic simulation.
        start: Option<StartConfig>,
        /// A file that says what is around the vehicle: walls, pillars, buildings and hills, and how the water moves. It is a
        /// [`Surroundings`](brant_world::Surroundings). The path is relative to the folder in which the program runs.
        ///
        /// The flight ends badly if the vehicle touches something of that. It doesn't see any of it: the fences of its mission
        /// are what it knows. Places and heights are measured as those of the fences are, so from the start, or in a local frame
        /// from its origin. A flight of `[[leg]]` can't have one.
        #[serde(default)]
        /// Unit: path. Default: omitted; see the description for its effect.
        surroundings: Option<PathBuf>,
        /// The wind.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: `{"kind":"none"}`.
        wind: WindConfig,
        /// A time in which the GNSS receiver gives nothing.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
        gnss_outage: Option<OutageConfig>,
        /// The same for the magnetometer.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
        mag_outage: Option<OutageConfig>,
        /// A time in which the positions of one GNSS receiver go off ever further, and it doesn't say so.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
        gnss_drift: Option<GnssDriftConfig>,
        /// The failures of IMUs, each written `[[source.imu_failure]]`.
        #[serde(default, deserialize_with = "imu_failure_sections")]
        /// Unit: none (dimensionless or a table). Default: `[]`.
        imu_failure: Vec<ImuFailureConfig>,
    },
    /// A recorded `.mcap` log to replay through the estimator.
    Recording {
        /// The recorded log file, relative to the folder in which the program runs.
        /// Unit: path. Default: required.
        path: PathBuf,
        /// The day of the flight, for the [Earth's magnetic field](strapdown_cli::magnetic_field), when the estimator
        /// uses a magnetometer.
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
        /// The GNSS receiver.
        /// Unit: none (dimensionless or a table). Default: required.
        gnss: ReceiverConfig,
        /// The IMU.
        /// Unit: none (dimensionless or a table). Default: required.
        imu: ImuChipConfig,
        /// Which way the vehicle points at the start. `None` if nobody knows: the estimator then finds it once the
        /// vehicle moves.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
        start: Option<StartHeadingConfig>,
        /// Optional OptiTrack motion capture in a surveyed hall.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
        mocap: Option<MocapConfig>,
    },
}

impl<'de> Deserialize<'de> for FlightSource {
    fn deserialize<D: Deserializer<'de>>(section: D) -> Result<Self, D::Error> {
        part_section(section, Self::deserialize)
    }
}

fn imu_failure_sections<'de, D: Deserializer<'de>>(sections: D) -> Result<Vec<ImuFailureConfig>, D::Error> {
    numbered_sections(sections, "source.imu_failure")
}

/// Where a flight starts, and how.
///
/// With legs, the vehicle is in the air already, in steady flight. With a mission, it stands on the ground: a multirotor
/// on its feet, and a fixed-wing on a launcher.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StartConfig {
    /// The latitude, in degrees.
    /// Unit: degrees. Default: required.
    pub latitude_deg: f64,
    /// The longitude, in degrees.
    /// Unit: degrees. Default: required.
    pub longitude_deg: f64,
    /// The height above the ellipsoid, in metres. With a mission, it is that of the ground.
    /// Unit: metres. Default: required.
    pub height_m: f64,
    /// The course over the ground, in degrees clockwise from north. The nose of a multirotor points there too, and so
    /// does the launcher of a fixed-wing.
    /// Unit: degrees. Default: required.
    pub course_deg: f64,
    /// The speed, in m/s: over the ground for a multirotor, and through the air for a fixed-wing. `None` is 0 for the
    /// first, and 25 for the second.
    ///
    /// With a mission, it is how fast a fixed-wing leaves its launcher, over the ground, and `None` is 24. A multirotor
    /// has none then.
    #[serde(default)]
    /// Unit: m/s. Default: omitted; see the description for its effect.
    pub speed_m_s: Option<f64>,
}

/// The wind. In a config file, `kind` says which. It is given by where it blows to, so one that comes from the west has
/// `to_east_m_s` above zero.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
// `remote` makes `Self::deserialize`, for the trait's method of the same name below.
#[serde(remote = "Self", rename_all = "lowercase", deny_unknown_fields)]
pub enum WindConfig {
    /// Still air. It has no keys, and the braces are what refuses any.
    None {},
    /// The same wind everywhere.
    Steady {
        /// How fast the air moves to the north, in m/s.
        /// Unit: m/s. Default: required.
        to_north_m_s: f64,
        /// How fast it moves to the east, in m/s.
        /// Unit: m/s. Default: required.
        to_east_m_s: f64,
    },
    /// A steady wind with [gusts](strapdown_physics::Gusts). They need one height above the ground and one airspeed for
    /// the whole flight.
    ///
    /// Both are stated here, and not taken from the start and the legs. A flight knows only its height above the
    /// ellipsoid, and the airspeed of a multirotor depends on where it flies. It also means that another leg doesn't
    /// change the gusts.
    Gusts {
        /// How fast the air moves to the north without the gusts, in m/s.
        /// Unit: m/s. Default: required.
        to_north_m_s: f64,
        /// How fast it moves to the east, in m/s.
        /// Unit: m/s. Default: required.
        to_east_m_s: f64,
        /// The wind speed at 20 feet above the ground, in m/s, which sets how strong the gusts are. They are light at 7.7,
        /// moderate at 15.4 and severe at 23.2.
        /// Unit: m/s. Default: required.
        speed_at_20_feet_m_s: f64,
        /// The height of the flight above the ground, in metres: up to 304.8, which is 1000 feet.
        /// Unit: metres. Default: required.
        height_above_ground_m: f64,
        /// How fast the vehicle flies through the air, in m/s. For a multirotor that hovers, that is the speed of the
        /// wind.
        /// Unit: m/s. Default: required.
        airspeed_m_s: f64,
    },
}

impl Default for WindConfig {
    fn default() -> Self {
        Self::None {}
    }
}

impl<'de> Deserialize<'de> for WindConfig {
    fn deserialize<D: Deserializer<'de>>(section: D) -> Result<Self, D::Error> {
        part_section(section, Self::deserialize)
    }
}

/// A time in which a sensor gives nothing.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OutageConfig {
    /// When it begins, in seconds from the start of the simulation. A mission begins some time later than that, when the
    /// vehicle has found out how it stands.
    /// Unit: seconds. Default: required.
    pub begin_s: f64,
    /// How long it is, in seconds.
    /// Unit: seconds. Default: required.
    pub duration_s: f64,
}

/// A GNSS receiver whose positions go off ever further. Its velocities stay right, and so do the other receivers.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GnssDriftConfig {
    /// Which receiver: 0 is the first, and 1 and 2 are the ones after it.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: `0`.
    pub receiver: u8,
    /// How much further each second, in m/s to the north, to the east and down.
    /// Unit: m/s. Default: required.
    pub drift_ned_m_s: [f64; 3],
    /// When it begins, in seconds from the start of the simulation, as in an [`OutageConfig`].
    /// Unit: seconds. Default: required.
    pub begin_s: f64,
    /// How long it lasts, in seconds. The positions are then right at once. `None` is to the end of the flight.
    #[serde(default)]
    /// Unit: seconds. Default: omitted; see the description for its effect.
    pub duration_s: Option<f64>,
}

/// A failure of one IMU. The others go on as they were.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImuFailureConfig {
    /// Which IMU fails: 0 is the first of `[sensors]`, and 1 and 2 are the ones after it.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: `0`.
    pub imu: u8,
    /// What it does from then on.
    /// Unit: none (dimensionless or a table). Default: required.
    pub kind: ImuFailureKind,
    /// When it begins, in seconds from the start of the simulation, as in an [`OutageConfig`].
    /// Unit: seconds. Default: required.
    pub begin_s: f64,
    /// How long it lasts, in seconds. `None` is to the end of the flight.
    #[serde(default)]
    /// Unit: seconds. Default: omitted; see the description for its effect.
    pub duration_s: Option<f64>,
    /// How much its gyroscope is off, in rad/s forward, to the right and down. If it [drifts](ImuFailureKind::Drifts), that
    /// is after one second, and twice as much after two.
    #[serde(default)]
    /// Unit: rad/s. Default: `[0.0,0.0,0.0]`.
    pub gyro_rad_s: [f64; 3],
    /// The same for its accelerometer, in m/s^2.
    #[serde(default)]
    /// Unit: m/s². Default: `[0.0,0.0,0.0]`.
    pub accel_m_s2: [f64; 3],
}

/// What an IMU does that fails.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ImuFailureKind {
    /// It sends nothing any more.
    Stops,
    /// It sends its last sample again and again.
    Sticks,
    /// It is off by the same from one sample to the next.
    Jumps,
    /// It gets more and more wrong.
    Drifts,
}

/// The vehicle that a route is for.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VehicleConfig {
    /// Which one.
    /// Unit: none (dimensionless or a table). Default: required.
    pub kind: VehicleKind,
}

/// The vehicle that flies, and how quickly its autopilot gets it to where it should be. In a config file, `kind` says which one.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(remote = "Self", rename_all = "kebab-case", deny_unknown_fields)]
pub enum FlightVehicleConfig {
    /// PX4's x500, a quadrotor of 2 kg.
    Multirotor {
        /// How quickly it gets to where it should be.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
        response: MultirotorResponseConfig,
    },
    /// The Aerosonde, a small aircraft with a wingspan of 2.9 m.
    FixedWing {
        /// How quickly it gets to where it should be.
        #[serde(default)]
        /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
        response: FixedWingResponseConfig,
    },
}

impl FlightVehicleConfig {
    /// A vehicle of this kind with its usual response.
    pub fn of(kind: VehicleKind) -> Self {
        match kind {
            VehicleKind::Multirotor => Self::Multirotor {
                response: MultirotorResponseConfig::default(),
            },
            VehicleKind::FixedWing => Self::FixedWing {
                response: FixedWingResponseConfig::default(),
            },
        }
    }

    /// Which one it is.
    pub const fn kind(&self) -> VehicleKind {
        match self {
            Self::Multirotor { .. } => VehicleKind::Multirotor,
            Self::FixedWing { .. } => VehicleKind::FixedWing,
        }
    }
}

impl<'de> Deserialize<'de> for FlightVehicleConfig {
    fn deserialize<D: Deserializer<'de>>(section: D) -> Result<Self, D::Error> {
        part_section(section, Self::deserialize)
    }
}

/// How quickly the autopilot of a multirotor gets it to where it should be.
///
/// The numbers depend on each other, and on the attitude controller. Those that would make the vehicle swing or miss its place are
/// refused.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MultirotorResponseConfig {
    /// An error of the position shrinks to about a third in this time, in seconds. At least 3 times `velocity_time_s`.
    /// Unit: seconds. Default: 0.6 s.
    pub position_time_s: Option<f64>,
    /// An error of the velocity shrinks to about a third in this time, in seconds.
    /// Unit: seconds. Default: 0.2 s.
    pub velocity_time_s: Option<f64>,
    /// The time over which it learns the force of a steady wind, in seconds. At least 4.5 times `velocity_time_s`.
    /// Unit: seconds. Default: 2 s.
    pub wind_time_s: Option<f64>,
    /// How fast it closes in on a point that is far away, in m/s. So this says how long it takes to get back to its way. It has to
    /// be slow enough to stop within `position_time_s`.
    /// Unit: m/s. Default: 3 m/s.
    pub approach_speed_m_s: Option<f64>,
}

/// How quickly the autopilot of a fixed-wing aircraft gets it to where it should be.
///
/// Shorter times make it quicker, and let noise of the airspeed and of the height move the throttle and the elevator more.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct FixedWingResponseConfig {
    /// An error of the course shrinks to about a third in this time, in seconds.
    /// Unit: seconds. Default: 2 s.
    pub course_time_s: Option<f64>,
    /// An error of the height shrinks to about a third in this time, in seconds, if the motor has the power.
    /// Unit: seconds. Default: 4 s.
    pub height_time_s: Option<f64>,
    /// An error of the airspeed shrinks to about a third in this time, in seconds, if the motor has the power.
    /// Unit: seconds. Default: 3 s.
    pub airspeed_time_s: Option<f64>,
    /// The time over which it learns its drag and its pitch, where they aren't as expected, in seconds.
    /// Unit: seconds. Default: 6 s.
    pub learning_time_s: Option<f64>,
    /// How much more climb is asked for at once, for each m/s that was asked for before and didn't come. Zero or more. The larger it
    /// is, the better it holds its climb rate in gusts, until the nose begins to swing.
    /// Unit: none (dimensionless). Default: 2.
    pub climb_gain: Option<f64>,
}

/// The vehicles to choose from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum VehicleKind {
    /// PX4's x500, a quadrotor of 2 kg.
    Multirotor,
    /// The Aerosonde, a small aircraft with a wingspan of 2.9 m.
    FixedWing,
}

/// The keys of `[guidance]` that a ground station can read and set, each with its name as a MAVLink parameter.
pub const GUIDANCE_PARAMETERS: [(&str, &str); 4] = [
    ("approach_angle_deg", "GUID_APPROACH"),
    ("gain_per_m", "GUID_GAIN"),
    ("lookahead_m", "GUID_LOOKAHEAD"),
    ("integral_gain_m_s", "GUID_INT_GAIN"),
];

/// The name of the MAVLink parameter for this key of `[guidance]`, if it has one.
pub fn guidance_parameter(key: &str) -> Option<&'static str> {
    let found = GUIDANCE_PARAMETERS.iter().find(|(known, _)| *known == key);
    found.map(|(_, name)| *name)
}

/// The law that steers along a leg. In a config file, `kind` says which.
///
/// Each setting has a default that suits the vehicle at the speed of the fastest leg.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(remote = "Self", rename_all = "kebab-case", deny_unknown_fields)]
pub enum GuidanceConfig {
    /// Crosses towards the leg at an angle that gets smaller the closer the vehicle is.
    VectorField {
        /// The angle far from the leg, in degrees.
        #[serde(default)]
        /// Unit: degrees. Default: omitted; see the description for its effect.
        approach_angle_deg: Option<f64>,
        /// How soon the angle gets smaller, per metre. At a distance of 1 over this, it is half of the largest.
        #[serde(default)]
        /// Unit: 1/m. Default: omitted; see the description for its effect.
        gain_per_m: Option<f64>,
    },
    /// Aims at a point of the leg ahead of the vehicle.
    LineOfSight {
        /// How far ahead, in metres.
        #[serde(default)]
        /// Unit: metres. Default: omitted; see the description for its effect.
        lookahead_m: Option<f64>,
    },
    /// The same with an integral, which takes out a steady distance from the leg.
    IntegralLineOfSight {
        /// How far ahead, in metres.
        #[serde(default)]
        /// Unit: metres. Default: omitted; see the description for its effect.
        lookahead_m: Option<f64>,
        /// How quickly the integral grows, in m/s.
        #[serde(default)]
        /// Unit: m/s. Default: omitted; see the description for its effect.
        integral_gain_m_s: Option<f64>,
    },
    /// Flies an arc to a point of the leg that is a fixed distance away.
    PurePursuit {
        /// How far away, in metres.
        #[serde(default)]
        /// Unit: metres. Default: omitted; see the description for its effect.
        lookahead_m: Option<f64>,
    },
}

impl<'de> Deserialize<'de> for GuidanceConfig {
    fn deserialize<D: Deserializer<'de>>(section: D) -> Result<Self, D::Error> {
        part_section(section, Self::deserialize)
    }
}

/// What holds the attitude. In a config file, `kind` says which controller.
///
/// Each gain has a default that suits the vehicle. The attitude has to follow quicker than the vehicle should
/// [respond](FlightVehicleConfig), since it has to tilt before it can move. A gain that is too low for that is refused.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(remote = "Self", rename_all = "lowercase", deny_unknown_fields)]
pub enum ControllerConfig {
    /// The geometric controller, which knows the inertia and has no integral.
    Geometric {
        /// How much torque each radian of an attitude error asks for, in N m/rad.
        #[serde(default)]
        /// Unit: N m/rad. Default: that of the vehicle.
        attitude_gain_n_m_per_rad: Option<f64>,
        /// How much torque each rad/s of a wrong turn rate asks for, in N m s/rad.
        #[serde(default)]
        /// Unit: N m s/rad. Default: that of the vehicle.
        rate_gain_n_m_s_per_rad: Option<f64>,
    },
    /// A PID for each axis.
    Pid {
        /// How much torque each radian of an attitude error asks for, in N m/rad.
        #[serde(default)]
        /// Unit: N m/rad. Default: that of the vehicle.
        attitude_gain_n_m_per_rad: Option<f64>,
        /// How much torque each rad/s of a wrong turn rate asks for, in N m s/rad.
        #[serde(default)]
        /// Unit: N m s/rad. Default: that of the vehicle.
        rate_gain_n_m_s_per_rad: Option<f64>,
        /// How fast the torque grows for each rad/s of a wrong turn rate, in N m/rad. Zero leaves the integral out. An aircraft
        /// has none for yaw, whatever this says.
        #[serde(default)]
        /// Unit: N m/rad. Default: that of the vehicle.
        integral_gain_n_m_per_rad: Option<f64>,
    },
}

impl ControllerConfig {
    /// The geometric controller with the gains of the vehicle.
    pub const GEOMETRIC: Self = Self::Geometric {
        attitude_gain_n_m_per_rad: None,
        rate_gain_n_m_s_per_rad: None,
    };
    /// The PIDs with the gains of the vehicle.
    pub const PID: Self = Self::Pid {
        attitude_gain_n_m_per_rad: None,
        rate_gain_n_m_s_per_rad: None,
        integral_gain_n_m_per_rad: None,
    };
}

impl<'de> Deserialize<'de> for ControllerConfig {
    fn deserialize<D: Deserializer<'de>>(section: D) -> Result<Self, D::Error> {
        part_section(section, Self::deserialize)
    }
}

/// A part of the path. In a config file, `kind` says which.
///
/// Places are in metres north and east of the start, and heights in metres above the ellipsoid. The speed is that over
/// the ground for a multirotor, and through the air for a fixed-wing.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(remote = "Self", rename_all = "lowercase", deny_unknown_fields)]
pub enum LegConfig {
    /// Straight from the end of the last leg, or from the start, to a point. The height changes evenly on the way.
    Line {
        /// How far north the end is.
        /// Unit: metres. Default: required.
        north_m: f64,
        /// How far east the end is.
        /// Unit: metres. Default: required.
        east_m: f64,
        /// The height at the end.
        /// Unit: metres. Default: required.
        height_m: f64,
        /// The speed, in m/s.
        /// Unit: m/s. Default: required.
        speed_m_s: f64,
    },
    /// Round a centre, from the point of the circle that is closest to the end of the last leg.
    Orbit {
        /// How far north the centre is.
        /// Unit: metres. Default: required.
        north_m: f64,
        /// How far east the centre is.
        /// Unit: metres. Default: required.
        east_m: f64,
        /// The height of the whole orbit.
        /// Unit: metres. Default: required.
        height_m: f64,
        /// The speed, in m/s.
        /// Unit: m/s. Default: required.
        speed_m_s: f64,
        /// The distance from the centre, in metres.
        /// Unit: metres. Default: required.
        radius_m: f64,
        /// Which way round.
        /// Unit: none (dimensionless or a table). Default: required.
        direction: OrbitDirection,
        /// How often to go round. It need not be a whole number.
        /// Unit: none (dimensionless or a table). Default: required.
        turns: f64,
    },
}

impl<'de> Deserialize<'de> for LegConfig {
    fn deserialize<D: Deserializer<'de>>(section: D) -> Result<Self, D::Error> {
        part_section(section, Self::deserialize)
    }
}

/// Which way an orbit is flown.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum OrbitDirection {
    /// To the right: clockwise, seen from above.
    Right,
    /// To the left: anticlockwise, seen from above.
    Left,
}

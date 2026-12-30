//! What a flight in the simulator does: the world that it is in, the autopilot's parts, and the legs or the mission to
//! fly.

use std::path::{Path, PathBuf};

use serde::{Deserialize, Deserializer};
use strapdown::HealthLimits;
use strapdown::uom::si::length;

use super::sections::{numbered_sections, part_section};
use super::sensors::SensorsSection;
use super::{
    ConfigError, Date, EstimatorConfig, EstimatorSection, FrameKind, ImuKey, LocalFrameConfig, MavlinkConfig,
    NavigationConfig, Output, Read, SensorsConfig, read_flight, read_flight_and,
};
use crate::extension::Extended;

/// The settings of a flight in the simulator.
///
/// The parts that a file leaves out, and their settings, are those with which the autopilot is tested.
///
/// # Examples
///
/// ```
/// use std::path::PathBuf;
///
/// use brant_cli::config::{
///     ArmingConfig, ControllerConfig, ControllerKind, Date, EstimatorConfig, EstimatorKind, FlightConfig, GuidanceConfig,
///     LateMeasurements, LegConfig, Output, SimulatorKind, SimulatorSource, StartConfig, VehicleConfig, VehicleKind, WindConfig,
/// };
///
/// let config = FlightConfig {
///     source: SimulatorSource {
///         kind: SimulatorKind::Simulator,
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
///         imu_failure: Vec::new(),
///     },
///     sensors: None,
///     vehicle: VehicleConfig { kind: VehicleKind::Multirotor },
///     estimator: EstimatorConfig {
///         late_measurements: LateMeasurements::Rollback,
///         ..EstimatorConfig::new(EstimatorKind::Ekf)
///     },
///     for_every_imu: Vec::new(),
///     guidance: GuidanceConfig::LineOfSight { lookahead_m: None },
///     controller: ControllerConfig { kind: ControllerKind::Geometric },
///     leg: vec![LegConfig::Line { north_m: 200.0, east_m: 0.0, height_m: 260.0, speed_m_s: 5.0 }],
///     mission: None,
///     mavlink: None,
///     local_frame: None,
///     arming: ArmingConfig::default(),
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
    /// The simulated world.
    /// Unit: none (dimensionless or a table). Default: required.
    pub source: SimulatorSource,
    /// The vehicle.
    /// Unit: none (dimensionless or a table). Default: required.
    pub vehicle: VehicleConfig,
    /// The sensors that the vehicle carries. `None` is the [standard ones](SensorsConfig::standard) of the vehicle.
    ///
    /// In a file, `[sensors]` describes them, or names a [file](SensorsConfig::read) that does: `file = "sensors.toml"`.
    /// That path is relative to the folder in which the program runs, and only [`read`](Self::read) follows it.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub sensors: Option<SensorsConfig>,
    /// The one estimator that the autopilot flies with. To compare it with others, replay the flight's log.
    ///
    /// In a file with `[sensors]`, what this leaves out about them is as they are: the noise of the IMU, the place of the
    /// antenna, and whether there is a barometer and a magnetometer.
    ///
    /// In a file, `late_measurements` is [`Rollback`](crate::config::LateMeasurements::Rollback) by default, because the
    /// fixes of every real receiver come late. In code, [`EstimatorConfig::new`] doesn't use them.
    /// Unit: none (dimensionless or a table). Default: required.
    pub estimator: EstimatorConfig,
    /// What [`estimator`](Self::estimator) says about every IMU, if the vehicle has several. For the rest, the estimator of
    /// each spare one is told of its own IMU in [`sensors`](Self::sensors).
    ///
    /// In a file, these are the keys that `[estimator]` has.
    /// Unit: none (dimensionless or a table). Default: empty list.
    pub for_every_imu: Vec<ImuKey>,
    /// The law that steers along a leg.
    /// Unit: none (dimensionless or a table). Default: required.
    pub guidance: GuidanceConfig,
    /// What holds the attitude.
    /// Unit: none (dimensionless or a table). Default: required.
    pub controller: ControllerConfig,
    /// The legs, in the order in which they are flown. A flight has legs or a mission, and not both.
    /// Unit: none (dimensionless or a table). Default: empty list.
    pub leg: Vec<LegConfig>,
    /// The mission to fly in place of legs, from the ground to the ground.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub mission: Option<MissionSource>,
    /// Lets a ground station plan the mission and command the vehicle, in place of legs or a mission file.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub mavlink: Option<MavlinkConfig>,
    /// How well the vehicle has to know where it is before it takes off. It isn't for legs, which begin in the air.
    /// Unit: none (dimensionless or a table). Default: `ArmingConfig::default()`.
    pub arming: ArmingConfig,
    /// A room in place of the Earth, for a flight without GNSS. In a file, that is [`[navigation]`](NavigationConfig) with
    /// `frame = "local"`.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub local_frame: Option<LocalFrameConfig>,
    /// Where the results go.
    /// Unit: none (dimensionless or a table). Default: required.
    pub output: Output,
}

impl FlightConfig {
    /// Reads the config file at `path`, and the file of its sensors if it names one.
    ///
    /// # Errors
    ///
    /// Returns a [`ConfigError`] if a file cannot be read, is not TOML, lacks a key, has a key or a part that is not
    /// known, is for a replay, or has settings in `[navigation]` that its frame doesn't have. [`run`](crate::fly::run) checks the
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
        read_flight::<FlightFile>(path)?.read_sensors(path, asked)
    }

    /// Reads the config file at `path` as [`read_in`](Self::read_in) does, for a flight in which the
    /// [extension](crate::extension) of this `name` can take part. Also returns the table of that name, if the file has it.
    ///
    /// # Errors
    ///
    /// As [`read`](Self::read). It is also an error if the name is that of a section of `brant` itself, whether or not the file has it.
    /// What is in the table isn't checked. If the file has it, an error about another table names the key, but not the line.
    pub fn read_extended(path: &Path, asked: Option<FrameKind>, name: &str) -> Result<Extended<Self>, ConfigError> {
        let (file, table) = read_flight_and::<FlightFile>(path, name)?;
        let (config, unused) = file.read_sensors(path, asked)?;
        Ok(Extended { config, unused, table })
    }

    /// The sensors that the vehicle carries, also if the config doesn't say.
    pub fn sensors_on_board(&self) -> SensorsConfig {
        let starts_on_the_ground = self.mission.is_some() || self.mavlink.is_some();
        let standard = || match self.local_frame {
            Some(_) => SensorsConfig::indoors(),
            None => SensorsConfig::standard(self.vehicle.kind, starts_on_the_ground),
        };
        self.sensors.clone().unwrap_or_else(standard)
    }
}

/// A flight as its file has it, before the estimator is told of the sensors.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct FlightFile {
    /// Unit: none (dimensionless or a table). Default: required.
    source: SimulatorSource,
    /// In which frame the vehicle navigates.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    navigation: Option<NavigationConfig>,
    /// Unit: none (dimensionless or a table). Default: required.
    vehicle: VehicleConfig,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    sensors: Option<SensorsSection>,
    /// Unit: none (dimensionless or a table). Default: required.
    estimator: EstimatorSection,
    /// Unit: none (dimensionless or a table). Default: required.
    guidance: GuidanceConfig,
    /// Unit: none (dimensionless or a table). Default: required.
    controller: ControllerConfig,
    #[serde(default, deserialize_with = "leg_sections")]
    /// Unit: none (dimensionless or a table). Default: `[]`.
    leg: Vec<LegConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    mission: Option<MissionSource>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    mavlink: Option<MavlinkConfig>,
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: `{"height_m":1.5,"most_imu_noise":null,"position_m":1.5}`.
    arming: ArmingConfig,
    /// Unit: none (dimensionless or a table). Default: required.
    output: Output,
}

impl FlightFile {
    /// The flight in the file at `path`, with the file of its sensors if it names one.
    fn read_sensors(mut self, path: &Path, asked: Option<FrameKind>) -> Read<FlightConfig> {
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
    ) -> Result<(FlightConfig, Option<String>), String> {
        let (local_frame, unused) = self.navigation.unwrap_or_default().frame_of_a_mission(
            asked,
            &[
                ("`[source.start]`", self.source.start.is_some()),
                ("`date` in `[source]`", self.source.date.is_some()),
            ],
        )?;
        let config = FlightConfig {
            source: self.source,
            vehicle: self.vehicle,
            for_every_imu: self.estimator.about_every_imu(),
            estimator: self.estimator.for_flight(sensors.as_ref()),
            sensors,
            guidance: self.guidance,
            controller: self.controller,
            leg: self.leg,
            mission: self.mission,
            mavlink: self.mavlink,
            arming: self.arming,
            local_frame,
            output: self.output,
        };
        Ok((config, unused))
    }
}

impl TryFrom<FlightFile> for FlightConfig {
    type Error = String;

    fn try_from(mut file: FlightFile) -> Result<Self, String> {
        let sensors = file.sensors.take();
        let sensors = sensors.map(|sensors| sensors.inline("FlightConfig::read"));
        file.with_sensors(sensors.transpose()?, None).map(|(config, _)| config)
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

/// The simulated world: its random numbers, its date, the start, the wind and what goes wrong.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SimulatorSource {
    /// What kind of source it is. A flight has only this one.
    /// Unit: none (dimensionless or a table). Default: required.
    pub kind: SimulatorKind,
    /// Which random numbers the sensors and the gusts get. The same config with the same seed gives the same flight, bit
    /// for bit.
    /// Unit: none (dimensionless or a table). Default: required.
    pub seed: u64,
    /// The day of the flight, for the [Earth's magnetic field](strapdown_cli::magnetic_field). A flight on the Earth needs it, and one in
    /// a local frame doesn't use it.
    #[serde(default)]
    /// Unit: calendar date. Default: omitted; see the description for its effect.
    pub date: Option<Date>,
    /// Where the flight starts, and how. A flight on the Earth needs it, and one in a local frame doesn't use it.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub start: Option<StartConfig>,
    /// A file that says what is around the vehicle: walls, pillars, buildings and hills, and how the water moves. It is a
    /// [`Surroundings`](brant_world::Surroundings). The path is relative to the folder in which the program runs.
    ///
    /// The flight ends badly if the vehicle touches something of that. It doesn't see any of it: the fences of its mission are what
    /// it knows. Places and heights are measured as those of the fences are, so from the start, or in a local frame from its origin. A
    /// flight of `[[leg]]` can't have one.
    #[serde(default)]
    /// Unit: path. Default: omitted; see the description for its effect.
    pub surroundings: Option<PathBuf>,
    /// The wind.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: `{"kind":"none"}`.
    pub wind: WindConfig,
    /// A time in which the GNSS receiver gives nothing.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub gnss_outage: Option<OutageConfig>,
    /// The same for the magnetometer.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub mag_outage: Option<OutageConfig>,
    /// The failures of IMUs, each written `[[source.imu_failure]]`.
    #[serde(default, deserialize_with = "imu_failure_sections")]
    /// Unit: none (dimensionless or a table). Default: `[]`.
    pub imu_failure: Vec<ImuFailureConfig>,
}

fn imu_failure_sections<'de, D: Deserializer<'de>>(sections: D) -> Result<Vec<ImuFailureConfig>, D::Error> {
    numbered_sections(sections, "source.imu_failure")
}

/// The kind of a flight's source.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum SimulatorKind {
    /// The simulator.
    Simulator,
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

/// The vehicle that flies.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VehicleConfig {
    /// Which one.
    /// Unit: none (dimensionless or a table). Default: required.
    pub kind: VehicleKind,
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

/// What holds the attitude.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ControllerConfig {
    /// Which controller.
    /// Unit: none (dimensionless or a table). Default: required.
    pub kind: ControllerKind,
}

/// The attitude controllers to choose from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ControllerKind {
    /// The geometric controller, which knows the inertia and has no integral.
    Geometric,
    /// A PID for each axis.
    Pid,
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

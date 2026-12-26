//! What a flight in the simulator does: the world that it is in, the autopilot's parts, and the legs or the mission to
//! fly.

use std::path::{Path, PathBuf};

use serde::{Deserialize, Deserializer};
use strapdown::HealthLimits;
use strapdown::uom::si::length;

use super::sections::{numbered_sections, part_section};
use super::sensors::SensorsSection;
use super::{
    ConfigError, Date, EstimatorConfig, EstimatorSection, ImuKey, MavlinkConfig, Output, SensorsConfig, read_flight,
};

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
///         date: Date { year: 2026, month: 6, day: 21 },
///         start: StartConfig {
///             latitude_deg: 45.0,
///             longitude_deg: 10.0,
///             height_m: 250.0,
///             course_deg: 0.0,
///             speed_m_s: None,
///         },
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
    pub source: SimulatorSource,
    /// The vehicle.
    pub vehicle: VehicleConfig,
    /// The sensors that the vehicle carries. `None` is the [standard ones](SensorsConfig::standard) of the vehicle.
    ///
    /// In a file, `[sensors]` describes them, or names a [file](SensorsConfig::read) that does: `file = "sensors.toml"`.
    /// That path is relative to the folder in which the program runs, and only [`read`](Self::read) follows it.
    pub sensors: Option<SensorsConfig>,
    /// The one estimator that the autopilot flies with. To compare it with others, replay the flight's log.
    ///
    /// In a file with `[sensors]`, what this leaves out about them is as they are: the noise of the IMU, the place of the
    /// antenna, and whether there is a barometer and a magnetometer.
    ///
    /// In a file, `late_measurements` is [`Rollback`](crate::config::LateMeasurements::Rollback) by default, because the
    /// fixes of every real receiver come late. In code, [`EstimatorConfig::new`] doesn't use them.
    pub estimator: EstimatorConfig,
    /// What [`estimator`](Self::estimator) says about every IMU, if the vehicle has several. For the rest, the estimator of
    /// each spare one is told of its own IMU in [`sensors`](Self::sensors).
    ///
    /// In a file, these are the keys that `[estimator]` has.
    pub for_every_imu: Vec<ImuKey>,
    /// The law that steers along a leg.
    pub guidance: GuidanceConfig,
    /// What holds the attitude.
    pub controller: ControllerConfig,
    /// The legs, in the order in which they are flown. A flight has legs or a mission, and not both.
    pub leg: Vec<LegConfig>,
    /// The mission to fly in place of legs, from the ground to the ground.
    pub mission: Option<MissionSource>,
    /// Lets a ground station plan the mission and command the vehicle, in place of legs or a mission file.
    pub mavlink: Option<MavlinkConfig>,
    /// How well the vehicle has to know where it is before it takes off. It isn't for legs, which begin in the air.
    pub arming: ArmingConfig,
    /// Where the results go.
    pub output: Output,
}

impl FlightConfig {
    /// Reads the config file at `path`, and the file of its sensors if it names one.
    ///
    /// # Errors
    ///
    /// Returns a [`ConfigError`] if a file cannot be read, is not TOML, lacks a key, has a key or a part that is not
    /// known, or is for a replay. [`run`](crate::fly::run) checks the values.
    pub fn read(path: &Path) -> Result<Self, ConfigError> {
        let file: FlightFile = read_flight(path)?;
        let sensors = match &file.sensors {
            None => None,
            Some(SensorsSection::Package(sensors)) => Some(sensors.clone()),
            Some(SensorsSection::File(path)) => Some(SensorsConfig::read(path)?),
        };
        Ok(file.with_sensors(sensors))
    }

    /// The sensors that the vehicle carries, also if the config doesn't say.
    pub fn sensors_on_board(&self) -> SensorsConfig {
        let starts_on_the_ground = self.mission.is_some() || self.mavlink.is_some();
        let standard = || SensorsConfig::standard(self.vehicle.kind, starts_on_the_ground);
        self.sensors.clone().unwrap_or_else(standard)
    }
}

/// A flight as its file has it, before the estimator is told of the sensors.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct FlightFile {
    source: SimulatorSource,
    vehicle: VehicleConfig,
    #[serde(default)]
    sensors: Option<SensorsSection>,
    estimator: EstimatorSection,
    guidance: GuidanceConfig,
    controller: ControllerConfig,
    #[serde(default, deserialize_with = "leg_sections")]
    leg: Vec<LegConfig>,
    #[serde(default)]
    mission: Option<MissionSource>,
    #[serde(default)]
    mavlink: Option<MavlinkConfig>,
    #[serde(default)]
    arming: ArmingConfig,
    output: Output,
}

impl FlightFile {
    fn with_sensors(self, sensors: Option<SensorsConfig>) -> FlightConfig {
        FlightConfig {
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
            output: self.output,
        }
    }
}

impl TryFrom<FlightFile> for FlightConfig {
    type Error = String;

    fn try_from(mut file: FlightFile) -> Result<Self, String> {
        match file.sensors.take() {
            None => Ok(file.with_sensors(None)),
            Some(SensorsSection::Package(sensors)) => Ok(file.with_sensors(Some(sensors))),
            Some(SensorsSection::File(path)) => Err(format!(
                "`[sensors]` names the file {}, which only `FlightConfig::read` reads",
                path.display()
            )),
        }
    }
}

/// How well a vehicle on the ground has to know where it is, by its own account, before it takes off.
///
/// The defaults are those of [`HealthLimits`], for a vehicle that is to stay and to land within 3 m. An ordinary receiver
/// is off by more than that for minutes on end. An estimator that is told so, with its `gnss_lasting_error_ned_m`,
/// states it, and then the vehicle only takes off if these numbers allow for it.
///
/// It also says how much noisier than stated the IMU may be.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ArmingConfig {
    /// The largest standard deviation of the position on the level, to the north and to the east together, in metres.
    pub position_m: f64,
    /// The largest standard deviation of the height, in metres.
    pub height_m: f64,
    /// How many times the noise that `[estimator]` states each IMU may have, while the vehicle stands. The estimator is
    /// told the noise that was measured then, if that is more. With 1, no noise is measured, and an IMU that
    /// is clearly noisier keeps the vehicle on the ground.
    pub most_imu_noise: f64,
}

impl Default for ArmingConfig {
    fn default() -> Self {
        let limits = HealthLimits::default();
        Self {
            position_m: limits.position.get::<length::meter>(),
            height_m: limits.height.get::<length::meter>(),
            most_imu_noise: 5.0,
        }
    }
}

/// Where a flight has its mission from.
#[derive(Clone, Debug, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MissionSource {
    /// The mission file, which [`MissionConfig`](super::MissionConfig) describes. The path is relative to the folder in
    /// which the program runs.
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
    pub kind: SimulatorKind,
    /// Which random numbers the sensors and the gusts get. The same config with the same seed gives the same flight, bit
    /// for bit.
    pub seed: u64,
    /// The day of the flight, for the [Earth's magnetic field](strapdown_cli::magnetic_field).
    pub date: Date,
    /// Where the flight starts, and how.
    pub start: StartConfig,
    /// The wind.
    #[serde(default)]
    pub wind: WindConfig,
    /// A time in which the GNSS receiver gives nothing.
    #[serde(default)]
    pub gnss_outage: Option<OutageConfig>,
    /// The same for the magnetometer.
    #[serde(default)]
    pub mag_outage: Option<OutageConfig>,
    /// The failures of IMUs, each written `[[source.imu_failure]]`.
    #[serde(default, deserialize_with = "imu_failure_sections")]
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
    pub latitude_deg: f64,
    /// The longitude, in degrees.
    pub longitude_deg: f64,
    /// The height above the ellipsoid, in metres. With a mission, it is that of the ground.
    pub height_m: f64,
    /// The course over the ground, in degrees clockwise from north. The nose of a multirotor points there too, and so
    /// does the launcher of a fixed-wing.
    pub course_deg: f64,
    /// The speed, in m/s: over the ground for a multirotor, and through the air for a fixed-wing. `None` is 0 for the
    /// first, and 25 for the second.
    ///
    /// With a mission, it is how fast a fixed-wing leaves its launcher, over the ground, and `None` is 24. A multirotor
    /// has none then.
    #[serde(default)]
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
        to_north_m_s: f64,
        /// How fast it moves to the east, in m/s.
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
        to_north_m_s: f64,
        /// How fast it moves to the east, in m/s.
        to_east_m_s: f64,
        /// The wind speed at 20 feet above the ground, in m/s, which sets how strong the gusts are. They are light at 7.7,
        /// moderate at 15.4 and severe at 23.2.
        speed_at_20_feet_m_s: f64,
        /// The height of the flight above the ground, in metres: up to 304.8, which is 1000 feet.
        height_above_ground_m: f64,
        /// How fast the vehicle flies through the air, in m/s. For a multirotor that hovers, that is the speed of the
        /// wind.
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
    pub begin_s: f64,
    /// How long it is, in seconds.
    pub duration_s: f64,
}

/// A failure of one IMU. The others go on as they were.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImuFailureConfig {
    /// Which IMU fails: 0 is the first of `[sensors]`, and 1 and 2 are the ones after it.
    #[serde(default)]
    pub imu: u8,
    /// What it does from then on.
    pub kind: ImuFailureKind,
    /// When it begins, in seconds from the start of the simulation, as in an [`OutageConfig`].
    pub begin_s: f64,
    /// How long it lasts, in seconds. `None` is to the end of the flight.
    #[serde(default)]
    pub duration_s: Option<f64>,
    /// How much its gyroscope is off, in rad/s forward, to the right and down. If it [drifts](ImuFailureKind::Drifts), that
    /// is after one second, and twice as much after two.
    #[serde(default)]
    pub gyro_rad_s: [f64; 3],
    /// The same for its accelerometer, in m/s^2.
    #[serde(default)]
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
        approach_angle_deg: Option<f64>,
        /// How soon the angle gets smaller, per metre. At a distance of 1 over this, it is half of the largest.
        #[serde(default)]
        gain_per_m: Option<f64>,
    },
    /// Aims at a point of the leg ahead of the vehicle.
    LineOfSight {
        /// How far ahead, in metres.
        #[serde(default)]
        lookahead_m: Option<f64>,
    },
    /// The same with an integral, which takes out a steady distance from the leg.
    IntegralLineOfSight {
        /// How far ahead, in metres.
        #[serde(default)]
        lookahead_m: Option<f64>,
        /// How quickly the integral grows, in m/s.
        #[serde(default)]
        integral_gain_m_s: Option<f64>,
    },
    /// Flies an arc to a point of the leg that is a fixed distance away.
    PurePursuit {
        /// How far away, in metres.
        #[serde(default)]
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
        north_m: f64,
        /// How far east the end is.
        east_m: f64,
        /// The height at the end.
        height_m: f64,
        /// The speed, in m/s.
        speed_m_s: f64,
    },
    /// Round a centre, from the point of the circle that is closest to the end of the last leg.
    Orbit {
        /// How far north the centre is.
        north_m: f64,
        /// How far east the centre is.
        east_m: f64,
        /// The height of the whole orbit.
        height_m: f64,
        /// The speed, in m/s.
        speed_m_s: f64,
        /// The distance from the centre, in metres.
        radius_m: f64,
        /// Which way round.
        direction: OrbitDirection,
        /// How often to go round. It need not be a whole number.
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

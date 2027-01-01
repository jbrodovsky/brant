//! A sensor package: which sensors a vehicle carries, how good they are and where they sit.
//!
//! The simulator gives the sensors these errors, and the estimator is told of them, so a package is described once. It is
//! the `[sensors]` of a flight, or a file of its own that many flights can name.

use std::path::{Path, PathBuf};

use serde::de::Error as _;
use serde::{Deserialize, Deserializer};
use strapdown::nalgebra::Vector3;
use strapdown::{AccelBiasWalk, GyroBiasWalk};
use strapdown_cli::config::{BlockRole, GnssErrorBlock};
use strapdown_cli::parts::ImuPart;
use strapdown_physics::{BaroErrors, GnssErrors, ImuErrors, ImuModel, MagErrors};

use super::sections::one_or_more_sections;
use super::{ConfigError, EstimatorConfig, TagsConfig, VehicleKind, parts};

/// The sensors that a vehicle carries. One that is `None` isn't there.
///
/// Some of them are inputs: they show how the vehicle moves, and move the estimate on from one moment to the next. These
/// are the [IMU](Self::imu) and [odometry](Self::odometry) from wheels or a camera, and a package needs one of them. The
/// others correct the estimate, or tell the autopilot something that the estimator doesn't use.
///
/// **The autopilot of a flight moves on with an IMU, so [`run`](crate::fly::run) refuses a package without one.** To
/// its estimator, the speeds of odometry are measurements like others. The robot of a [drive](crate::drive::run) uses both,
/// in any mix, and no sensor but these and the lidar.
///
/// Nothing else is required. A vehicle without a magnetometer or GNSS is told its heading or its place before it takes off.
///
/// In a file, a section without keys is a sensor with the defaults below. A `model` puts the numbers of a datasheet in
/// their place, and a number that is stated wins over both.
///
/// # Examples
///
/// ```
/// use brant_cli::config::{BaroConfig, BaroModel, GnssConfig, ImuConfig, SensorsConfig};
///
/// let file = r#"
///     [imu]
///     noise_scale = 3.0
///
///     [gnss]
///     lever_arm_m = [0.1, 0.0, -0.2]
///
///     [baro]
///     model = "bmp388"
/// "#;
/// let package = SensorsConfig {
///     imu: vec![ImuConfig { noise_scale: 3.0, ..ImuConfig::default() }],
///     gnss: Some(GnssConfig { lever_arm_m: [0.1, 0.0, -0.2], ..GnssConfig::default() }),
///     baro: Some(BaroConfig { model: Some(BaroModel::Bmp388), ..BaroConfig::default() }),
///     ..SensorsConfig::default()
/// };
/// assert_eq!(toml::from_str::<SensorsConfig>(file)?, package);
/// # Ok::<(), toml::de::Error>(())
/// ```
#[derive(Clone, Debug, Default, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SensorsConfig {
    /// The IMUs, which measure 250 times a second: up to three, each written `[[imu]]`. A single one can be written
    /// `[imu]` too.
    ///
    /// With several, a flight has an estimator for each, and [leaves](strapdown::RedundantIns) the one whose IMU fails.
    #[serde(deserialize_with = "imu_sections")]
    /// Unit: none (dimensionless or a table). Default: `[]`.
    pub imu: Vec<ImuConfig>,
    /// What shows how the vehicle moves over the ground: up to two, each written `[[odometry]]`.
    /// Unit: none (dimensionless or a table). Default: `[]`.
    pub odometry: Vec<OdometrySensorConfig>,
    /// The GNSS receiver. A drive can have one if it is at a place on the Earth.
    /// Unit: none (dimensionless or a table). Default: the type's `Default` value, listed in the generated reference.
    pub gnss: Option<GnssConfig>,
    /// The barometer.
    /// Unit: none (dimensionless or a table). Default: the type's `Default` value, listed in the generated reference.
    pub baro: Option<BaroConfig>,
    /// The magnetometer.
    /// Unit: none (dimensionless or a table). Default: the type's `Default` value, listed in the generated reference.
    pub mag: Option<MagConfig>,
    /// The airspeed sensor. The fixed-wing holds its speed with it, and the estimator uses it only if its `airspeed` says so.
    /// Unit: none (dimensionless or a table). Default: the type's `Default` value, listed in the generated reference.
    pub airspeed: Option<AirspeedConfig>,
    /// The range finder that looks down, for a landing. The estimator only uses it in a local frame.
    /// Unit: none (dimensionless or a table). Default: the type's `Default` value, listed in the generated reference.
    pub range: Option<RangeConfig>,
    /// The lidar that turns level, with which a robot maps rooms. A flight can't use one yet.
    /// Unit: none (dimensionless or a table). Default: the type's `Default` value, listed in the generated reference.
    pub lidar: Option<LidarSensorConfig>,
    /// A camera, AprilTags of known places, and optional images to locate in the tag map.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub tags: Option<TagsConfig>,
    /// The camera, whose pictures come beside the log, for whoever works on visual navigation. The estimator doesn't use it, and
    /// only a flight with a mission or a ground station can have one.
    /// Unit: none (dimensionless or a table). Default: the type's `Default` value, listed in the generated reference.
    pub camera: Option<CameraSensorConfig>,
}

impl SensorsConfig {
    /// Reads the package in the file at `path`. It can name a file of parts by its own `parts`, as a flight can.
    ///
    /// # Errors
    ///
    /// Returns a [`ConfigError`] if the file cannot be read, is not TOML, or has a key or a model that is not known.
    /// [`run`](crate::fly::run) checks the values.
    pub fn read(path: &Path) -> Result<Self, ConfigError> {
        parts::read_file(path)
    }

    /// What a vehicle carries if its flight doesn't say: an IMU, GNSS, a barometer and a magnetometer. A fixed-wing has an
    /// airspeed sensor too. A vehicle that starts on the ground has a range finder, which it needs to land well.
    pub fn standard(vehicle: VehicleKind, starts_on_the_ground: bool) -> Self {
        Self {
            imu: vec![ImuConfig::default()],
            odometry: Vec::new(),
            gnss: Some(GnssConfig::default()),
            baro: Some(BaroConfig::default()),
            mag: Some(MagConfig::default()),
            airspeed: (vehicle == VehicleKind::FixedWing).then(AirspeedConfig::default),
            range: starts_on_the_ground.then(RangeConfig::default),
            lidar: None,
            tags: None,
            camera: None,
        }
    }

    /// What the robot of a drive carries if its file doesn't say: encoders on its wheels, and a small lidar.
    pub fn standard_robot() -> Self {
        Self {
            odometry: vec![OdometrySensorConfig::new(OdometryKind::Wheels)],
            lidar: Some(LidarSensorConfig::default()),
            ..Self::default()
        }
    }

    /// What a boat carries if its trip doesn't say: an IMU, GNSS, a barometer and a magnetometer.
    pub fn afloat() -> Self {
        Self::standard(VehicleKind::Multirotor, false)
    }

    /// What a multirotor carries [without GNSS](super::LocalFrameConfig) if its flight doesn't say, beside what shows its position:
    /// an IMU, a barometer and a range finder.
    pub fn indoors() -> Self {
        Self {
            baro: Some(BaroConfig::default()),
            range: Some(RangeConfig::default()),
            ..Self::only_imu()
        }
    }

    /// The same for a boat, which needs no height: nothing but an IMU.
    pub fn only_imu() -> Self {
        Self {
            imu: vec![ImuConfig::default()],
            ..Self::default()
        }
    }

    /// How many GNSS receivers there are.
    pub(crate) fn receivers(&self) -> u8 {
        self.gnss.as_ref().map_or(0, |gnss| gnss.receivers)
    }

    /// Tells an estimator of these sensors, but for the keys that its section has: `is_stated` says whether it has one.
    /// If there are several IMUs, this is about the first.
    pub(super) fn describe_to(&self, estimator: &mut EstimatorConfig, is_stated: impl Fn(&str) -> bool) {
        if let Some(imu) = self.imu.first() {
            imu.describe_to(estimator, |key| is_stated(key.name()));
        }
        if let Some(gnss) = &self.gnss {
            if !is_stated("gnss_lever_arm_m") {
                estimator.gnss_lever_arm_m = gnss.lever_arm_m;
            }
            if let Some(block) = estimator
                .blocks
                .gnss_error
                .as_mut()
                .filter(|block| block.role != BlockRole::LeftOut)
            {
                gnss.describe_lasting_error_to(block);
            } else if !is_stated("gnss_lasting_error_ned_m") {
                estimator.gnss_lasting_error_ned_m = Some(gnss.lasting_position_error());
            }
        }
        if !is_stated("baro") {
            estimator.baro = self.baro.is_some();
        }
        if !is_stated("mag") {
            estimator.mag = self.mag.is_some();
        }
        if estimator.baro && !is_stated("baro_bias_walk_m_per_sqrt_h") {
            estimator.baro_bias_walk_m_per_sqrt_h = Some(BARO_BIAS_WALK);
        }
    }
}

/// How fast the bias of the simulated barometer wanders, in metres per square root of an hour: 500 Pa, or 42 m, with a time
/// constant of a day.
const BARO_BIAS_WALK: f64 = 12.0;

/// How fast the bias of the accelerometer wanders if nothing says so, in m/s^2 per square root of a second.
const ACCEL_BIAS_WALK: f64 = 1e-4;
/// The same for the gyroscope, in rad/s per square root of a second.
const GYRO_BIAS_WALK: f64 = 1e-6;
/// The usual deviation of the bias of a gyroscope when it is switched on, in rad/s.
pub(crate) const GYRO_BIAS: f64 = 1e-3;

/// An IMU: its noise, and how its biases wander. The biases with which it starts are those that a calibration leaves.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ImuConfig {
    /// Which one it is, for its noise. In a config file, its [name](ImuModel::name), or that of a part from the file that `parts`
    /// names.
    #[serde(deserialize_with = "parts::part")]
    /// Unit: none (dimensionless or a table). Default: `"bmi088"`.
    pub model: ImuPart,
    /// What the noise of the model is multiplied by, because the vehicle shakes it. 1 is an IMU on a table.
    /// Unit: none (dimensionless or a table). Default: `5.0`.
    pub noise_scale: f64,
    /// The noise of the accelerometer, in m/s^2 per square root of a hertz. `None` is that of the model, times
    /// [`noise_scale`](Self::noise_scale).
    /// Unit: m/s² per square root of Hz. Default: the type's `Default` value, listed in the generated reference.
    pub accel_noise_m_s2_per_sqrt_hz: Option<f64>,
    /// The noise of the gyroscope, in rad/s per square root of a hertz. `None` is that of the model, times
    /// [`noise_scale`](Self::noise_scale).
    /// Unit: rad/s per square root of Hz. Default: the type's `Default` value, listed in the generated reference.
    pub gyro_noise_rad_s_per_sqrt_hz: Option<f64>,
    /// The random walk of the accelerometer bias, in m/s^2 per square root of a second. `None` is that of a part of your own, if its
    /// file states one, and 0.0001 for any other.
    /// Unit: m/s² per square root of s. Default: `0.0001`, or what the file of your own part states.
    pub accel_bias_walk_m_s2_per_sqrt_s: Option<f64>,
    /// The random walk of the gyroscope bias, in rad/s per square root of a second. `None` is that of a part of your own, if its file
    /// states one, that of a grade such as `tactical` if it is less, and 0.000001 for any other.
    /// Unit: rad/s per square root of s. Default: `0.000001`, or what a better grade or the file of your own part states.
    pub gyro_bias_walk_rad_s_per_sqrt_s: Option<f64>,
    /// What the estimator of this IMU is told of it in place of what is true, `[sensors.imu.estimator]` in a flight. With several
    /// IMUs, each can have its own. It wins over what `[estimator]` says about all of them. A drive can't have it.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub estimator: Option<ToldImuConfig>,
}

/// What the estimator of an IMU is told of it. The keys are those of `[estimator]`, and what is `None` is as if this weren't there.
///
/// # Examples
///
/// A filter that takes a cheap IMU for a good one:
///
/// ```
/// use brant_cli::config::SensorsConfig;
///
/// let file = r#"
///     [imu]
///     model = "consumer"
///
///     [imu.estimator]
///     imu = "adis16495"
/// "#;
/// let package: SensorsConfig = toml::from_str(file)?;
/// let told = package.imu[0].estimator.unwrap().imu.unwrap();
/// assert_ne!(told, package.imu[0].model);
/// # Ok::<(), toml::de::Error>(())
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ToldImuConfig {
    /// Which one it is. Its noise is then that of the model, unless this section states that too.
    #[serde(deserialize_with = "parts::optional_part")]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub imu: Option<ImuPart>,
    /// What the noise of the model is multiplied by, because the vehicle shakes it.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub imu_noise_scale: Option<f64>,
    /// The noise of the accelerometer, in m/s^2 per square root of a hertz.
    /// Unit: m/s² per square root of Hz. Default: omitted; see the description for its effect.
    pub accel_noise_m_s2_per_sqrt_hz: Option<f64>,
    /// The noise of the gyroscope, in rad/s per square root of a hertz.
    /// Unit: rad/s per square root of Hz. Default: omitted; see the description for its effect.
    pub gyro_noise_rad_s_per_sqrt_hz: Option<f64>,
    /// The random walk of the accelerometer bias, in m/s^2 per square root of a second.
    /// Unit: m/s² per square root of s. Default: omitted; see the description for its effect.
    pub accel_bias_walk_m_s2_per_sqrt_s: Option<f64>,
    /// The random walk of the gyroscope bias, in rad/s per square root of a second.
    /// Unit: rad/s per square root of s. Default: omitted; see the description for its effect.
    pub gyro_bias_walk_rad_s_per_sqrt_s: Option<f64>,
}

impl ToldImuConfig {
    fn tell(&self, estimator: &mut EstimatorConfig) {
        if self.imu.is_some() {
            estimator.imu = self.imu;
            // What was told of the noise so far is of another IMU.
            estimator.accel_noise_m_s2_per_sqrt_hz = None;
            estimator.gyro_noise_rad_s_per_sqrt_hz = None;
        }
        for (told, stated) in [
            (&mut estimator.imu_noise_scale, self.imu_noise_scale),
            (
                &mut estimator.accel_noise_m_s2_per_sqrt_hz,
                self.accel_noise_m_s2_per_sqrt_hz,
            ),
            (
                &mut estimator.gyro_noise_rad_s_per_sqrt_hz,
                self.gyro_noise_rad_s_per_sqrt_hz,
            ),
            (
                &mut estimator.accel_bias_walk_m_s2_per_sqrt_s,
                self.accel_bias_walk_m_s2_per_sqrt_s,
            ),
            (
                &mut estimator.gyro_bias_walk_rad_s_per_sqrt_s,
                self.gyro_bias_walk_rad_s_per_sqrt_s,
            ),
        ] {
            *told = stated.or(*told);
        }
    }
}

impl Default for ImuConfig {
    fn default() -> Self {
        Self {
            model: ImuPart::Model(ImuModel::Bmi088),
            noise_scale: 5.0,
            accel_noise_m_s2_per_sqrt_hz: None,
            gyro_noise_rad_s_per_sqrt_hz: None,
            accel_bias_walk_m_s2_per_sqrt_s: None,
            gyro_bias_walk_rad_s_per_sqrt_s: None,
            estimator: None,
        }
    }
}

impl ImuConfig {
    /// The random walk of the accelerometer bias, in m/s^2 per square root of a second, also if the config doesn't say.
    pub fn accel_bias_walk(&self) -> f64 {
        let of_the_part =
            || self.stated_by_the_part("accel.bias_walk_ug_per_sqrt_s", |errors| errors.accel_bias_walk.si());
        self.accel_bias_walk_m_s2_per_sqrt_s
            .or_else(of_the_part)
            .unwrap_or(ACCEL_BIAS_WALK)
    }

    /// The same for the gyroscope, in rad/s per square root of a second.
    pub fn gyro_bias_walk(&self) -> f64 {
        let of_the_part =
            || self.stated_by_the_part("gyro.bias_walk_deg_h_per_sqrt_s", |errors| errors.gyro_bias_walk.si());
        self.gyro_bias_walk_rad_s_per_sqrt_s
            .or_else(of_the_part)
            .unwrap_or_else(|| self.of_a_grade(|errors| errors.gyro_bias_walk.si(), GYRO_BIAS_WALK))
    }

    /// How large the bias of the gyroscope can be when it is switched on, as a standard deviation in rad/s: that of a grade, or
    /// 0.001 if that is less.
    pub fn gyro_bias(&self) -> f64 {
        self.of_a_grade(|errors| errors.gyro_turn_on.value, GYRO_BIAS)
    }

    /// How large the bias can be at any time while the vehicle stands, in rad/s. With a grade, that is what it is when it is switched
    /// on, how it wanders, and what gravity does to it.
    pub(crate) fn gyro_bias_at_rest(&self) -> f64 {
        self.of_a_grade(|errors| errors.filter_noise().gyro_bias.value, GYRO_BIAS)
    }

    /// The `number` of a grade such as `tactical`, but no more than the `usual` one, which holds for any other IMU.
    fn of_a_grade(&self, number: impl Fn(&ImuErrors) -> f64, usual: f64) -> f64 {
        match &self.model {
            ImuPart::Model(model @ ImuModel::Typical(_)) => number(&model.errors()).min(usual),
            _ => usual,
        }
    }

    /// The number that the file of an own part has under `key`.
    fn stated_by_the_part(&self, key: &str, number: impl Fn(&ImuErrors) -> f64) -> Option<f64> {
        match &self.model {
            ImuPart::Own { errors, missing, .. } if !missing.lacks(key) => Some(number(errors)),
            _ => None,
        }
    }

    /// Tells an estimator of this IMU, but for the keys that it has. If it names an IMU itself, it has the noise of
    /// that one, on the same vehicle.
    fn describe_to(&self, estimator: &mut EstimatorConfig, is_stated: impl Fn(ImuKey) -> bool) {
        // Some models have a bias that wavers beside the walk. A filter knows only walks, so its walk has to cover both.
        let told = ImuErrors {
            accel_bias_walk: AccelBiasWalk::from_si(self.accel_bias_walk()),
            gyro_bias_walk: GyroBiasWalk::from_si(self.gyro_bias_walk()),
            ..self.model.errors()
        }
        .filter_noise();
        if !is_stated(ImuKey::Model) {
            estimator.imu = Some(self.model);
            if !is_stated(ImuKey::AccelNoise) {
                estimator.accel_noise_m_s2_per_sqrt_hz = self.accel_noise_m_s2_per_sqrt_hz;
            }
            if !is_stated(ImuKey::GyroNoise) {
                estimator.gyro_noise_rad_s_per_sqrt_hz = self.gyro_noise_rad_s_per_sqrt_hz;
            }
        }
        if !is_stated(ImuKey::NoiseScale) {
            estimator.imu_noise_scale = Some(self.noise_scale);
        }
        if !is_stated(ImuKey::AccelBiasWalk) {
            estimator.accel_bias_walk_m_s2_per_sqrt_s = Some(told.accel_bias_walk.si());
        }
        if !is_stated(ImuKey::GyroBiasWalk) {
            estimator.gyro_bias_walk_rad_s_per_sqrt_s = Some(told.gyro_bias_walk.si());
        }
    }
}

/// A key of `[estimator]` about the IMU.
///
/// If the vehicle has several, one that a file states holds for the estimators of all of them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ImuKey {
    /// `imu`: which one it is. Its noise is then that of the model, unless the file states that too.
    Model,
    /// `imu_noise_scale`.
    NoiseScale,
    /// `accel_noise_m_s2_per_sqrt_hz`.
    AccelNoise,
    /// `gyro_noise_rad_s_per_sqrt_hz`.
    GyroNoise,
    /// `accel_bias_walk_m_s2_per_sqrt_s`.
    AccelBiasWalk,
    /// `gyro_bias_walk_rad_s_per_sqrt_s`.
    GyroBiasWalk,
}

impl ImuKey {
    /// All of them.
    pub const ALL: [Self; 6] = [
        Self::Model,
        Self::NoiseScale,
        Self::AccelNoise,
        Self::GyroNoise,
        Self::AccelBiasWalk,
        Self::GyroBiasWalk,
    ];

    /// The key as a file has it.
    pub const fn name(self) -> &'static str {
        match self {
            Self::Model => "imu",
            Self::NoiseScale => "imu_noise_scale",
            Self::AccelNoise => "accel_noise_m_s2_per_sqrt_hz",
            Self::GyroNoise => "gyro_noise_rad_s_per_sqrt_hz",
            Self::AccelBiasWalk => "accel_bias_walk_m_s2_per_sqrt_s",
            Self::GyroBiasWalk => "gyro_bias_walk_rad_s_per_sqrt_s",
        }
    }
}

impl SensorsConfig {
    /// Tells an estimator what the section of the first IMU has for it.
    pub(super) fn tell_of_the_first(&self, estimator: &mut EstimatorConfig) {
        if let Some(own) = self.imu.first().and_then(|imu| imu.estimator) {
            own.tell(estimator);
        }
    }

    /// The settings for the estimator of each IMU, if `estimator` has those for that of the first one, but for what
    /// [this IMU's own section](ImuConfig::estimator) says.
    ///
    /// The estimators of the others are told of their own IMU, but for the keys in `for_every_imu`. The own section of each wins.
    pub(crate) fn estimators(&self, estimator: &EstimatorConfig, for_every_imu: &[ImuKey]) -> Vec<EstimatorConfig> {
        let of_spare = |imu: &ImuConfig| {
            let mut told = estimator.clone();
            imu.describe_to(&mut told, |key| for_every_imu.contains(&key));
            if let Some(own) = &imu.estimator {
                own.tell(&mut told);
            }
            told
        };
        let first = self.imu.first().map(|_| {
            let mut told = estimator.clone();
            self.tell_of_the_first(&mut told);
            told
        });
        first.into_iter().chain(self.imu.iter().skip(1).map(of_spare)).collect()
    }
}

fn imu_sections<'de, D: Deserializer<'de>>(sections: D) -> Result<Vec<ImuConfig>, D::Error> {
    one_or_more_sections(sections, "imu")
}

/// Something that shows how fast the vehicle moves over the ground, ahead and to the right, and how fast it turns.
///
/// Each number that is `None` is that of its [kind](Self::kind).
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OdometrySensorConfig {
    /// What it is.
    /// Unit: none (dimensionless or a table). Default: required.
    pub kind: OdometryKind,
    /// The standard deviation of the speed ahead, in m/s.
    #[serde(default)]
    /// Unit: m/s. Default: omitted; see the description for its effect.
    pub forward_m_s: Option<f64>,
    /// The standard deviation of the speed to the right, in m/s.
    #[serde(default)]
    /// Unit: m/s. Default: omitted; see the description for its effect.
    pub right_m_s: Option<f64>,
    /// The standard deviation of the turn rate, in rad/s.
    #[serde(default)]
    /// Unit: rad/s. Default: omitted; see the description for its effect.
    pub turn_rate_rad_s: Option<f64>,
    /// The standard deviation of the scale of both speeds, which stays the same for a whole run: 0.01 is one percent.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub speed_scale: Option<f64>,
    /// The same for the turn rate.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub turn_scale: Option<f64>,
    /// The time from one sample to the next, in seconds.
    #[serde(default)]
    /// Unit: seconds. Default: omitted; see the description for its effect.
    pub interval_s: Option<f64>,
    /// How long after it was measured a sample is available, in seconds.
    #[serde(default)]
    /// Unit: seconds. Default: omitted; see the description for its effect.
    pub delay_s: Option<f64>,
}

impl OdometrySensorConfig {
    /// Odometry of this `kind`, with its numbers.
    pub const fn new(kind: OdometryKind) -> Self {
        Self {
            kind,
            forward_m_s: None,
            right_m_s: None,
            turn_rate_rad_s: None,
            speed_scale: None,
            turn_scale: None,
            interval_s: None,
            delay_s: None,
        }
    }
}

/// Where odometry is from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum OdometryKind {
    /// The encoders of small wheels that don't slide, 50 times a second.
    Wheels,
    /// A camera, with an IMU of its own or without, 20 times a second and 40 ms late.
    Visual,
}

/// A GNSS receiver. Each number that is `None` is that of the [model](Self::model).
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct GnssConfig {
    /// Which one it is. `None` is a simple receiver: one fix a second, good to 1.5 m and 0.1 m/s along north and east, and
    /// to twice that down.
    /// Unit: none (dimensionless or a table). Default: the type's `Default` value, listed in the generated reference.
    #[serde(deserialize_with = "parts::optional_part")]
    pub model: Option<GnssModel>,
    /// The standard deviations of a fix's position to the north, to the east and down, in metres.
    /// Unit: metres. Default: the type's `Default` value, listed in the generated reference.
    pub position_ned_m: Option<[f64; 3]>,
    /// The standard deviations of its velocity, in m/s.
    /// Unit: m/s. Default: the type's `Default` value, listed in the generated reference.
    pub velocity_ned_m_s: Option<[f64; 3]>,
    /// Errors that last from one fix to the next. `None` is a receiver whose fixes only have new errors each time.
    /// Unit: none (dimensionless or a table). Default: the type's `Default` value, listed in the generated reference.
    pub lasting: Option<LastingErrorConfig>,
    /// The time from one fix to the next, in seconds.
    /// Unit: seconds. Default: the type's `Default` value, listed in the generated reference.
    pub interval_s: Option<f64>,
    /// How long the receiver calculates before a fix comes out, in seconds: 0.05 to 0.2 for a real one. What the
    /// estimator does about that is its `late_measurements`.
    /// Unit: seconds. Default: `0.0`.
    pub delay_s: f64,
    /// From the centre of mass to the antenna, in metres forward, to the right and down.
    /// Unit: metres. Default: `[0.0,0.0,-0.1]`.
    pub lever_arm_m: [f64; 3],
    /// How many such receivers the vehicle has, from 1 to 3, each with errors of its own. The estimator uses all of them, and its
    /// `scheme` says whether together or each by itself. In the log, the first one sends fixes, and the others send positions and
    /// velocities with the sources 1 and 2.
    /// Unit: receivers. Default: `1`.
    pub receivers: u8,
}

impl Default for GnssConfig {
    fn default() -> Self {
        Self {
            model: None,
            position_ned_m: None,
            velocity_ned_m_s: None,
            lasting: None,
            interval_s: None,
            delay_s: 0.0,
            lever_arm_m: [0.0, 0.0, -0.1],
            receivers: 1,
        }
    }
}

impl GnssConfig {
    /// The standard deviations of the errors that last. Without [`lasting`](Self::lasting), all errors are new in every fix.
    fn lasting_position_error(&self) -> [f64; 3] {
        self.lasting.map_or([0.0; 3], |lasting| lasting.position_ned_m)
    }

    /// Tells the states of an estimator for this error how large it is and how long it lasts, but for what the config says of
    /// them. They have one number for all three axes, so they get the root mean square.
    fn describe_lasting_error_to(&self, block: &mut GnssErrorBlock) {
        let Some(lasting) = &self.lasting else {
            return;
        };
        let deviation = Vector3::from(lasting.position_ned_m).norm() / 3_f64.sqrt();
        if deviation > 0.0 {
            block.deviation_m.get_or_insert(deviation);
            block.time_constant_s.get_or_insert(lasting.time_constant_s);
        }
    }
}

/// The part of a receiver's error that changes slowly, as from the ionosphere and from reflected signals.
///
/// It comes on top of the noise, and the fixes state both together. The estimator is told that this part lasts, unless its
/// `gnss_lasting_error_ned_m` says something else.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LastingErrorConfig {
    /// The standard deviations to the north, to the east and down, in metres.
    /// Unit: metres. Default: required.
    pub position_ned_m: [f64; 3],
    /// How long an error lasts, in seconds: after this time, all but 1/e of it is forgotten.
    /// Unit: seconds. Default: required.
    pub time_constant_s: f64,
}

/// The GNSS receivers to choose from. In a config file, a model is its part number in small letters, without dashes.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[non_exhaustive]
pub enum GnssModel {
    /// A u-blox ZED-F9P [with an RTK fix](strapdown_physics::GnssErrors::zed_f9p_rtk), 8 times a second. It is the best that
    /// this receiver does, and it needs a base station.
    #[serde(rename = "zedf9p-rtk")]
    ZedF9pRtk,
    /// One of your own. A config names it as it is called in the file that `parts` names.
    #[serde(skip)]
    Own(GnssErrors),
}

/// A barometer. Each number that is `None` is that of the [model](Self::model).
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct BaroConfig {
    /// Which one it is. `None` is one with a noise of 2 Pa, 25 times a second.
    /// Unit: none (dimensionless or a table). Default: the type's `Default` value, listed in the generated reference.
    #[serde(deserialize_with = "parts::optional_part")]
    pub model: Option<BaroModel>,
    /// The standard deviation of the noise, in pascals. 1 Pa is 8 cm.
    /// Unit: pascals. Default: the type's `Default` value, listed in the generated reference.
    pub noise_pa: Option<f64>,
    /// The time from one sample to the next, in seconds.
    /// Unit: seconds. Default: the type's `Default` value, listed in the generated reference.
    pub interval_s: Option<f64>,
}

/// The barometers to choose from.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "lowercase")]
#[non_exhaustive]
pub enum BaroModel {
    /// A [Bosch BMP388](strapdown_physics::BaroErrors::bmp388), 50 times a second.
    Bmp388,
    /// One of your own. A config names it as it is called in the file that `parts` names.
    #[serde(skip)]
    Own(BaroErrors),
}

/// A magnetometer. Each number that is `None` is that of the [model](Self::model).
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MagConfig {
    /// Which one it is. `None` is one with a noise of 0.5 microteslas, 10 times a second.
    /// Unit: none (dimensionless or a table). Default: the type's `Default` value, listed in the generated reference.
    #[serde(deserialize_with = "parts::optional_part")]
    pub model: Option<MagModel>,
    /// The standard deviation of the noise of each axis, in microteslas.
    /// Unit: microteslas. Default: the type's `Default` value, listed in the generated reference.
    pub noise_ut: Option<f64>,
    /// The time from one sample to the next, in seconds.
    /// Unit: seconds. Default: the type's `Default` value, listed in the generated reference.
    pub interval_s: Option<f64>,
}

/// The magnetometers to choose from.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "lowercase")]
#[non_exhaustive]
pub enum MagModel {
    /// A [PNI RM3100](strapdown_physics::MagErrors::rm3100), 100 times a second.
    Rm3100,
    /// One of your own. A config names it as it is called in the file that `parts` names.
    #[serde(skip)]
    Own(MagErrors),
}

/// An airspeed sensor, which measures the pressure of the air that comes from ahead.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct AirspeedConfig {
    /// The standard deviation of the noise, in pascals. At 25 m/s, 3 Pa are 0.1 m/s.
    /// Unit: pascals. Default: `3.0`.
    pub noise_pa: f64,
    /// The time from one sample to the next, in seconds.
    /// Unit: seconds. Default: `3.0`.
    pub interval_s: f64,
}

impl Default for AirspeedConfig {
    fn default() -> Self {
        Self {
            noise_pa: 3.0,
            interval_s: 0.02,
        }
    }
}

/// A range finder that looks down.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct RangeConfig {
    /// The standard deviation of the noise, in metres.
    /// Unit: metres. Default: `0.03`.
    pub noise_m: f64,
    /// From how far away it sees the ground, in metres.
    /// Unit: metres. Default: `40.0`.
    pub limit_m: f64,
    /// The time from one sample to the next, in seconds.
    /// Unit: seconds. Default: `0.03`.
    pub interval_s: f64,
}

impl Default for RangeConfig {
    fn default() -> Self {
        Self {
            noise_m: 0.03,
            limit_m: 40.0,
            interval_s: 0.02,
        }
    }
}

/// A camera that takes pictures of what stands around the vehicle, without distortion or blur.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CameraSensorConfig {
    /// How many pixels a picture has from the left to the right.
    /// Unit: pixels. Default: `640`.
    pub width_px: u32,
    /// How many it has from the top to the bottom.
    /// Unit: pixels. Default: `480`.
    pub height_px: u32,
    /// The angle between its left and its right side, in degrees.
    /// Unit: degrees. Default: `70.0`.
    pub field_of_view_deg: f64,
    /// How far down it looks, in degrees: 0 is ahead, and 90 straight down, with the front of the vehicle at the top.
    /// Unit: degrees. Default: `90.0`.
    pub tilt_down_deg: f64,
    /// Where it is on the vehicle: forward, right and down of the centre of mass, in metres.
    /// Unit: metres. Default: `[0.0, 0.0, 0.0]`.
    pub position_m: [f64; 3],
    /// The time from one picture to the next, in seconds.
    /// Unit: seconds. Default: `0.5`.
    pub interval_s: f64,
    /// The standard deviation of the noise of each pixel, in steps of the 256 that there are.
    /// Unit: none (dimensionless or a table). Default: `2.0`.
    pub noise: f64,
}

impl Default for CameraSensorConfig {
    fn default() -> Self {
        Self {
            width_px: 640,
            height_px: 480,
            field_of_view_deg: 70.0,
            tilt_down_deg: 90.0,
            position_m: [0.0; 3],
            interval_s: 0.5,
            noise: 2.0,
        }
    }
}

/// A lidar that turns level.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct LidarSensorConfig {
    /// Which one it is.
    /// Unit: none (dimensionless or a table). Default: `"small"`.
    pub model: LidarModel,
}

/// The lidars to choose from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
#[non_exhaustive]
pub enum LidarModel {
    /// The kind that small robots have: [`LidarConfig::small`](brant::world::LidarConfig::small).
    #[default]
    Small,
    /// About what an LD19 does: [`LidarConfig::ld19`](brant::world::LidarConfig::ld19).
    Ld19,
}

/// The `[sensors]` of a flight or a drive as they are written: a package, or the name of its file.
#[derive(Clone, Debug, PartialEq)]
pub(super) enum SensorsSection {
    Package(SensorsConfig),
    File(PathBuf),
}

impl SensorsSection {
    /// The package, from its file if the section names one.
    pub(super) fn read(self) -> Result<SensorsConfig, ConfigError> {
        match self {
            Self::Package(sensors) => Ok(sensors),
            Self::File(path) => SensorsConfig::read(&path),
        }
    }

    /// The package, if it is in the section itself. Or else the error names the `reader` that also reads its file.
    pub(super) fn inline(self, reader: &str) -> Result<SensorsConfig, String> {
        match self {
            Self::Package(sensors) => Ok(sensors),
            Self::File(path) => Err(format!(
                "`[sensors]` names the file {}, which only `{reader}` reads",
                path.display()
            )),
        }
    }
}

impl<'de> Deserialize<'de> for SensorsSection {
    fn deserialize<D: Deserializer<'de>>(section: D) -> Result<Self, D::Error> {
        let mut keys = toml::Table::deserialize(section)?;
        match keys.remove("file") {
            None => SensorsConfig::deserialize(keys)
                .map(Self::Package)
                .map_err(|error| D::Error::custom(format!("`[sensors]`: {}", error.to_string().trim_end()))),
            Some(toml::Value::String(file)) if keys.is_empty() => Ok(Self::File(file.into())),
            Some(toml::Value::String(_)) => Err(D::Error::custom(
                "`file` in `[sensors]` names the whole package, so nothing can stand beside it: change that file",
            )),
            Some(_) => Err(D::Error::custom("`file` in `[sensors]` must be a text in quotes")),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::{EstimatorKind, FlightConfig};
    use super::*;

    /// The settings of all estimators in a flight whose IMUs and `[estimator]` have these lines.
    fn settings(first: &str, spare: &str, estimator: &str) -> Vec<EstimatorConfig> {
        let example = include_str!("../../../../examples/three-imus.toml");
        let mut file: toml::Table = toml::from_str(example).unwrap();
        let sensors = format!("[[imu]]\n{first}\n[[imu]]\n{spare}\n[gnss]\n[baro]\n[mag]\n");
        file.insert("sensors".to_owned(), toml::from_str(&sensors).unwrap());
        let estimator = format!("kind = 'ekf'\n{estimator}");
        file.insert("estimator".to_owned(), toml::from_str(&estimator).unwrap());
        let config: FlightConfig = file.try_into().unwrap();
        (config.sensors.as_ref().unwrap()).estimators(&config.estimator, &config.for_every_imu)
    }

    #[test]
    fn the_estimator_knows_how_long_the_errors_of_the_receiver_last() {
        let told = |lasting: Option<LastingErrorConfig>, stated: bool| {
            let gnss = GnssConfig {
                lasting,
                ..GnssConfig::default()
            };
            let sensors = SensorsConfig {
                gnss: Some(gnss),
                ..SensorsConfig::default()
            };
            let mut estimator = EstimatorConfig::new(EstimatorKind::Ekf);
            sensors.describe_to(&mut estimator, |key| stated && key == "gnss_lasting_error_ned_m");
            estimator.gnss_lasting_error_ned_m
        };
        let lasting = LastingErrorConfig {
            position_ned_m: [1.0, 2.0, 3.0],
            time_constant_s: 300.0,
        };
        assert_eq!(told(None, false), Some([0.0; 3]));
        assert_eq!(told(Some(lasting), false), Some([1.0, 2.0, 3.0]));
        // The section has another opinion, which here is the one of the receiver itself.
        assert_eq!(told(Some(lasting), true), None);
    }

    /// An estimator with states for the lasting error is told of it there, and not a second time.
    #[test]
    fn the_states_for_the_lasting_error_get_its_numbers() {
        let sensors = "[gnss.lasting]\nposition_ned_m = [1.0, 2.0, 2.0]\ntime_constant_s = 200.0";
        let sensors: SensorsConfig = toml::from_str(sensors).unwrap();
        let told = |block: &str| {
            let mut estimator: EstimatorConfig =
                toml::from_str(&format!("kind = 'ekf'\n[blocks]\ngnss_error = {block}")).unwrap();
            sensors.describe_to(&mut estimator, |key| key == "blocks");
            estimator
        };
        let estimator = told("{}");
        let block = estimator.blocks.gnss_error.unwrap();
        assert!((block.deviation_m.unwrap() - 3_f64.sqrt()).abs() < 1e-12);
        assert_eq!(block.time_constant_s, Some(200.0));
        assert_eq!(estimator.gnss_lasting_error_ned_m, None);
        let estimator = told("{ deviation_m = 5.0 }");
        let block = estimator.blocks.gnss_error.unwrap();
        assert_eq!((block.deviation_m, block.time_constant_s), (Some(5.0), Some(200.0)));
        let estimator = told("{ role = 'left_out' }");
        assert_eq!(estimator.gnss_lasting_error_ned_m, Some([1.0, 2.0, 2.0]));
    }

    #[test]
    fn what_the_estimator_states_holds_for_every_imu_whatever_the_first_one_is() {
        for (key, of_sensor, stated, other) in [
            (ImuKey::Model, "model", "'bmi088'", "'icm42688p'"),
            (ImuKey::NoiseScale, "noise_scale", "5.0", "2.0"),
            (ImuKey::AccelNoise, ImuKey::AccelNoise.name(), "0.01", "0.02"),
            (ImuKey::GyroNoise, ImuKey::GyroNoise.name(), "0.001", "0.002"),
            (ImuKey::AccelBiasWalk, ImuKey::AccelBiasWalk.name(), "1e-3", "2e-3"),
            (ImuKey::GyroBiasWalk, ImuKey::GyroBiasWalk.name(), "1e-5", "2e-5"),
        ] {
            let same = format!("{of_sensor} = {stated}");
            let differs = format!("{of_sensor} = {other}");
            let estimator = format!("{} = {stated}", key.name());
            let expected = settings(&same, &same, &estimator);
            assert_eq!(expected[0], expected[1], "{key:?}");
            assert_eq!(settings(&same, &differs, &estimator), expected, "{key:?}");
            assert_eq!(settings(&differs, &same, &estimator), expected, "{key:?}");

            let [first, spare] = &settings(&same, &differs, "")[..] else {
                panic!("not two estimators");
            };
            assert_eq!(*first, settings(&same, &same, "")[0], "{key:?}");
            assert_eq!(*spare, settings(&differs, &same, "")[0], "{key:?}");
        }
    }
}

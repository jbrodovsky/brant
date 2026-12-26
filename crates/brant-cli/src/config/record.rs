//! What `brant record` reads: a GNSS receiver and an IMU on a Linux computer.

use std::path::{Path, PathBuf};

use serde::Deserialize;
use strapdown_physics::sensors::ImuModel;

use super::{ConfigError, EstimatorConfig, EstimatorKind, EstimatorSection, LATE_BY_DEFAULT, read_file};

/// The keys that say how the IMU measures. If a file has none of them, it is taken for a good one of its kind.
const NOISE_KEYS: [&str; 3] = ["imu", "accel_noise_m_s2_per_sqrt_hz", "gyro_noise_rad_s_per_sqrt_hz"];

/// The devices of a recording, and the estimator that navigates with them.
///
/// # Examples
///
/// ```
/// use brant_cli::config::{RecordConfig, SensorAxis};
///
/// let file = r#"
///     [gnss]
///     port = "/dev/serial/by-id/usb-u-blox-if00"
///
///     [imu]
///     bus = "/dev/spidev0.0"
///     x_axis = "forward"
///     y_axis = "left"
/// "#;
/// let config: RecordConfig = toml::from_str(file)?;
/// assert_eq!(config.gnss.baud_rate, None);
/// assert_eq!(config.imu.x_axis, SensorAxis::Forward);
/// assert_eq!(config.start, None);
/// # Ok::<(), toml::de::Error>(())
/// ```
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(from = "RecordFile")]
pub struct RecordConfig {
    /// The GNSS receiver.
    pub gnss: ReceiverConfig,
    /// The IMU.
    pub imu: ImuChipConfig,
    /// Which way the vehicle points at the start. `None` if nobody knows: the estimator then finds it once the vehicle moves.
    pub start: Option<StartHeadingConfig>,
    /// The filter that navigates while the recording runs.
    pub estimator: EstimatorConfig,
}

/// A [`RecordConfig`] as it is written.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RecordFile {
    gnss: ReceiverConfig,
    imu: ImuChipConfig,
    start: Option<StartHeadingConfig>,
    estimator: Option<EstimatorSection>,
}

impl From<RecordFile> for RecordConfig {
    fn from(file: RecordFile) -> Self {
        let estimator = file.estimator.map_or_else(default_estimator, |section| {
            let says_noise = NOISE_KEYS.iter().any(|key| section.is_stated(key));
            let mut config = section.for_flight(None);
            if !says_noise {
                config.imu = Some(ImuModel::Icm42688p);
            }
            config
        });
        Self {
            gnss: file.gnss,
            imu: file.imu,
            start: file.start,
            estimator,
        }
    }
}

const fn default_estimator() -> EstimatorConfig {
    let mut config = EstimatorConfig::new(EstimatorKind::Ekf);
    config.imu = Some(ImuModel::Icm42688p);
    config.late_measurements = LATE_BY_DEFAULT;
    config
}

impl RecordConfig {
    /// Reads the TOML file at `path`.
    ///
    /// # Errors
    ///
    /// Returns a [`ConfigError`] if the file can't be read, isn't TOML, lacks a key or has one that isn't known.
    pub fn read(path: &Path) -> Result<Self, ConfigError> {
        read_file(path)
    }
}

/// A GNSS receiver of u-blox, from the ninth generation on.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReceiverConfig {
    /// The device, such as one in `/dev/serial/by-id`.
    pub port: PathBuf,
    /// The bits per second of its serial port, as the receiver is set. `None` if it is connected with its own USB port.
    #[serde(default)]
    pub baud_rate: Option<u32>,
    /// The time from one fix to the next, in seconds.
    #[serde(default = "default_interval")]
    pub interval_s: f64,
    /// How long the receiver calculates before it sends a fix, in seconds.
    #[serde(default = "default_latency")]
    pub latency_s: f64,
}

const fn default_interval() -> f64 {
    0.2
}

const fn default_latency() -> f64 {
    0.05
}

/// An ICM-42688-P on an SPI bus.
#[derive(Clone, Debug, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImuChipConfig {
    /// The device, such as `/dev/spidev0.0`.
    pub bus: PathBuf,
    /// The bits per second on the bus. The chip takes 24 million at most.
    #[serde(default = "default_bus_speed")]
    pub bus_speed_hz: u32,
    /// How many samples it takes in a second: 500, 1000, 2000 or 4000.
    #[serde(default = "default_rate")]
    pub rate_hz: u32,
    /// Where the x-axis that is printed on the chip points.
    pub x_axis: SensorAxis,
    /// Where its y-axis points.
    pub y_axis: SensorAxis,
}

const fn default_bus_speed() -> u32 {
    8_000_000
}

const fn default_rate() -> u32 {
    1_000
}

/// A direction of the vehicle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum SensorAxis {
    /// To the front.
    Forward,
    /// To the back.
    Backward,
    /// To the right.
    Right,
    /// To the left.
    Left,
    /// Downwards.
    Down,
    /// Upwards.
    Up,
}

/// Which way the vehicle points while it stands at the start.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StartHeadingConfig {
    /// The heading in degrees, clockwise from north.
    pub heading_deg: f64,
    /// How far off that may be, as a standard deviation in degrees.
    pub heading_sigma_deg: f64,
}

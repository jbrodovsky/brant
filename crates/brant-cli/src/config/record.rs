//! Real sensors on a Linux computer: an IMU, and optionally a GNSS receiver and OptiTrack motion capture. They are used
//! under `[source] kind = "hardware"` and by [`record`](crate::record).

use std::net::Ipv4Addr;
use std::path::{Path, PathBuf};

use serde::Deserialize;

use super::{ConfigError, EstimatorConfig, EstimatorSection, read_file};

/// The devices of a recording, and the estimator that navigates with them.
///
/// **Only the IMU has to be there**, because it moves the estimate on from one moment to the next. The estimator has to know where it
/// starts, though. That is what [`start`](Self::start) states, or else what the receiver measures, or else what motion capture
/// does. If there is none of them, the measurements are logged and nothing navigates.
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
/// assert_eq!(config.gnss.and_then(|gnss| gnss.baud_rate), None);
/// assert_eq!(config.imu.x_axis, SensorAxis::Forward);
/// assert_eq!(config.start, None);
/// # Ok::<(), toml::de::Error>(())
/// ```
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(try_from = "RecordFile")]
pub struct RecordConfig {
    /// The GNSS receiver, if there is one.
    pub gnss: Option<ReceiverConfig>,
    /// The IMU.
    pub imu: ImuChipConfig,
    /// An optional OptiTrack camera system.
    pub mocap: Option<MocapConfig>,
    /// Where the vehicle stands at the start and which way it points, as far as somebody knows.
    pub start: Option<KnownStartConfig>,
    /// The filter that navigates while the recording runs.
    pub estimator: EstimatorConfig,
}

/// A [`RecordConfig`] as it is written.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RecordFile {
    gnss: Option<ReceiverConfig>,
    imu: ImuChipConfig,
    mocap: Option<MocapConfig>,
    start: Option<KnownStartConfig>,
    estimator: Option<EstimatorSection>,
}

impl TryFrom<RecordFile> for RecordConfig {
    type Error = String;

    fn try_from(file: RecordFile) -> Result<Self, String> {
        Ok(Self {
            gnss: file.gnss,
            imu: file.imu,
            mocap: file.mocap,
            start: file.start,
            estimator: EstimatorSection::for_hardware(file.estimator)?,
        })
    }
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
    /// Unit: path. Default: required.
    pub port: PathBuf,
    /// The bits per second of its serial port, as the receiver is set. `None` if it is connected with its own USB port.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub baud_rate: Option<u32>,
    /// The time from one fix to the next, in seconds.
    #[serde(default = "ReceiverConfig::default_interval_s")]
    /// Unit: seconds. Default: `0.2`.
    pub interval_s: f64,
    /// How long the receiver calculates before it sends a fix, in seconds.
    #[serde(default = "ReceiverConfig::default_latency_s")]
    /// Unit: seconds. Default: `0.05`.
    pub latency_s: f64,
}

impl ReceiverConfig {
    /// Default time from one fix to the next, in seconds.
    pub const fn default_interval_s() -> f64 {
        0.2
    }

    /// Default receiver processing latency, in seconds.
    pub const fn default_latency_s() -> f64 {
        0.05
    }
}

/// An ICM-42688-P on an SPI bus.
#[derive(Clone, Debug, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImuChipConfig {
    /// The device, such as `/dev/spidev0.0`.
    /// Unit: path. Default: required.
    pub bus: PathBuf,
    /// The bits per second on the bus. The chip takes 24 million at most.
    #[serde(default = "ImuChipConfig::default_bus_speed_hz")]
    /// Unit: Hz. Default: `8000000`.
    pub bus_speed_hz: u32,
    /// How many samples it takes in a second: 500, 1000, 2000 or 4000.
    #[serde(default = "ImuChipConfig::default_rate_hz")]
    /// Unit: Hz. Default: `1000`.
    pub rate_hz: u32,
    /// Where the x-axis that is printed on the chip points.
    /// Unit: none (dimensionless or a table). Default: required.
    pub x_axis: SensorAxis,
    /// Where its y-axis points.
    /// Unit: none (dimensionless or a table). Default: required.
    pub y_axis: SensorAxis,
}

impl ImuChipConfig {
    /// Default SPI bus clock frequency, in Hz.
    pub const fn default_bus_speed_hz() -> u32 {
        8_000_000
    }

    /// Default IMU sample rate, in Hz.
    pub const fn default_rate_hz() -> u32 {
        1_000
    }
}

/// OptiTrack motion capture over NatNet, with the origin and axes of the hall on Earth.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MocapConfig {
    /// The IPv4 address of this computer on the network connected to Motive.
    /// Unit: IPv4 address. Default: required.
    pub interface: Ipv4Addr,
    /// The IPv4 address of the computer that runs Motive.
    /// Unit: IPv4 address. Default: required.
    pub motive: Ipv4Addr,
    /// The UDP port on which Motive accepts commands.
    #[serde(default = "MocapConfig::default_motive_port")]
    /// Unit: none (dimensionless or a table). Default: `1510`.
    pub motive_port: u16,
    /// The Streaming ID of the vehicle's rigid body in Motive.
    /// Unit: none (dimensionless or a table). Default: required.
    pub rigid_body: i32,
    /// The latitude of the hall origin, north positive.
    /// Unit: degrees. Default: required.
    pub latitude_deg: f64,
    /// The longitude of the hall origin, east positive.
    /// Unit: degrees. Default: required.
    pub longitude_deg: f64,
    /// The height of the hall origin above the ellipsoid.
    /// Unit: metres. Default: required.
    pub height_m: f64,
    /// The heading of Motive's x-axis, clockwise from north.
    /// Unit: degrees. Default: required.
    pub x_axis_deg: f64,
    /// Which of Motive's axes points up.
    #[serde(default)]
    /// Unit: none (dimensionless or a table). Default: `"y"`.
    pub up: MocapUp,
    /// From the IMU to the rigid-body pivot, along forward, right and down.
    #[serde(default)]
    /// Unit: metres. Default: `[0.0, 0.0, 0.0]`.
    pub lever_arm_m: [f64; 3],
    /// The position standard deviation on each axis. A larger marker error reported by Motive takes precedence.
    #[serde(default = "MocapConfig::default_position_sigma_m")]
    /// Unit: metres. Default: `0.005`.
    pub position_sigma_m: f64,
    /// The heading standard deviation, including uncertainty in the rigid body's alignment.
    #[serde(default = "MocapConfig::default_heading_sigma_deg")]
    /// Unit: degrees. Default: `1.0`.
    pub heading_sigma_deg: f64,
}

impl MocapConfig {
    /// The usual Motive command port.
    pub const fn default_motive_port() -> u16 {
        1510
    }

    /// The default position standard deviation, in metres.
    pub const fn default_position_sigma_m() -> f64 {
        0.005
    }

    /// The default heading standard deviation, in degrees.
    pub const fn default_heading_sigma_deg() -> f64 {
        1.0
    }
}

/// Which axis points up in Motive's streaming settings.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum MocapUp {
    /// The y-axis, as in Motive's default.
    #[default]
    Y,
    /// The z-axis.
    Z,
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

/// What somebody knows of the vehicle while it stands at the start: its heading, its place, or both.
///
/// A place needs all of `latitude_deg`, `longitude_deg`, `height_m` and `position_sigma_m`, and a heading both of its keys.
/// What is stated here comes before what a sensor measures.
///
/// If the estimator fails and the vehicle may have moved or turned since, this no longer holds, and the next run starts from the sensors.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct KnownStartConfig {
    /// The heading, clockwise from north. `None` if nobody knows.
    /// Unit: degrees. Default: omitted; see the description for its effect.
    pub heading_deg: Option<f64>,
    /// How far off that may be, as a standard deviation.
    /// Unit: degrees. Default: omitted; required with `heading_deg`.
    pub heading_sigma_deg: Option<f64>,
    /// The latitude of the IMU, north positive.
    /// Unit: degrees. Default: omitted; the position is then measured.
    pub latitude_deg: Option<f64>,
    /// Its longitude, east positive.
    /// Unit: degrees. Default: omitted; required with `latitude_deg`.
    pub longitude_deg: Option<f64>,
    /// Its height above the ellipsoid.
    /// Unit: metres. Default: omitted; required with `latitude_deg`.
    pub height_m: Option<f64>,
    /// How far off the place may be along each axis, as a standard deviation.
    /// Unit: metres. Default: omitted; required with `latitude_deg`.
    pub position_sigma_m: Option<f64>,
}

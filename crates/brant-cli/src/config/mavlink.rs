//! How a flight can be watched and commanded from outside.

use std::path::PathBuf;

use serde::Deserialize;

use super::PaceControl;

/// Opens a flight, a trip or a drive to a ground station that speaks MAVLink, such as QGroundControl.
///
/// The vehicle then stands still until somebody sends it a mission and arms it, and the simulated time passes as
/// fast as the real one. So the same config doesn't give the same flight twice.
///
/// **MAVLink has no passwords.** Whoever can send to [`listen`](Self::listen) can command the vehicle. By default, that
/// is only this computer.
///
/// # Examples
///
/// ```
/// use brant_cli::config::MavlinkConfig;
///
/// let config: MavlinkConfig = toml::from_str(r#"address = "192.168.1.20:14550""#)?;
/// assert_eq!(config, MavlinkConfig { address: "192.168.1.20:14550".to_owned(), ..MavlinkConfig::default() });
/// # Ok::<(), toml::de::Error>(())
/// ```
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MavlinkConfig {
    /// Where the ground station listens, as a host and a UDP port. QGroundControl's port is 14550.
    /// Unit: none (dimensionless or a table). Default: `"127.0.0.1:14550"`.
    pub address: String,
    /// The address and the UDP port that the vehicle listens at. Whoever sends something there hears the vehicle too.
    /// Unit: none (dimensionless or a table). Default: `"127.0.0.1:14580"`.
    pub listen: String,
    /// The vehicle's system id.
    /// Unit: none (dimensionless or a table). Default: `1`.
    pub system_id: u8,
    /// How many seconds of the flight pass in one real second.
    /// Unit: none (dimensionless or a table). Default: `1.0`.
    pub speed: f64,
    /// How far mean sea level is above the ellipsoid, in metres. It only changes the heights that a ground station shows.
    /// Unit: metres. Default: `0.0`.
    pub geoid_height_m: f64,
    /// The radius of the circles that a fixed-wing flies where the mission names none, in metres.
    /// Unit: metres. Default: `120.0`.
    pub loiter_radius_m: f64,
    /// How `ODOMETRY` messages of another program, such as visual odometry, fit the vehicle. Without it, they are refused.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub odometry: Option<OdometryConfig>,
    /// A mission file whose fences and height limits hold for whatever the ground station wants. Its items aren't flown. Over MAVLink
    /// itself, no fence can be set. The path is relative to the folder in which the program runs.
    /// Unit: path. Default: omitted; see the description for its effect.
    pub fences: Option<PathBuf>,
    /// Pauses the vehicle's time, or changes its speed, while it runs. No file can say this: a program that starts a vehicle keeps a
    /// copy of it.
    #[serde(skip)]
    pub pace: PaceControl,
}

impl Default for MavlinkConfig {
    fn default() -> Self {
        Self {
            address: "127.0.0.1:14550".to_owned(),
            listen: "127.0.0.1:14580".to_owned(),
            system_id: 1,
            speed: 1.0,
            geoid_height_m: 0.0,
            loiter_radius_m: 120.0,
            odometry: None,
            fences: None,
            pace: PaceControl::default(),
        }
    }
}

impl MavlinkConfig {
    /// Whether another program can tell the vehicle where it is, by a config that has this section or none.
    pub(crate) fn gives_positions(mavlink: Option<&Self>) -> bool {
        mavlink.is_some_and(|mavlink| mavlink.odometry.is_some())
    }
}

/// How `ODOMETRY` messages of another program, such as visual odometry, fit the vehicle.
///
/// Messages in `LOCAL_NED` count from the origin: a place on the Earth, or that of the vehicle's own local frame. A program that
/// counts from where it was started sends `LOCAL_FRD`, or `LOCAL_FLU` if its z axis points up. Its frame is lined up with the
/// `[mavlink.odometry.start]` before the flight, and in flight with where the vehicle believes to be.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct OdometryConfig {
    /// The latitude of the origin, in degrees. A vehicle on the Earth needs all three, and one in a local frame has none of them.
    /// Unit: degrees. Default: omitted; see the description for its effect.
    pub latitude_deg: Option<f64>,
    /// The longitude of the origin, in degrees.
    /// Unit: degrees. Default: omitted; see the description for its effect.
    pub longitude_deg: Option<f64>,
    /// The height of the origin above the ellipsoid, in metres.
    /// Unit: metres. Default: omitted; see the description for its effect.
    pub height_m: Option<f64>,
    /// How far off a position is along each axis, as a standard deviation, if a message doesn't say it. Without either, no position
    /// is used.
    /// Unit: metres. Default: omitted; see the description for its effect.
    pub position_sigma_m: Option<f64>,
    /// The same for a velocity.
    /// Unit: metres per second. Default: omitted; see the description for its effect.
    pub velocity_sigma_m_s: Option<f64>,
    /// The same for the attitude, and so for the heading.
    /// Unit: degrees. Default: omitted; see the description for its effect.
    pub attitude_sigma_deg: Option<f64>,
    /// How far the position drifts, as a share of the way. It is added to whatever a message says. Visual odometry mostly drifts by
    /// 0.5 to 2 %.
    /// Unit: percent. Default: `0.0`.
    pub drift_percent: f64,
    /// Whether the program knows which way is down, as every one with an IMU does. State `false` for one that goes by a lidar alone: it
    /// counts from how its sensor leant at first. Roll and pitch are then lined up with those of the vehicle, too.
    /// Unit: none (dimensionless or a table). Default: `true`.
    pub gravity_aligned: bool,
    /// How much later than their times the poses were. Such as the time that a scan of the lidar takes, if the program sends the
    /// pose of its end with the time of its beginning.
    /// Unit: seconds. Default: `0.0`.
    pub later_s: f64,
    /// Where the vehicle is before its flight. Without it, a program that counts from its own start is lined up with where the
    /// vehicle believes to be, so it can't be the only one that knows.
    /// Unit: none (dimensionless or a table). Default: omitted; see the description for its effect.
    pub start: Option<OdometryStartConfig>,
    /// The sensor whose poses the program sends. By default, it sends those of the vehicle itself.
    /// Unit: none (dimensionless or a table). Default: see the table.
    pub sensor: OdometryMountingConfig,
}

impl Default for OdometryConfig {
    fn default() -> Self {
        Self {
            latitude_deg: None,
            longitude_deg: None,
            height_m: None,
            position_sigma_m: None,
            velocity_sigma_m_s: None,
            attitude_sigma_deg: None,
            drift_percent: 0.0,
            gravity_aligned: true,
            later_s: 0.0,
            start: None,
            sensor: OdometryMountingConfig::default(),
        }
    }
}

/// Where the vehicle is before its flight, from the origin of the `ODOMETRY` messages.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OdometryStartConfig {
    /// How far to the north.
    /// Unit: metres. Default: required.
    pub north_m: f64,
    /// How far to the east.
    /// Unit: metres. Default: required.
    pub east_m: f64,
    /// How high above the origin.
    /// Unit: metres. Default: `0.0`.
    #[serde(default)]
    pub up_m: f64,
    /// Where the nose points, clockwise from north.
    /// Unit: degrees. Default: required.
    pub heading_deg: f64,
}

/// Where the sensor is whose poses a program sends, and how its axes point. That is mostly the IMU in a camera, or the left lens.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct OdometryMountingConfig {
    /// How far it is ahead of the vehicle's reference point.
    /// Unit: metres. Default: `0.0`.
    pub forward_m: f64,
    /// How far to the right.
    /// Unit: metres. Default: `0.0`.
    pub right_m: f64,
    /// How far down.
    /// Unit: metres. Default: `0.0`.
    pub down_m: f64,
    /// Where its x axis points, seen from the vehicle. For a lens, that is mostly `"right"`.
    /// Unit: none (dimensionless or a table). Default: `"ahead"`.
    pub x_axis: AxisDirection,
    /// Where its z axis points. For a lens, that is mostly `"ahead"`.
    /// Unit: none (dimensionless or a table). Default: `"down"`.
    pub z_axis: AxisDirection,
    /// How the whole sensor is turned from there about the vehicle's long axis, with its right side down.
    /// Unit: degrees. Default: `0.0`.
    pub roll_deg: f64,
    /// How far up it is turned. A camera that looks down by 20 degrees has -20.
    /// Unit: degrees. Default: `0.0`.
    pub pitch_deg: f64,
    /// How far to the right it is turned.
    /// Unit: degrees. Default: `0.0`.
    pub heading_deg: f64,
}

impl Default for OdometryMountingConfig {
    fn default() -> Self {
        Self {
            forward_m: 0.0,
            right_m: 0.0,
            down_m: 0.0,
            x_axis: AxisDirection::Ahead,
            z_axis: AxisDirection::Down,
            roll_deg: 0.0,
            pitch_deg: 0.0,
            heading_deg: 0.0,
        }
    }
}

/// Where an axis of a sensor points, seen from the vehicle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum AxisDirection {
    /// Where the nose points.
    Ahead,
    /// Where the tail is.
    Back,
    /// To the right.
    Right,
    /// To the left.
    Left,
    /// Towards the sky, if the vehicle is level.
    Up,
    /// Towards the ground.
    Down,
}

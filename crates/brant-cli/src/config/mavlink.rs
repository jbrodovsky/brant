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
    /// Where the local frame of `ODOMETRY` messages has its origin, for a vehicle on the Earth. Without it, they are refused.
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

/// The place from which `ODOMETRY` messages count, to the north, to the east and down.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OdometryConfig {
    /// The latitude, in degrees.
    /// Unit: degrees. Default: required.
    pub latitude_deg: f64,
    /// The longitude, in degrees.
    /// Unit: degrees. Default: required.
    pub longitude_deg: f64,
    /// The height above the ellipsoid, in metres.
    /// Unit: metres. Default: required.
    pub height_m: f64,
}

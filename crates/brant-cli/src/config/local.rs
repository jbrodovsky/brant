//! Where a vehicle is that navigates without GNSS, in a frame that is nowhere on the Earth.

use super::OutageConfig;

/// A room or a harbour in place of the Earth, for a vehicle without GNSS.
///
/// A [`FlightConfig`](super::FlightConfig) and a [`SailConfig`](super::SailConfig) have this as `local_frame`. In their files, it is the
/// section [`[navigation]`](super::NavigationConfig) with `frame = "local"`. All positions are then
/// north, east and up of the origin of a frame that somebody has chosen, such as a corner of the room. "North" is where the first
/// axis of that frame points. The simulated world has no latitude, no Earth rate and no magnetic field either.
///
/// - The places of the mission are measured from where the vehicle is armed, as in every flight, but its fences from the origin.
/// - `[source.start]` and the date mean nothing, because they are of the Earth. They can be left out.
/// - `[sensors]` has neither GNSS nor a magnetometer nor an airspeed sensor, and only one IMU. A multirotor has a barometer and a
///   range finder if the config names no sensors, and a boat only its IMU.
/// - Of `[estimator]`, a multirotor uses the name and the noise of the IMU and the barometer, and a boat the name. Both have one
///   estimator without GNSS, so the kind stays `ekf`.
/// - Without `[arming]` and `[failsafe]`, the limits are those of the vehicle
///   [in a room](brant_flight::failsafe#in-a-room-or-a-harbour). Of `[arming]`, the `most_imu_noise` can't be set, because no vehicle measures the
///   noise of its IMU there.
/// - A flight has a mission file. Its vehicle is the multirotor.
///
/// # Examples
///
/// ```
/// use std::path::PathBuf;
///
/// use brant_cli::config::{LocalFrameConfig, LocalStartConfig, PoseSensorConfig, SailConfig};
///
/// let mut config = SailConfig::new(PathBuf::from("mission.toml"), PathBuf::from("target/sail"));
/// // Cameras on the shore find the boat 3 m north of a corner of the basin.
/// config.local_frame = Some(LocalFrameConfig {
///     start: LocalStartConfig { north_m: 3.0, ..LocalStartConfig::default() },
///     ..LocalFrameConfig::seen_by(PoseSensorConfig::motion_capture())
/// });
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LocalFrameConfig {
    /// Where the vehicle truly stands or floats before its mission.
    pub start: LocalStartConfig,
    /// Whether the autopilot is told that. If not, it finds its start with [`pose`](Self::pose), all but the height if that shows
    /// none.
    pub is_assigned: bool,
    /// What shows the position and the heading. `None` for a boat that goes by the odometry of its `[sensors]` alone.
    pub pose: Option<PoseSensorConfig>,
    /// A time in which that shows nothing.
    pub pose_outage: Option<OutageConfig>,
    /// The same for the barometer and the range finder together.
    pub height_outage: Option<OutageConfig>,
}

impl LocalFrameConfig {
    /// A vehicle at the origin that finds its start itself with `pose`.
    pub fn seen_by(pose: PoseSensorConfig) -> Self {
        Self {
            pose: Some(pose),
            ..Self::default()
        }
    }

    /// A vehicle that is told that it starts at `start`, and has nothing that shows its position yet.
    pub fn assigned(start: LocalStartConfig) -> Self {
        Self {
            start,
            is_assigned: true,
            ..Self::default()
        }
    }
}

/// Where a vehicle without GNSS starts, from the origin of its frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LocalStartConfig {
    /// How far to the north, in metres.
    pub north_m: f64,
    /// How far to the east, in metres.
    pub east_m: f64,
    /// How high the floor or the water is above the origin, in metres. The vehicle stands or floats on it.
    pub ground_m: f64,
    /// Where the nose points, in degrees clockwise from north.
    pub heading_deg: f64,
}

/// What shows the position and the heading of a vehicle in a room: motion capture, tags that a camera on board sees, or a lidar
/// and a map.
///
/// **Only what these find is simulated, with noise that is new in each fix.** There are no pictures and no scans. The errors of a
/// real source last longer than from one fix to the next.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PoseSensorConfig {
    /// The standard deviation of the position along each axis, in metres.
    pub position_m: f64,
    /// The standard deviation of the heading, in degrees.
    pub heading_deg: f64,
    /// Whether it shows the height too.
    pub shows_height: bool,
    /// The time from one fix to the next, in seconds.
    pub interval_s: f64,
    /// How late a fix comes, in seconds.
    pub delay_s: f64,
}

impl PoseSensorConfig {
    /// Cameras on the walls: good to 2 mm, 25 times a second.
    pub const fn motion_capture() -> Self {
        Self {
            position_m: 0.002,
            heading_deg: 0.3,
            shows_height: true,
            interval_s: 0.04,
            delay_s: 0.012,
        }
    }

    /// A camera on board that sees tags of known place: good to 3 cm, ten times a second.
    pub const fn tags() -> Self {
        Self {
            position_m: 0.03,
            heading_deg: 1.0,
            shows_height: true,
            interval_s: 0.1,
            delay_s: 0.05,
        }
    }

    /// A lidar that scans level, with a map: good to 3 cm, five times a second, and without a height.
    pub const fn flat_lidar() -> Self {
        Self {
            position_m: 0.03,
            heading_deg: 1.0,
            shows_height: false,
            interval_s: 0.2,
            delay_s: 0.105,
        }
    }
}

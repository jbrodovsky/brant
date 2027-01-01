//! How the robot of a drive plans its way, maps, finds itself and moves: the sections `[route]`, `[mapping]`, `[localization]` and
//! `[manoeuvres]` of a [`DriveFile`](super::DriveFile).

use serde::Deserialize;

/// How a robot plans its way on the map, and how it drives along it.
///
/// It is what a [`GuideConfig`](brant_route::GuideConfig) has, for a robot of the shape that it has here.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct DriveRouteConfig {
    /// How close the robot may come to walls and closed zones.
    /// Unit: metres. Default: `0.05`.
    pub clearance_m: f64,
    /// How much room to each side the robot prefers when it chooses a way. It goes through narrower places too, but takes a detour if
    /// that isn't much longer. `None` is 0.25 m, and 0.1 m while it sweeps the floor.
    /// Unit: metres. Default: omitted; see the description for its effect.
    pub margin_m: Option<f64>,
    /// How fast the robot drives at most.
    /// Unit: m/s. Default: `0.5`.
    pub speed_m_s: f64,
    /// How fast it turns at most. Its autopilot never lets it turn faster than 2 rad/s.
    /// Unit: rad/s. Default: `1.0`.
    pub turn_rate_rad_s: f64,
    /// How fast it gets faster.
    /// Unit: m/s². Default: `0.5`.
    pub acceleration_m_s2: f64,
    /// How fast it gets slower. It counts on this to stop in time, so take what it reaches on every floor.
    /// Unit: m/s². Default: `1.0`.
    pub braking_m_s2: f64,
    /// How fast its turning changes.
    /// Unit: rad/s². Default: `3.0`.
    pub turn_acceleration_rad_s2: f64,
    /// It has arrived when it is this near to a goal.
    /// Unit: metres. Default: `0.05`.
    pub nearness_m: f64,
    /// At a goal with a heading, such as before its dock, it turns until it points there to this angle.
    /// Unit: degrees. Default: `3.0`.
    pub alignment_deg: f64,
    /// How often it looks for a new way.
    /// Unit: seconds. Default: `0.5`.
    pub replan_s: f64,
    /// How long it tries without getting nearer to a goal before it gives that up.
    /// Unit: seconds. Default: `10.0`.
    pub patience_s: f64,
    /// How many speeds it tries in each step, evenly spread over what it can reach until the next scan. From 3 to 100. With many, each step takes
    /// longer. With few, the robot is slower, and may not get to its goal at all.
    /// Unit: none (dimensionless or a table). Default: `7`.
    pub speeds_tried: u32,
    /// How many turn rates it tries with each of these speeds. From 3 to 100.
    /// Unit: none (dimensionless or a table). Default: `21`.
    pub turns_tried: u32,
    /// How far ahead it follows each of them. The farther, the longer it takes to its goals: in the office, 3 s add about
    /// 6 s to each way.
    /// Unit: seconds. Default: `1.5`.
    pub look_ahead_s: f64,
    /// What the robot makes of ground of which its map says nothing.
    ///
    /// - `"closed"`: it never goes there. That is right in a building, whose rooms it has seen before it sets out.
    /// - `"open"`: it goes there, and around what its lidar sees on the way. That is right outdoors, where there is nothing around the
    ///   robot that a lidar could see. It then needs no `way` in the floor plan, and a goal may be far beyond the map. Nothing tells it of a
    ///   ditch or a slope: close such places with a `[[zone]]`.
    ///
    /// Unit: none (dimensionless or a table). Default: `"closed"`.
    pub unseen_ground: UnseenGround,
}

/// What a robot makes of ground that nobody has seen.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum UnseenGround {
    /// It never goes there.
    #[default]
    Closed,
    /// It goes there, and around what it sees on the way.
    Open,
}

impl Default for DriveRouteConfig {
    fn default() -> Self {
        Self {
            clearance_m: 0.05,
            margin_m: None,
            speed_m_s: 0.5,
            turn_rate_rad_s: 1.0,
            acceleration_m_s2: 0.5,
            braking_m_s2: 1.0,
            turn_acceleration_rad_s2: 3.0,
            nearness_m: 0.05,
            alignment_deg: 3.0,
            replan_s: 0.5,
            patience_s: 10.0,
            speeds_tried: 7,
            turns_tried: 21,
            look_ahead_s: 1.5,
            unseen_ground: UnseenGround::Closed,
        }
    }
}

/// How a robot makes a map with its lidar.
///
/// It is what a [`MapperConfig`](brant_map::MapperConfig) has. It also counts for the replay of a drive.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MappingConfig {
    /// The side of a cell of the map. A `map.yaml` that the robot already has keeps its own cells.
    /// Unit: metres. Default: `0.05`.
    pub cell_m: f64,
    /// How probable it is that something is in a cell if a beam ends in it and nothing else is known. More than 0.5.
    /// Unit: none (dimensionless or a table). Default: `0.7`.
    pub hit_probability: f64,
    /// How probable it is that something is in a cell if a beam goes through it and nothing else is known. Less than 0.5.
    /// Unit: none (dimensionless or a table). Default: `0.42`.
    pub miss_probability: f64,
    /// No cell counts as taken with more than this probability, or as free with more than this. The nearer to 1, the longer the map holds on to
    /// something that has gone.
    /// Unit: none (dimensionless or a table). Default: `0.97`.
    pub surest_probability: f64,
    /// How far the wheels or the camera are off after a metre, as a standard deviation. After four metres it is twice that. It counts where
    /// the walls don't show how the robot moves.
    /// Unit: metres. Default: `0.05`.
    pub drift_m: f64,
    /// How far their heading is off after a metre or a turn of one radian.
    /// Unit: degrees. Default: `1.5`.
    pub heading_drift_deg: f64,
    /// The robot looks for places where it was before, but not for those that it left less than this way ago.
    /// Unit: metres. Default: `10.0`.
    pub smallest_loop_m: f64,
    /// Each scan is compared with an older one until less than this part of its points is on the same walls. More than 0, and at most 1.
    /// Unit: none (dimensionless or a table). Default: `0.7`.
    pub smallest_overlap: f64,
}

impl Default for MappingConfig {
    fn default() -> Self {
        Self {
            cell_m: 0.05,
            hit_probability: 0.7,
            miss_probability: 0.42,
            surest_probability: 0.97,
            drift_m: 0.05,
            heading_drift_deg: 1.5,
            smallest_loop_m: 10.0,
            smallest_overlap: 0.7,
        }
    }
}

/// How a robot finds itself on a map that it has: the one of `[map]`, or its own once that stays as it is.
///
/// It is what a [`LocalizerConfig`](brant_map::LocalizerConfig) has.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct LocalizationConfig {
    /// How far the wheels or the camera are off after a metre, as a standard deviation. After four metres it is twice that.
    /// Unit: metres. Default: `0.05`.
    pub drift_m: f64,
    /// How far their heading is off after a metre or a turn of one radian.
    /// Unit: degrees. Default: `1.5`.
    pub heading_drift_deg: f64,
    /// How far the walls of the map may be off, as a standard deviation. No position is said to be better than this.
    /// Unit: metres. Default: `0.02`.
    pub map_error_m: f64,
    /// At least this part of what the lidar sees has to be on the walls of the map for the robot to find itself. More than 0, and at most 1. The
    /// more furniture isn't on the map, the lower this has to be. The lower it is, the more easily the robot takes a place for another.
    /// Unit: none (dimensionless or a table). Default: `0.5`.
    pub smallest_overlap: f64,
}

impl Default for LocalizationConfig {
    fn default() -> Self {
        Self {
            drift_m: 0.05,
            heading_drift_deg: 1.5,
            map_error_m: 0.02,
            smallest_overlap: 0.5,
        }
    }
}

/// How the autopilot of a robot drives a mission, and when it takes the robot to stand still.
///
/// It is what [`DifferentialRobotManoeuvres`](brant_flight::DifferentialRobotManoeuvres) has. The first three only count with `[mavlink]`: on the
/// way to a `[[goal]]`, `[route]` says how the robot drives.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ManoeuvresConfig {
    /// The speed along a line of a mission.
    /// Unit: m/s. Default: `0.5`.
    pub line_speed_m_s: f64,
    /// Near the end of a line, the robot is so slow that it would take this long at its speed to get there.
    /// Unit: seconds. Default: `1.0`.
    pub slowing_time_s: f64,
    /// It has arrived when it is closer to a place than this. Take at least four times what the position of the navigation usually jumps at a
    /// fix, or the robot turns round and round to get there.
    /// Unit: metres. Default: `0.1`.
    pub arrival_distance_m: f64,
    /// Slower than this, it counts as still. By a camera alone, the velocity of a robot that stands is off by up to 0.12 m/s.
    /// Unit: m/s. Default: `0.2`.
    pub still_speed_m_s: f64,
    /// For how long it has to be close to a place to have arrived, and still until it is disarmed.
    /// Unit: seconds. Default: `1.0`.
    pub still_time_s: f64,
    /// For how long it waits for its navigation to come back before it is disarmed.
    /// Unit: seconds. Default: `10.0`.
    pub waiting_time_s: f64,
}

impl Default for ManoeuvresConfig {
    fn default() -> Self {
        Self {
            line_speed_m_s: 0.5,
            slowing_time_s: 1.0,
            arrival_distance_m: 0.1,
            still_speed_m_s: 0.2,
            still_time_s: 1.0,
            waiting_time_s: 10.0,
        }
    }
}

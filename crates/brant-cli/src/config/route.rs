//! What `brant plan` plans a mission for: the vehicle, the goal, and what is in the way.

use std::path::Path;

use serde::{Deserialize, Deserializer};

use super::mission::fence_sections;
use super::sections::numbered_sections;
use super::{ConfigError, FenceConfig, VehicleConfig, read_file};

/// The settings of a plan: fly to a goal, loiter there, and come back.
///
/// All places are from the start, and so are all heights but that of the start itself.
///
/// # Examples
///
/// ```
/// use brant_cli::config::{RouteConfig, VehicleKind};
///
/// let file = r#"
///     clearance_m = 20
///     wind_m_s = 5
///
///     [vehicle]
///     kind = "multirotor"
///
///     [start]
///     height_above_ellipsoid_m = 250
///     take_off_height_m = 60
///
///     [goal]
///     north_m = 800
///     east_m = 300
///     height_m = 100
///     loiter_s = 60
///     loiter_radius_m = 200
///
///     [ground]
///     south_m = -500
///     west_m = -800
///     north_m = 1500
///     east_m = 1200
///
///     [[hill]]
///     north_m = 450
///     east_m = 150
///     height_m = 90
///     width_m = 400
///
///     [[fence]]
///     kind = "keep-out"
///     corners_m = [[300, 300], [500, 300], [500, 500], [300, 500]]
/// "#;
/// let config: RouteConfig = toml::from_str(file)?;
/// assert_eq!(config.vehicle.kind, VehicleKind::Multirotor);
/// assert_eq!((config.hill.len(), config.fence.len()), (1, 1));
/// # Ok::<(), toml::de::Error>(())
/// ```
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RouteConfig {
    /// How close the vehicle may come to the ground and to the border of a fence, in metres. This has to cover the errors
    /// of its navigation and of its height. The room that it needs to turn comes on top.
    /// Unit: metres. Default: required.
    pub clearance_m: f64,
    /// The most wind to expect, from anywhere, in m/s.
    /// Unit: m/s. Default: required.
    pub wind_m_s: f64,
    /// The vehicle that will fly the mission. Its speed is the one that it flies missions with.
    /// Unit: none (dimensionless or a table). Default: required.
    pub vehicle: VehicleConfig,
    /// Where the vehicle takes off and lands.
    /// Unit: none (dimensionless or a table). Default: required.
    pub start: RouteStartConfig,
    /// Where it is to go.
    /// Unit: none (dimensionless or a table). Default: required.
    pub goal: GoalConfig,
    /// The part of the world that the route may use. The ground there is as high as the start, but for the hills.
    /// Unit: none (dimensionless or a table). Default: required.
    pub ground: GroundConfig,
    /// The hills. There can be none.
    #[serde(default, deserialize_with = "hill_sections")]
    /// Unit: none (dimensionless or a table). Default: `[]`.
    pub hill: Vec<HillConfig>,
    /// Where the vehicle may be. There can be no fence. The mission gets them too.
    #[serde(default, deserialize_with = "fence_sections")]
    /// Unit: none (dimensionless or a table). Default: `[]`.
    pub fence: Vec<FenceConfig>,
}

impl RouteConfig {
    /// Reads the route file at `path`.
    ///
    /// # Errors
    ///
    /// Returns a [`ConfigError`] if the file cannot be read, is not TOML, lacks a key, or has a key or a part that is not
    /// known. [`plan_mission`](crate::plan::plan_mission) checks the values.
    pub fn read(path: &Path) -> Result<Self, ConfigError> {
        read_file(path)
    }
}

fn hill_sections<'de, D: Deserializer<'de>>(sections: D) -> Result<Vec<HillConfig>, D::Error> {
    numbered_sections(sections, "hill")
}

/// The place where a mission begins and ends.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RouteStartConfig {
    /// How high the start is above the ellipsoid, in metres. A vehicle can do less in thin air.
    /// Unit: metres. Default: required.
    pub height_above_ellipsoid_m: f64,
    /// How high the vehicle climbs before it flies to the first waypoint.
    /// Unit: metres. Default: required.
    pub take_off_height_m: f64,
}

/// The place to fly to.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GoalConfig {
    /// How far north it is.
    /// Unit: metres. Default: required.
    pub north_m: f64,
    /// How far east it is.
    /// Unit: metres. Default: required.
    pub east_m: f64,
    /// How high it is.
    /// Unit: metres. Default: required.
    pub height_m: f64,
    /// How long to stay there, in seconds.
    /// Unit: seconds. Default: required.
    pub loiter_s: f64,
    /// The radius of the circle that a fixed-wing flies there.
    /// Unit: metres. Default: required.
    pub loiter_radius_m: f64,
}

/// A rectangle of the world.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GroundConfig {
    /// How far north its southern edge is. It is below zero if the edge is to the south of the start.
    /// Unit: metres. Default: required.
    pub south_m: f64,
    /// How far east its western edge is.
    /// Unit: metres. Default: required.
    pub west_m: f64,
    /// How far north its northern edge is.
    /// Unit: metres. Default: required.
    pub north_m: f64,
    /// How far east its eastern edge is.
    /// Unit: metres. Default: required.
    pub east_m: f64,
}

/// A round hill.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HillConfig {
    /// How far north its top is.
    /// Unit: metres. Default: required.
    pub north_m: f64,
    /// How far east its top is.
    /// Unit: metres. Default: required.
    pub east_m: f64,
    /// How high its top is.
    /// Unit: metres. Default: required.
    pub height_m: f64,
    /// From one side of its foot to the other.
    /// Unit: metres. Default: required.
    pub width_m: f64,
}

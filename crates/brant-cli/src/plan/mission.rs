//! A whole mission along a planned route.

use std::io::Write as _;
use std::iter;
use std::path::Path;

use brant_flight::{MissionError, PathPoint, Place};
use strapdown::uom::si::f64::{Length, Velocity};
use strapdown::uom::si::length::{meter, millimeter};
use strapdown::uom::si::velocity::meter_per_second;

use super::{GroundError, GroundMap, Hill, RouteError, RouteRequest, abilities_at, plan_planar_route, plan_route};
use crate::config::{ConfigError, FenceError, ItemConfig, MissionConfig, RouteConfig, SailRouteConfig, geofences};
use crate::fly::mission_style;
use strapdown_cli::files::{FileError, Unfinished, io_error};

/// Why there is no mission.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum PlanError {
    /// The route file cannot be used.
    #[error(transparent)]
    Config(#[from] ConfigError),
    /// The start, the goal or the loiter can't be a part of a mission.
    #[error("take-off, goal, loiter, return, land: {0}")]
    Mission(#[from] MissionError),
    /// A fence can't be one.
    #[error(transparent)]
    Fence(#[from] FenceError),
    /// The ground or a hill can't be.
    #[error(transparent)]
    Ground(#[from] GroundError),
    /// There is no route.
    #[error(transparent)]
    Route(#[from] RouteError),
    /// The route has so many places that it isn't a mission any more.
    #[error("the route is too long: {0}")]
    TooLong(MissionError),
    /// The mission file could not be written.
    #[error(transparent)]
    File(#[from] FileError),
}

/// Plans a mission to the goal of `config` and back: take off, fly along a route around fences and hills, loiter at the
/// goal, return the same way and land. The mission gets the fences of `config` too.
///
/// [`plan_route`] finds the route. All that depends on the vehicle, such as its speed and the area that it needs to land,
/// comes from its autopilot.
///
/// # Errors
///
/// Returns a [`PlanError`] if a number of `config` can't be used, or if there is no route.
pub fn plan_mission(config: &RouteConfig) -> Result<MissionConfig, PlanError> {
    let loiter = ItemConfig::Loiter {
        seconds: config.goal.loiter_s,
        radius_m: config.goal.loiter_radius_m,
    };
    let with_waypoints = |waypoints: Vec<ItemConfig>| {
        let take_off = ItemConfig::TakeOff {
            height_m: config.start.take_off_height_m,
        };
        let way_back = [loiter, ItemConfig::Return {}, ItemConfig::Land {}];
        MissionConfig {
            item: iter::once(take_off).chain(waypoints).chain(way_back).collect(),
            fence: config.fence.clone(),
            heights: None,
        }
    };
    // This checks the numbers before anything is planned with them.
    let goal = ItemConfig::Waypoint {
        north_m: config.goal.north_m,
        east_m: config.goal.east_m,
        height_m: config.goal.height_m,
    };
    with_waypoints(vec![goal]).mission()?;

    let route = plan_route(&request(config)?)?;
    let start_height = meters(config.start.height_above_ellipsoid_m);
    // The first place is where the take-off ends.
    let waypoints = route.iter().skip(1).map(|place| waypoint(place, start_height));
    let mission = with_waypoints(waypoints.collect());
    mission.mission().map_err(PlanError::TooLong)?;
    Ok(mission)
}

/// Nominal height above the start used in planned boat mission items (the boat ignores heights, while
/// [`Mission`](brant_flight::Mission) requires a positive take-off height).
const BOAT_MISSION_HEIGHT_M: f64 = 10.0;
/// Nominal loiter radius used in planned boat mission items (a boat holds its place rather than circling).
const BOAT_LOITER_RADIUS_M: f64 = 10.0;
/// Margin added to a boat's clearance for turning at corners, in metres.
const BOAT_TURN_SWING_M: f64 = 2.0;

/// Plans a boat mission to the goal of `config` and back around keep-in and keep-out fences on flat water.
///
/// The mission casts off, follows waypoints around any fences, optionally holds place at the goal when `loiter_s` is
/// set, returns along the same waypoints, and moors. The mission gets the fences of `config` too.
///
/// # Errors
///
/// Returns a [`PlanError`] if a number of `config` can't be used, a fence is invalid, or there is no route.
pub fn plan_sail_mission(config: &SailRouteConfig) -> Result<MissionConfig, PlanError> {
    if !(config.clearance_m.is_finite() && config.clearance_m > 0.0) {
        return Err(RouteError::BadNumber("the clearance has to be a finite number above zero").into());
    }
    let with_waypoints = |waypoints: Vec<ItemConfig>| {
        let mut items = Vec::with_capacity(waypoints.len().saturating_add(4));
        items.push(ItemConfig::TakeOff {
            height_m: BOAT_MISSION_HEIGHT_M,
        });
        items.extend(waypoints);
        if let Some(seconds) = config.goal.loiter_s {
            items.push(ItemConfig::Loiter {
                seconds,
                radius_m: BOAT_LOITER_RADIUS_M,
            });
        }
        items.push(ItemConfig::Return {});
        items.push(ItemConfig::Land {});
        MissionConfig {
            item: items,
            fence: config.fence.clone(),
            heights: None,
        }
    };
    let goal_item = ItemConfig::Waypoint {
        north_m: config.goal.north_m,
        east_m: config.goal.east_m,
        height_m: BOAT_MISSION_HEIGHT_M,
    };
    with_waypoints(vec![goal_item]).mission()?;

    let fences = geofences(&config.fence)?;
    let clearance = meters(config.clearance_m);
    let swing = meters(BOAT_TURN_SWING_M);
    let water = water_map(config, clearance + swing)?;
    let height = clearance + meters(BOAT_MISSION_HEIGHT_M);
    let start = PathPoint {
        north: Length::default(),
        east: Length::default(),
        height,
    };
    let goal = PathPoint {
        north: meters(config.goal.north_m),
        east: meters(config.goal.east_m),
        height,
    };
    let route = plan_planar_route(&water, fences, start, goal, clearance, swing)?;
    let waypoints = route.iter().skip(1).map(|place| waypoint(place, clearance));
    let mission = with_waypoints(waypoints.collect());
    mission.mission().map_err(PlanError::TooLong)?;
    Ok(mission)
}

/// A flat map around the mooring, the goal and all fence corners, padded enough that the search can go round them.
fn water_map(config: &SailRouteConfig, room: Length) -> Result<GroundMap, GroundError> {
    let mut bounds = [
        0.0_f64.min(config.goal.north_m),
        0.0_f64.max(config.goal.north_m),
        0.0_f64.min(config.goal.east_m),
        0.0_f64.max(config.goal.east_m),
    ];
    for fence in &config.fence {
        for &[north, east] in &fence.corners_m {
            if north.is_finite() && east.is_finite() {
                bounds[0] = bounds[0].min(north);
                bounds[1] = bounds[1].max(north);
                bounds[2] = bounds[2].min(east);
                bounds[3] = bounds[3].max(east);
            }
        }
    }
    let span = (bounds[1] - bounds[0]).max(bounds[3] - bounds[2]).max(10.0);
    let pad = (room.get::<meter>() * 4.0).max(span * 0.5).max(50.0);
    let place = |north_m, east_m| Place {
        north: meters(north_m),
        east: meters(east_m),
    };
    GroundMap::with_hills(
        place(bounds[0] - pad, bounds[2] - pad),
        place(bounds[1] + pad, bounds[3] + pad),
        Length::default(),
        &[],
    )
}

/// Writes `mission` to a file at `path`, as TOML. An older file is replaced only once the new one is complete.
///
/// # Errors
///
/// Returns a [`PlanError::File`] if that doesn't work.
pub fn write_mission(mission: &MissionConfig, path: &Path) -> Result<(), PlanError> {
    let (unfinished, mut file) = Unfinished::create(path)?;
    write!(file, "{mission}").map_err(io_error(path))?;
    drop(file);
    unfinished.put_in_place()?;
    Ok(())
}

fn request(config: &RouteConfig) -> Result<RouteRequest, PlanError> {
    let RouteConfig { start, goal, .. } = config;
    let vehicle = config.vehicle.kind;
    let style = mission_style(vehicle);
    let start_height = meters(start.height_above_ellipsoid_m);
    let take_off_height = meters(start.take_off_height_m);
    let mut request = RouteRequest {
        vehicle,
        speed: style.speed,
        wind_speed: Velocity::new::<meter_per_second>(config.wind_m_s),
        ground: ground(config)?,
        fences: geofences(&config.fence)?,
        start: PathPoint {
            north: Length::default(),
            east: Length::default(),
            height: start_height + take_off_height,
        },
        goal: PathPoint {
            north: meters(goal.north_m),
            east: meters(goal.east_m),
            height: start_height + meters(goal.height_m),
        },
        clearance: meters(config.clearance_m),
        loiter_radius: if style.circles {
            meters(goal.loiter_radius_m)
        } else {
            Length::default()
        },
        landing_area: style.landing_area,
    };
    if style.circles {
        // It climbs straight ahead after its launch, whichever way that points.
        let abilities = abilities_at(&request, request.start.height)?;
        let climb_out = take_off_height * (abilities.fastest_ground_speed / abilities.climb_rate);
        request.landing_area = request.landing_area.max(climb_out);
    }
    Ok(request)
}

fn ground(config: &RouteConfig) -> Result<GroundMap, GroundError> {
    let ground = config.ground;
    let place = |north_m, east_m| Place {
        north: meters(north_m),
        east: meters(east_m),
    };
    let hills = config.hill.iter().map(|hill| Hill {
        top: place(hill.north_m, hill.east_m),
        height: meters(hill.height_m),
        width: meters(hill.width_m),
    });
    GroundMap::with_hills(
        place(ground.south_m, ground.west_m),
        place(ground.north_m, ground.east_m),
        meters(config.start.height_above_ellipsoid_m),
        &hills.collect::<Vec<_>>(),
    )
}

/// The item that leads to `place`, for a start at this height. Nobody needs to know it better than to a millimetre.
fn waypoint(place: &PathPoint, start_height: Length) -> ItemConfig {
    let rounded = |way: Length| way.get::<millimeter>().round() / 1e3;
    ItemConfig::Waypoint {
        north_m: rounded(place.north),
        east_m: rounded(place.east),
        height_m: rounded(place.height - start_height),
    }
}

fn meters(number: f64) -> Length {
    Length::new::<meter>(number)
}

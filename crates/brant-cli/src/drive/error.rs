//! What can go wrong with a drive.

use std::path::PathBuf;

use brant_flight::{ControlFault, Refusal};
use brant_map::MapError;
use brant_route::RouteError;
use brant_world::WorldError;
use strapdown::NavError;
use strapdown::nalgebra::Vector2;
use strapdown_cli::files::FileError;
use strapdown_cli::log::LogError;

use crate::extension::Cause;
use crate::fly::{BadEnd, FlightError};
use crate::participation::Failed;

/// Why a robot can't drive, or its results can't be written.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum DriveError {
    /// Nobody knows how to steer the robot while it maps.
    #[error("the floor plan has no `way`: the places, [north, east], that show a robot all of it")]
    NoWay,
    /// The signals of the control loops can't be written like this.
    #[error("[signals]: {0}")]
    Signals(&'static str),
    /// There is nowhere to go.
    #[error(
        "no goal is given: name one with `--to`, or with `[[goal]]` in the config file. Or have it sweep the floor with `[cover]`, or dock with `[dock]`"
    )]
    NoGoal,
    /// A goal is no place.
    #[error("goal number {number} is {},{}: `north_m` and `east_m` have to be finite", goal.x, goal.y)]
    GoalNotFinite {
        /// Which one it is, counted from 1.
        number: usize,
        /// The goal, north and east in metres.
        goal: Vector2<f64>,
    },
    /// A zone can't be used.
    #[error("zone number {number}: {source}")]
    Zone {
        /// Which one it is, counted from 1.
        number: usize,
        /// Why not.
        source: NavError,
    },
    /// A lane can't be used.
    #[error("lane number {number}: {source}")]
    Lane {
        /// Which one it is, counted from 1.
        number: usize,
        /// Why not.
        source: NavError,
    },
    /// The robot can't bring its tool over the floor.
    #[error("[cover]: {0}")]
    Cover(RouteError),
    /// The part of the floor to cover is none. Nothing has driven.
    #[error("[cover]: {0}")]
    CoverArea(NavError),
    /// Rows go over the whole floor, and not along lanes.
    #[error("[cover]: there is a `[[lane]]` too, and a robot that covers the whole floor can't keep to it")]
    CoverAndLanes,
    /// The robot can't go onto its dock.
    #[error("[dock]: {0}")]
    Dock(RouteError),
    /// The dock has no shape that a robot can go by, or it is nowhere. Nothing has driven.
    #[error("[dock]: {0}")]
    DockShape(NavError),
    /// The robot can't go to a goal.
    #[error("can't go to {},{}: {source}", goal.x, goal.y)]
    Goal {
        /// The goal, north and east in metres.
        goal: Vector2<f64>,
        /// Why not.
        source: RouteError,
    },
    /// A sensor that the config describes can't be used, or one is missing. Nothing has driven.
    #[error("{section}: {problem}")]
    Sensor {
        /// The section of the config, as it is written there.
        section: String,
        /// Which key, and why.
        problem: String,
    },
    /// The frame, its place on the Earth or the start in it can't be used. Nothing has driven.
    #[error("{section}: {problem}")]
    Navigation {
        /// The section of the config, as it is written there.
        section: String,
        /// Which key, and why.
        problem: String,
    },
    /// The ground station can't be spoken to as the config says. Nothing has driven.
    #[error(transparent)]
    GroundStation(Box<FlightError>),
    /// A program for a ground station has goals, too.
    #[error("[mavlink]: there are goals too, and a drive has one or the other")]
    GoalsAndGroundStation,
    /// A program for a ground station has zones, which only count on the way to a goal.
    #[error(
        "[mavlink]: there is a `[[zone]]` too, and it only counts on the way to a goal. Name a mission file with a `[[fence]]` as \
         `fences` in `[mavlink]`"
    )]
    ZonesAndGroundStation,
    /// A program for a ground station has lanes, which only count on the way to a goal.
    #[error("[mavlink]: there is a `[[lane]]` too, and it only counts on the way to a goal")]
    LanesAndGroundStation,
    /// A program for a ground station has a tool for the floor, which only the robot's own drive uses.
    #[error("[mavlink]: there is a `[cover]` too, and a drive has one or the other")]
    CoverAndGroundStation,
    /// A program for a ground station has a dock, which only the robot's own drive goes to.
    #[error("[mavlink]: there is a `[dock]` too, and a drive has one or the other")]
    DockAndGroundStation,
    /// There is a `[route]` for the way to goals that a ground station leaves no room for.
    #[error("[mavlink]: there is a `[route]` too, and it only counts on the way to a goal")]
    RouteAndGroundStation,
    /// The line between the robot and what speaks to the ground station fails.
    #[error("the line to the ground station: {0}")]
    Line(Box<BadEnd>),
    /// Where the robot starts on its map can't be used. Nothing has driven.
    #[error("[map]: {0}")]
    Start(String),
    /// The extension can't use its table in the config. Nothing has driven.
    #[error("[{name}]: {cause}")]
    ExtensionSetting {
        /// The name of the extension, which is that of its table.
        name: &'static str,
        /// Which key, and why.
        cause: Cause,
    },
    /// The extension that took part in the drive can't go on.
    #[error("the extension `{name}` failed: {cause}")]
    Extension {
        /// The name of the extension.
        name: &'static str,
        /// What it said.
        cause: Cause,
    },
    /// A setting of the output can't be used.
    #[error("[output]: {0}")]
    Output(&'static str),
    /// A simulated drive was asked for with a recording source.
    #[error("[source]: a simulated drive needs `kind = \"simulator\"`")]
    NotSimulated,
    /// A drive replay was asked for with a simulator source.
    #[error("[source]: a drive replay needs `kind = \"recording\"`")]
    NotRecording,
    /// The replay output would overwrite the input log.
    #[error("{}: this is the input log itself, so no replay is written there", .0.display())]
    SameFile(PathBuf),
    /// The log to replay has no start state.
    #[error("{}: the log has no start state", .0.display())]
    NoStart(PathBuf),
    /// The log to replay has no lidar scans.
    #[error("{}: the log has no lidar scans on `/extra/scan`", .0.display())]
    NoScans(PathBuf),
    /// A `/extra/scan` record could not be decoded.
    #[error("{}: cannot read a scan on `/extra/scan`: {cause}", path.display())]
    ScanDecode {
        /// The log file.
        path: PathBuf,
        /// What JSON decoding said.
        cause: serde_json::Error,
    },
    /// Something went wrong with a file or a folder.
    #[error(transparent)]
    File(#[from] FileError),
    /// The log can't be written.
    #[error(transparent)]
    Log(#[from] LogError),
    /// The floor plan can't be read.
    #[error(transparent)]
    World(#[from] WorldError),
    /// The map can't be made or written.
    #[error(transparent)]
    Map(#[from] MapError),
    /// The robot can't be guided.
    #[error(transparent)]
    Route(#[from] RouteError),
    /// The collision guard or the autopilot can't use a setting.
    #[error("control: {0}")]
    Control(#[from] ControlFault),
    /// The autopilot refuses to set out.
    #[error("autopilot: {0}")]
    Autopilot(#[from] Refusal),
    /// A number can't be used, or the simulation fails.
    #[error(transparent)]
    Number(#[from] NavError),
}

impl From<Failed> for DriveError {
    fn from(Failed { name, cause }: Failed) -> Self {
        Self::Extension { name, cause }
    }
}

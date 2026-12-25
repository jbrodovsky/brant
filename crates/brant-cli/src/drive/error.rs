//! What can go wrong with a drive.

use std::io;
use std::path::PathBuf;

use brant_map::MapError;
use brant_route::RouteError;
use brant_world::WorldError;
use strapdown::NavError;
use strapdown::nalgebra::Vector2;

/// Why a robot can't drive, or its results can't be written.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum DriveError {
    /// Nobody knows how to steer the robot while it maps.
    #[error("the floor plan has no `way`: the places, [north, east], that show a robot all of it")]
    NoWay,
    /// There is nowhere to go.
    #[error("no goal is given")]
    NoGoal,
    /// The robot can't go to a goal.
    #[error("can't go to {},{}: {source}", goal.x, goal.y)]
    Goal {
        /// The goal, north and east in metres.
        goal: Vector2<f64>,
        /// Why not.
        source: RouteError,
    },
    /// A result can't be written.
    #[error("can't write {path}: {source}")]
    Write {
        /// The file or folder.
        path: PathBuf,
        /// Why not.
        source: io::Error,
    },
    /// The floor plan can't be read.
    #[error(transparent)]
    World(#[from] WorldError),
    /// The map can't be made or written.
    #[error(transparent)]
    Map(#[from] MapError),
    /// The robot can't be guided.
    #[error(transparent)]
    Route(#[from] RouteError),
    /// A number can't be used, or the simulation fails.
    #[error(transparent)]
    Number(#[from] NavError),
}

//! Brings a robot to a place on a map, for robots with a 2D lidar that drive indoors.
//!
//! A [`Guide`] looks at each scan, and says how fast the robot should drive and turn. It takes the fastest way that leaves enough
//! room to the walls, drives around things that aren't on the map, and says so if it can't get there. A [`Job`] sends it to many
//! places, and tries to get it unstuck. A [`Zone`] or another [`Layer`] keeps it out of places, or slows it down there. On a [`Lane`], it keeps to its side.
//! [`Coverage`] finds the stops that bring it over a whole floor, and [`Docking`] brings it onto a dock.
//!
//! For a car, which can't turn on the spot, a [`CarPlanner`] finds a path as plain data.
//!
//! Like [`brant_map`], this crate allocates and is for a Linux computer. The world is flat, and all positions are north and east on
//! the map.

mod car;
mod cover;
mod dock;
mod driver;
mod error;
mod ground;
mod guide;
mod job;
mod lane;
mod layer;
mod shape;
mod ways;

pub use brant_map;
pub use brant_map::strapdown;
pub use car::{CarConfig, CarPath, CarPlanner, Curve, Leg};
pub use cover::Coverage;
pub use dock::{DockConfig, DockProgress, DockShape, DockWay, Docking};
pub use driver::Speeds;
pub use error::RouteError;
pub use guide::{Guide, GuideConfig, Progress, Reason, Unseen};
pub use job::{Attempt, Job, JobProgress, Stop};
pub use lane::{Lane, Traffic};
pub use layer::{Layer, Rule, Zone};
pub use orientate;
pub use shape::RobotShape;

/// The README, so that its examples are compiled with the documentation tests.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct Readme;

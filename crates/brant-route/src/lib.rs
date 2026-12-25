//! Brings a robot to a place on a map, for robots with a 2D lidar that drive indoors.
//!
//! A [`Guide`] looks at each scan, and says how fast the robot should drive and turn. It takes the fastest way that leaves enough
//! room to the walls, drives around things that aren't on the map, and says so if it can't get there.
//!
//! Like [`brant_map`], this crate allocates and is for a Linux computer. The world is flat, and all positions are north and east on
//! the map.

mod driver;
mod error;
mod ground;
mod guide;
mod ways;

pub use brant_map;
pub use brant_map::strapdown;
pub use driver::Speeds;
pub use error::RouteError;
pub use guide::{Guide, GuideConfig, Progress, Reason};

/// The README, so that its examples are compiled with the documentation tests.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct Readme;

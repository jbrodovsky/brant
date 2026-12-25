//! Maps from the scans of a 2D lidar, for robots that drive indoors.
//!
//! A [`LaserScan`] is one turn of the lidar, as a driver or a simulator hands it over. [`ScanPoints`] makes points of it and takes
//! out how the robot moved during it. An [`OccupancyGrid`] puts such scans together: which places are free, which are taken,
//! and which nobody has seen.
//!
//! Maps grow with the building, so this crate allocates, and is for a Linux computer. It needs no autopilot, and an autopilot
//! needs nothing from it but plain numbers. If this computer stops, the vehicle goes on without it.
//!
//! The world is flat, and all positions are north and east of a point of your choice.

mod error;
mod grid;
mod image;
mod place;
mod points;
mod scan;

pub use error::MapError;
pub use grid::{Cell, GridConfig, OccupancyGrid};
pub use points::ScanPoints;
pub use scan::{Beam, LaserScan};
pub use strapdown;

/// The README, so that its examples are compiled with the documentation tests.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct Readme;

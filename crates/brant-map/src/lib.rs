//! Maps from the scans of a 2D lidar, for robots that drive indoors.
//!
//! A [`LaserScan`] is one turn of the lidar, as a driver or a simulator hands it over. [`ScanPoints`] makes points of it and takes
//! out how the robot moved during it. An [`OccupancyGrid`] puts such scans together: which places are free, which are taken,
//! and which nobody has seen.
//!
//! That needs to know where the robot is. A [`Mapper`] finds it out by itself while the robot drives through a building for the
//! first time: SLAM. It uses a [`ScanOdometry`], which measures from scan to scan how the robot moves, and a [`PoseHistory`],
//! which remembers where wheels or another estimator had the robot a moment ago.
//!
//! A [`MapRecord`] is all that a map was made of. With it, a `Mapper` can go on with the map on another day, and two maps of the
//! same building can be joined.
//!
//! Maps grow with the building, so this crate allocates, and is for a Linux computer. It needs no autopilot, and an autopilot
//! needs nothing from it but plain numbers. If this computer stops, the vehicle goes on without it.
//!
//! The world is flat, and all positions are north and east of a point of your choice.

mod borders;
mod drift;
mod error;
mod graph;
mod grid;
mod history;
mod image;
mod localizer;
mod loops;
mod mapper;
mod matching;
mod odometry;
mod place;
mod points;
mod read;
mod record;
mod record_file;
mod scan;
mod search;
mod surfaces;

pub use error::MapError;
pub use grid::{Cell, GridConfig, OccupancyGrid};
pub use history::PoseHistory;
pub use localizer::{Localizer, LocalizerConfig, Located, Whereabouts};
pub use mapper::{Mapper, MapperConfig};
pub use odometry::{ScanMotion, ScanOdometry, ScanOdometryConfig};
pub use points::ScanPoints;
pub use record::MapRecord;
pub use scan::{Beam, LaserScan};
pub use strapdown;

/// The README, so that its examples are compiled with the documentation tests.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct Readme;

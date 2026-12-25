//! What a 2D lidar sees around a robot.
//!
//! A [`LaserScan`] is one turn of it, as a driver or a simulator hands it over. The maps that are made of such scans will be here
//! too.

mod scan;

pub use scan::{Beam, LaserScan};
pub use strapdown;

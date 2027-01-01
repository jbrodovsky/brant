//! Simulated rooms for ground robots, and what is around any vehicle.
//!
//! A [`FloorPlan`] has the walls of a building, from a file. A [`Scene`] says how far something is in a direction, and whether
//! a robot touches anything. A [`Lidar`] looks at it from a robot that moves, and a [`LidarRobot`] is such a robot, on two wheels
//! with encoders.
//!
//! [`Surroundings`] have heights as well, for whatever flies, drives or sails: walls, pillars, buildings, hills,
//! real ground from a map of heights, and water.
//!
//! A [`Camera`] takes pictures of them.
//!
//! A floor plan is flat: everything is as seen from above, and its walls reach up to any height. Only a lidar in the air also sees the
//! floor, if it [leans](Lean). That is enough to test mapping and
//! driving, and thousands of times faster than a 3D engine.
//!
//! The rooms are nowhere on the Earth. Positions are metres north, east and down of the origin of the floor plan, in the local frame
//! of [`TangentPlane::local`](strapdown::TangentPlane::local).
//!
//! This is for a simulation on a desktop computer. Unlike the crates that fly, it allocates and reads files.

mod camera;
mod error;
mod geometry;
mod lidar;
mod plan;
mod robot;
mod scene;
mod surroundings;
mod terrain;

pub use camera::{Camera, CameraConfig, Intrinsics, camera_to_body};
pub use error::WorldError;
pub use geometry::Wall;
pub use lidar::{Lean, Lidar, LidarConfig, Scan};
pub use plan::FloorPlan;
pub use robot::{GnssReceiver, LidarRobot, Magnetometer, MotionSensors, Seen, WHEELS, navigator, position, seen_from};
pub use scene::Scene;
pub use surroundings::{
    Block, Body, Current, Footprint, Hill, MovingWater, Pillar, Screen, Surroundings, SurroundingsError, Touched,
    WavesTowards,
};
pub use terrain::Terrain;

/// The README, so that its examples are compiled with the documentation tests.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct Readme;

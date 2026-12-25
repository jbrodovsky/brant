//! The vehicle. Everything here is `no_std`, so the desktop and the board run the same code.
//!
//! - [`numbers`]: what the vehicle is. **Begin here.**
//! - [`autopilot`]: what flies it.
//! - [`world`]: the simulator, which stands in for the vehicle and its sensors.
//! - [`flight`]: the two together, from the ground to the ground.

#![no_std]

pub mod autopilot;
pub mod flight;
pub mod numbers;
pub mod world;

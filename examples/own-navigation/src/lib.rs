//! Navigation from another crate in Brant's autopilot, in two ways:
//!
//! - [`observer`]: a whole estimator, which has nothing of the usual one.
//! - [`beacons`]: the usual one, with a measurement that neither it nor Brant knows.
//!
//! [`flight`] flies a mission with either. It is the same code for both, and none of it asks which one it has.

pub mod beacons;
pub mod flight;
pub mod observer;

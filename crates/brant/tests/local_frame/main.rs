//! Whole missions of vehicles whose navigation is nowhere on the Earth. Nothing here knows of the Earth, the simulated world
//! included.
//!
//! - `mission` is about a small robot with wheel encoders, and in some tests motion capture. `rover` drives it.
//! - `indoors` is about an x500 in a room, and what it does when it loses a sensor. `copter` flies it.
//! - `harbour` is about an Otter in a basin, in the same way. `boat` sails it.
//! - In `mismatch`, one part of the vehicle is for another frame than the rest.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

mod boat;
mod copter;
mod harbour;
mod indoors;
mod mismatch;
mod mission;
mod rover;

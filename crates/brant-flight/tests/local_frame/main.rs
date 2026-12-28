//! Whole missions of a small robot in a room, whose navigation is nowhere on the Earth.
//!
//! The robot has wheel encoders, and in some tests motion capture. `rover` drives it, and `mission` has nothing that knows of the
//! Earth. In `mismatch`, one part of the vehicle is for another frame than the rest.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

mod mismatch;
mod mission;
mod rover;

//! Flies a simulated camera around printed tags, and compares what the pictures say with where it was.
//!
//! The simulated camera shares no code with this crate.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

mod detecting;
mod locating;
mod scene;

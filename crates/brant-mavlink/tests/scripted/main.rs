//! A scripted ground station and a scripted vehicle talk through the adapter. Everything on the MAVLink side goes through
//! its bytes.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

mod by_hand;
mod commands;
mod local;
mod missions;
mod odometry;
mod own_frame;
mod parameters;
mod peer;
mod telemetry;

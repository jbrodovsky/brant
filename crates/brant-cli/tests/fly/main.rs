//! Flights in the simulator, as `brant fly` makes them.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

mod by_hand;
mod common;
mod examples;
mod extensions;
mod ground_station;
mod imus;
mod late_fixes;
mod limits;
mod output;
mod own_blocks;
mod receivers;
mod refusals;
mod replays;
mod sensors;
mod settings;

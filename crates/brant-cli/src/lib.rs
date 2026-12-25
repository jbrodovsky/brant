//! The parts of the `brant` command-line tool: flights in a simulator, routes for them, and
//! what is wrong in a flight log.
//!
//! A flight is simulated from start to end, with an autopilot of the parts that a [`config`] names. See [`mod@fly`].
//! A mission around forbidden areas and hills is planned for one of its vehicles, and can be flown like that. See
//! [`plan`]. The log of a flight has the format of [`strapdown_cli::log`], so `strapdown replay` can replay it.
//! What is wrong with the navigation in such a log, or in one of PX4 or ArduPilot, says [`doctor`].

pub mod config;
pub mod doctor;
pub mod fly;
pub mod plan;

/// The README, so that its examples are compiled with the documentation tests.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct Readme;

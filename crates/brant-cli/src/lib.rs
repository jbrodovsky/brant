//! The parts of the `brant` command-line tool: flights in a simulator, routes for them, a robot in
//! rooms, and what is wrong in a flight log.
//!
//! A flight is simulated from start to end, with an autopilot of the parts that a [`config`] names. See [`mod@fly`].
//! A mission around forbidden areas and hills is planned for one of its vehicles, and can be flown like that. See
//! [`plan`]. A robot maps simulated rooms and drives through them, see [`mod@drive`]. A boat goes on a mission in [`mod@sail`].
//! Which error of a sensor costs a flight the most says [`budget`].
//! The log of a flight has the format of [`strapdown_cli::log`], so `strapdown replay` can replay it.
//! What is wrong with the navigation in such a log, or in one of PX4 or ArduPilot, says [`doctor`].
//! How far its navigation would have drifted without GNSS says [`outage`].
//! Whether a microcontroller flies a mission as this computer does says [`mod@board`].
//! The block diagrams in a Rust file are checked and drawn by [`mod@diagram`], without compiling them.
//! Real sensors of a Linux computer are read, logged and navigated with by [`mod@record`].
//! Where pictures were taken, by the tags in them, says [`mod@tags`].
//! The poses of another program, such as visual odometry, are sent to a vehicle by [`mod@poses`].
//! What such a log has for whoever draws the vehicle and its world is in [`scene`].
//! What it has about the control loops, if the config asks for that, is in [`signals`].
//! Another program can take part in flights with an [`extension`], and [`cli`] is the whole command line with one.
//! Which noise of the IMUs the filters of a flight were told says [`imu_noise`].
//! What these found is written as JSON by [`results`].
//! A config file to start from is made by [`setup`].
//! The reference of the command line, from the definitions of its options, is written by [`mod@reference`].

mod around;
pub mod board;
pub mod budget;
pub mod cli;
pub mod config;
pub mod consistency;
pub mod covariance;
pub mod diagram;
pub mod doctor;
pub mod drive;
pub mod extension;
pub mod fly;
pub mod imu_noise;
pub mod outage;
mod participation;
#[cfg(test)]
mod person;
pub mod plan;
mod planar;
pub mod poses;
pub mod record;
pub mod reference;
pub mod results;
pub mod sail;
pub mod scene;
pub mod score;
pub mod settings;
pub mod setup;
pub mod signals;
mod size;
pub mod states;
pub mod study;
pub mod tags;
pub mod timing;

/// The README, so that its examples are compiled with the documentation tests.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct Readme;

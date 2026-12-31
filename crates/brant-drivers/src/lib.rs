//! Drivers for sensors and robot bases.
//!
//! A driver turns the bytes of a device into plain measurements, each with the time when it was measured. It doesn't open
//! ports, wait or allocate, so the same code runs on a microcontroller, on a computer and on a recording.
//!
//! - `camera`, with the feature of that name: USB cameras, on Linux.
//! - [`create2`]: the robot base iRobot Create 2, which also drives.
//! - [`icm42688`]: the IMU chip ICM-42688-P, on an SPI bus.
//! - [`ld19`]: the 2D lidars LD19 and LD06.
//! - [`lidar`]: points of any such lidar, and the turns that they make.
//! - `opti_track`, with the feature `opti-track`: motion capture of OptiTrack, over the network.
//! - [`rplidar`]: the 2D lidars RPLIDAR C1 and S1.
//! - `u_blox`, with the feature `u-blox`: GNSS receivers of u-blox.
//! - [`wheels`]: finds the size of the wheels from a test drive.
//! - [`DeviceClock`]: finds out when something was measured, from the clock of the device.
//! - [`Link`]: says whether a device is working, silent or sends nonsense.
//! - `Clock`, with the feature `serial`, `opti-track` or `camera`: the clock of the computer.
//! - `serial`, with the feature of that name: a serial port that goes on after its cable was pulled.
//!
//! None of this has run on a real device yet.
//!
//! # Examples
//!
//! The example packet of the LD19's manual, byte by byte:
//!
//! ```
//! use brant_drivers::ld19::Ld19;
//! use strapdown::Micros;
//! use strapdown::uom::si::length::millimeter;
//!
//! let bytes = [
//!     0x54, 0x2C, 0x68, 0x08, 0xAB, 0x7E, 0xE0, 0x00, 0xE4, 0xDC, 0x00, 0xE2, 0xD9, 0x00, 0xE5, 0xD5, 0x00, 0xE3, 0xD3,
//!     0x00, 0xE4, 0xD0, 0x00, 0xE9, 0xCD, 0x00, 0xE4, 0xCA, 0x00, 0xE2, 0xC7, 0x00, 0xE9, 0xC5, 0x00, 0xE5, 0xC2, 0x00,
//!     0xE5, 0xC0, 0x00, 0xE5, 0xBE, 0x82, 0x3A, 0x1A, 0x50,
//! ];
//! let mut lidar = Ld19::new();
//! let packet = bytes.iter().find_map(|byte| lidar.receive(*byte, Micros(1_000_000))).unwrap();
//! let first = packet.points[0].range.unwrap();
//! assert_eq!(first.get::<millimeter>().round(), 224.0);
//! ```
#![no_std]

#[cfg(any(test, feature = "serial", feature = "opti-track", feature = "camera"))]
extern crate std;

#[cfg(all(feature = "camera", target_os = "linux"))]
pub mod camera;
mod clock;
#[cfg(any(feature = "serial", feature = "opti-track", feature = "camera"))]
mod computer;
pub mod create2;
pub mod icm42688;
pub mod ld19;
pub mod lidar;
mod link;
#[cfg(feature = "opti-track")]
pub mod opti_track;
pub mod rplidar;
mod sample_clock;
#[cfg(feature = "serial")]
pub mod serial;
mod stream_clock;
#[cfg(feature = "u-blox")]
pub mod u_blox;
pub mod wheels;

pub use clock::DeviceClock;
#[cfg(any(feature = "serial", feature = "opti-track", feature = "camera"))]
pub use computer::Clock;
pub use link::{Link, LinkState};

/// The README, so that its examples are compiled with the documentation tests.
#[cfg(all(doctest, feature = "serial", feature = "u-blox", feature = "opti-track"))]
#[doc = include_str!("../README.md")]
struct Readme;

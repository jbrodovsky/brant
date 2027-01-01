//! Messages between the two computers of a vehicle: a microcontroller that flies it, and a Linux computer that plans.
//!
//! **Linux asks, and the vehicle decides.** Linux can send a mission and [requests](message::Request). It can't send an
//! actuator setting, and there is nothing that it could send, or stop sending, that makes the vehicle do more than its
//! own autopilot allows.
//!
//! - [`message`] has every message. A change in `strapdown` or in an autopilot doesn't change them.
//! - [`frame`] turns one into bytes with a version and a checksum, and finds it again in what comes over the line.
//! - [`upload`](mod@upload) brings a mission over, item by item.
//!
//! This crate doesn't know the autopilot. For a vehicle that Brant flies, `brant::msgs` gives all that to its commander, and has the
//! answers.
//!
//! Linux can also send positions and velocities that it has worked out, as an [`OutsideFix`](message::OutsideFix). Those
//! go to the vehicle's estimator as one more sensor, which the vehicle can do without.
//!
//! A person can fly a vehicle that holds, with a [`Stick`](message::Stick). It holds again as soon as nobody says how to move any more.
//!
//! In 2.0, both sides run in one desktop program, and every message still goes through its bytes.
//!
//! # Examples
//!
//! Linux asks the vehicle to hold, and finds the same message in the bytes again:
//!
//! ```
//! use brant_msgs::message::Request;
//! use brant_msgs::{LONGEST_FRAME, Message, Reader, ToVehicle, write};
//!
//! let hold = Message::ToVehicle(ToVehicle::Request(Request::Hold));
//! let mut buffer = [0; LONGEST_FRAME];
//! let line = write(&hold, &mut buffer)?;
//!
//! let mut reader = Reader::new();
//! let received = line.iter().find_map(|byte| reader.push(*byte));
//! assert_eq!(received, Some(Ok(hold)));
//! # Ok::<(), brant_msgs::TooLong>(())
//! ```
#![no_std]

#[cfg(test)]
extern crate std;

mod convert;
mod display;
pub mod frame;
pub mod message;
pub mod upload;

pub use frame::{FrameError, LONGEST_FRAME, Reader, TooLong, VERSION, write};
pub use message::{FromVehicle, Message, ToVehicle};
pub use upload::{mission_checksum, upload};

/// For so long, the vehicle moves as the last [`Stick`](message::Stick) said. If no other comes, it holds: whoever flew it has let go, or
/// the line is broken.
pub const STICK_LASTS: strapdown::Micros = strapdown::Micros(500_000);

//! Messages between the two computers of a vehicle: a microcontroller that flies it, and a Linux computer that plans.
//!
//! **Linux asks, and the vehicle decides.** Linux can send a mission and [requests](message::Request). It can't send an
//! actuator setting, and there is nothing that it could send, or stop sending, that makes the vehicle do more than its
//! own [`Commander`](brant_flight::Commander) allows.
//!
//! - [`message`] has every message. A change in `strapdown` or `brant-flight` doesn't change them.
//! - [`frame`] turns one into bytes with a version and a checksum, and finds it again in what comes over the line.
//! - [`upload`](mod@upload) brings a mission over, item by item.
//! - [`vehicle_end`] gives all that to a commander, and has the answers.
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
//! Linux asks the vehicle to hold, and the vehicle answers:
//!
//! ```
//! use strapdown::Micros;
//! use brant_flight::{Mission, NavigationFrame, Refusal, Request, StickInput};
//! use brant_msgs::vehicle_end::Decides;
//! use brant_msgs::{LONGEST_FRAME, Message, Received, ToVehicle, VehicleEnd, message, write};
//!
//! /// Stands on the ground. A real vehicle has a `Commander` in this place.
//! struct Parked;
//!
//! impl Decides for Parked {
//!     fn frame(&self) -> NavigationFrame {
//!         NavigationFrame::Geodetic
//!     }
//!
//!     fn request(&mut self, _: Request) -> Result<(), Refusal> {
//!         Err(Refusal::Disarmed)
//!     }
//!
//!     fn load(&mut self, _: Mission) -> Result<(), Refusal> {
//!         Ok(())
//!     }
//!
//!     fn fly_by_stick(&mut self, _: StickInput, _: Micros) -> Result<(), Refusal> {
//!         Err(Refusal::Disarmed)
//!     }
//! }
//!
//! let mut buffer = [0; LONGEST_FRAME];
//! let line = write(&Message::ToVehicle(ToVehicle::Request(message::Request::Hold)), &mut buffer)?;
//!
//! let mut vehicle = VehicleEnd::new();
//! for byte in line {
//!     match vehicle.receive(*byte, Micros(0), &mut Parked)? {
//!         // `write` sends it back.
//!         Some(Received::Answer(answer)) => println!("{answer:?}"),
//!         // This is for the next step of the commander, among the events of the sensors.
//!         Some(Received::Outside(event)) => println!("{event:?}"),
//!         None => {}
//!     }
//! }
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
#![no_std]

#[cfg(test)]
extern crate std;

mod convert;
mod display;
pub mod frame;
pub mod message;
pub mod upload;
pub mod vehicle_end;

pub use brant_flight;
pub use frame::{FrameError, LONGEST_FRAME, Reader, TooLong, VERSION, write};
pub use message::{FromVehicle, Message, ToVehicle};
pub use upload::{Upload, mission_checksum, upload};
pub use vehicle_end::{Received, STICK_LASTS, VehicleEnd};

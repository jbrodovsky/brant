//! The vehicle's end of the line to a computer that plans, and the autopilot's types as [`brant_msgs`] has them.
//!
//! [`brant_msgs`] knows nothing of the autopilot, so that any program can speak with a vehicle. Here is what a vehicle that Brant
//! flies needs beside it:
//!
//! - [`VehicleEnd`] gives what Linux asks for to a [`Commander`](crate::Commander), and has the answers.
//! - [`upload`](fn@upload) brings a [`Mission`](crate::Mission) over, item by item, and [`Upload`] puts it together again.
//! - [`status`], [`solution`] and [`outside_status`] make messages of what the autopilot says, and [`event`] makes an event of
//!   a position or a velocity from [outside](crate::outside).
//! - `From` converts the small types both ways, such as a [`Request`](crate::Request).
//!
//! All of it is `no_std` and doesn't allocate.
//!
//! # Examples
//!
//! Linux asks the vehicle to hold, and the vehicle answers:
//!
//! ```
//! use strapdown::Micros;
//! use brant::msgs::{Decides, Received, VehicleEnd};
//! use brant::{Mission, NavigationFrame, Refusal, Request, StickInput};
//! use brant_msgs::{LONGEST_FRAME, Message, ToVehicle, message, write};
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
mod convert;
mod upload;
mod vehicle_end;

pub use brant_msgs::{self, STICK_LASTS};
pub use convert::{event, outside_status, place, solution, solution_at_start, status};
pub use upload::{Upload, mission_checksum, upload};
pub use vehicle_end::{Decides, Received, VehicleEnd};

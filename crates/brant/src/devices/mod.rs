//! Simulated devices that send the same bytes as real ones.
//!
//! A driver can't tell them from the real device, so what is tested here is the code that runs on the robot. What a device
//! measures comes from a simulation, such as `brant::world`.
//!
//! - [`Create2`]: the robot base iRobot Create 2, which drives as it is told and counts its wheels.
//! - [`Icm42688`]: the IMU chip ICM-42688-P with its registers, on a bus of `embedded-hal`.
//! - [`Ld19`]: the lidar LD19.
//! - [`OptiTrack`]: motion capture, which sends where a vehicle is in a hall.
//! - [`Rplidar`]: the lidar RPLIDAR C1, which has to be told to measure.
//! - [`TagCamera`]: a camera that looks at printed AprilTags. It gives pictures, not bytes.
//! - [`UBlox`]: a GNSS receiver of u-blox, which takes settings.
//! - [`BadLine`]: a line that flips bits, loses bytes and holds them back.
//! - `PseudoTerminal`, on Linux: a serial port with a cable that can be pulled. A program opens it like any other port.
//!
//! They are written from the manuals of the devices and share no code with `brant-drivers`, so that a mistake in one shows. A
//! mistake in reading the manual can still be in both.
//!
//! # Examples
//!
//! ```
//! use brant::devices::Ld19;
//! use brant::map::LaserScan;
//! use strapdown::Micros;
//! use strapdown::uom::si::f64::{Angle, Length};
//! use strapdown::uom::si::{angle, length};
//!
//! let ranges = [Some(Length::new::<length::meter>(2.0)); 450];
//! let scan = LaserScan {
//!     started_at: Micros(0),
//!     duration: Micros(100_000),
//!     first_angle: Angle::default(),
//!     angle_step: Angle::new::<angle::degree>(0.8),
//!     smallest_range: Length::new::<length::meter>(0.02),
//!     largest_range: Length::new::<length::meter>(12.0),
//!     ranges: &ranges,
//! };
//! let mut lidar = Ld19::new();
//! let sent = lidar.see(&scan);
//! // Twelve points each. The last six wait for the next turn.
//! assert_eq!(sent.len(), 37);
//! assert_eq!(sent[0].bytes.len(), 47);
//! assert_eq!(sent[0].bytes[..2], [0x54, 0x2C]);
//! ```

mod bad_line;
mod create2;
mod icm42688;
mod ld19;
mod opti_track;
#[cfg(target_os = "linux")]
mod pseudo_terminal;
mod rplidar;
mod tag_camera;
mod u_blox;

pub use bad_line::{BadLine, Faults};
pub use create2::Create2;
pub use icm42688::{Icm42688, ImuBus, ImuMotion};
pub use ld19::Ld19;
pub use opti_track::{OptiTrack, OptiTrackConfig, Truth, UpAxis};
#[cfg(target_os = "linux")]
pub use pseudo_terminal::PseudoTerminal;
pub use rplidar::Rplidar;
pub use tag_camera::{PRINTED_TAGS, PrintedTag, TagCamera, TagCameraConfig};
pub use u_blox::UBlox;

use strapdown::Micros;

/// Bytes that a device sent.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Sent {
    /// When the last of them came out of the line.
    pub at: Micros,
    /// The bytes.
    pub bytes: Vec<u8>,
}

/// The README, so that its examples are compiled with the documentation tests.
#[cfg(doctest)]
#[doc = include_str!("README.md")]
struct Readme;

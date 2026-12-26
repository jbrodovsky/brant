//! Finds AprilTags in the pictures of a camera, and from their known places the position and the heading of a vehicle.
//!
//! An [AprilTag](https://april.eecs.umich.edu/software/apriltag) is a black square with a pattern that stands for a number. Hang some of
//! them in a hall, measure where they are, and a camera is enough to find out where a vehicle is. No GNSS is needed.
//!
//! 1. [`find_tags`] finds the tags in a [`Picture`].
//! 2. A [`Locator`] knows the [`Tag`]s, the [`Camera`] and how it [sits on the vehicle](Mounting). It gives a [`Location`], with a
//!    position and a heading as an estimator takes them. How uncertain they are depends on how far away the tags are and from
//!    where they are seen.
//! 3. If a picture doesn't say enough, [`NoLocation`] says why. A single tag that is small in the picture often looks the same from two
//!    places. Then the locator names both, and doesn't guess.
//!
//! This crate allocates, and is for a computer such as a Raspberry Pi. It opens no camera: the pictures come from wherever you have
//! them. It knows the family tag36h11, which most people use. No real picture has been tried yet, only simulated ones.

mod camera;
mod detector;
mod error;
mod family;
mod homography;
mod locator;
mod picture;
mod pose;
mod quad;
mod regions;
mod tag;

pub use camera::Camera;
pub use detector::{DetectorConfig, SeenTag, find_tags};
pub use error::TagError;
pub use locator::{Location, Locator, LocatorConfig, Mounting, NoLocation, Pose};
pub use picture::Picture;
pub use strapdown;
pub use tag::Tag;

/// The README, so that its examples are compiled with the documentation tests.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct Readme;

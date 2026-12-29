#![doc = include_str!("../README.md")]
#![no_std]

#[cfg(test)]
extern crate std;

mod adapter;
mod commands;
mod hangar;
mod mission;
mod modes;
mod news;
mod odometry;
mod reader;
mod settings;
mod vehicle;
mod voice;

pub use adapter::Adapter;
pub use mavlink;
pub use reader::{Heard, Peer, Reader};
pub use settings::{OdometryOrigin, Origin, Settings, SettingsError, VehicleKind};
pub use voice::{Frame, Output};

#![doc = include_str!("../README.md")]
#![no_std]

#[cfg(test)]
extern crate std;

mod adapter;
mod by_hand;
mod commands;
mod hangar;
mod mission;
mod modes;
mod news;
mod odometry;
mod parameters;
mod reader;
mod settings;
mod vehicle;
mod voice;

pub use adapter::Adapter;
pub use by_hand::FullStick;
pub use mavlink;
pub use parameters::{MOST_PARAMETERS, Parameter, ParameterRefusal, ParameterWish, ParametersError};
pub use reader::{Heard, Peer, Reader};
pub use settings::{
    Direction, OdometryErrors, OdometryOrigin, OdometrySensor, OdometrySettings, OdometryStart, Origin, Settings,
    SettingsError, VehicleKind,
};
pub use voice::{Frame, Output};

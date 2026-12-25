//! Flight logs of other autopilots, made up from nothing: for the tests, and to try `brant doctor` without a log.

mod dataflash;
mod px4;
mod ulog;

pub use dataflash::DataFlashWriter;
pub use px4::{Fault, px4_log};
pub use ulog::UlogWriter;

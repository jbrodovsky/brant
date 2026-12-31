#![no_std]
#![doc = include_str!("../README.md")]

#[cfg(test)]
extern crate std;

mod block;
#[cfg(feature = "regulate")]
pub mod control;
mod drawing;
pub mod elements;
#[cfg(feature = "estimate")]
pub mod estimation;
#[cfg(feature = "orientate")]
pub mod guidance;
mod rate;

pub use block::{Atomic, Block, BlockError, Enabled, EnabledInput, StateBlock, is_time_step};
#[doc(hidden)]
pub use block::{NoInput, unwired};
#[doc(hidden)]
pub use drawing::LastSignals;
pub use drawing::{Diagram, Drawing, DrawnNode, DrawnRate, DrawnWire, NodeKind};
#[doc(hidden)]
pub use rate::{Keepable, Keeper};
pub use rate::{Kept, Rate, without_age};

/// The crate with the filters.
#[cfg(feature = "estimate")]
pub use ::estimate;
/// The crate with the guidance laws.
#[cfg(feature = "orientate")]
pub use ::orientate;
/// The crate with the controllers.
#[cfg(feature = "regulate")]
pub use ::regulate;

#[doc = include_str!("diagram.md")]
pub use brant_blocks_macros::diagram;

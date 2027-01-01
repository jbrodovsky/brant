#![doc = include_str!("README.md")]

mod block;
pub mod control;
mod drawing;
pub mod elements;
pub mod estimation;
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

#[doc = include_str!("diagram.md")]
pub use brant_macros::diagram;

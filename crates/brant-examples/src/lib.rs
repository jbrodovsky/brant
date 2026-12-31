//! What the programs of the documentation share: the simulated world that they start from, and how they draw.
//!
//! The programs are in `examples/`. Each one prints its numbers, and draws the figures with `--figure`:
//!
//! ```bash
//! cargo run --release -p brant-examples --example autopilot -- --figure
//! ```
//!
//! This crate is never published.

pub mod boat;
pub mod course;
pub mod figure;
pub mod fleet;
pub mod logs;
pub mod recorded;
pub mod setup;
pub mod x500;

use std::error::Error;

/// What a program of the documentation returns.
pub type ExampleResult = Result<(), Box<dyn Error>>;

/// Whether the program was asked to draw its figures.
pub fn wants_figure() -> bool {
    std::env::args().any(|argument| argument == "--figure")
}

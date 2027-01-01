//! Finds what is wrong with the navigation in a flight log, and says how it knows.
//!
//! [`diagnose`] puts a [`Flight`] through twelve rules. Each one looks for one kind of trouble, such as an estimator
//! whose predictions are always off to the same side, or a compass that follows the throttle. What it finds comes as a
//! [`Finding`]: how bad it is, the numbers that show it, likely causes, and what to do. A rule that lacks a signal says
//! so and doesn't guess.
//!
//! [`report::text`], [`report::html`] and [`report::json`] turn the [`Diagnosis`] into a report.
//!
//! # Examples
//!
//! ```no_run
//! use std::path::Path;
//!
//! let flight = brant::logs::read_flight(Path::new("flight.ulg"))?;
//! let diagnosis = brant::doctor::diagnose(&flight);
//! for (rule, finding) in diagnosis.findings() {
//!     println!("rule {rule}, {}: {}", finding.severity, finding.title);
//! }
//! # Ok::<(), brant::logs::ReadError>(())
//! ```
//!
//! [`Flight`]: crate::logs::Flight

mod chart;
mod diagnosis;
pub mod report;
mod rules;
mod statistics;
mod timing;

pub use chart::{Chart, Marks};
pub use diagnosis::{Check, Diagnosis, Finding, Outcome, Severity, diagnose};
pub use timing::StreamTiming;

/// The README, so that its examples are compiled with the documentation tests.
#[cfg(doctest)]
#[doc = include_str!("README.md")]
struct Readme;

//! A way for another program to take part in the simulated flights of `brant fly`.
//!
//! An [`Extension`] can change what the sensors of the vehicle measure, take measurements away and add some of its own, before the
//! autopilot gets them. That is for a sensor that Brant doesn't simulate, for something in the world that disturbs one, or for a
//! monitor that watches them. **The autopilot doesn't know of it:** it gets sensor events as always.
//!
//! - It has a [name](Extension::name). The table of that name in the config file of a flight is its own, and it checks what is in it.
//!   A flight whose config doesn't have the table flies without the extension, and gives the same files as without it, bit for bit.
//! - For each flight, it makes a [`Participant`], which gets every [`Step`] of the flight.
//! - What it [records](Record) is in the log on channels that begin with its name, such as `/extra/fog/visibility`. A replay passes
//!   over them. The changed sensor events are in the log as the autopilot got them, so a replay needs no extension.
//! - What it has to say [at the end](Participant::summary) is printed below the summary of the flight, and written with `--json`.
//!
//! [`cli::run`](crate::cli::run) is the whole command line of `brant` with an extension. So a program that calls it takes the place of
//! `brant`. The one here has none, and refuses a table that it doesn't know. [`fly::run_extended`](crate::fly::run_extended) is one flight.
//!
//! A drive, a trip of a boat and a budget can't be extended yet.
//!
//! # Examples
//!
//! A receiver that measures 5 m too far east:
//!
//! ```
//! use brant_cli::extension::{Cause, Extension, FlightStart, Participant, Step, Table};
//! use strapdown::uom::si::f64::Length;
//! use strapdown::uom::si::length::meter;
//! use strapdown::{Ecef, Position, SensorSample, Vec3};
//!
//! struct Shifted;
//!
//! impl Extension for Shifted {
//!     fn name(&self) -> &'static str {
//!         "shift"
//!     }
//!
//!     fn begin(&self, table: Table, start: &FlightStart) -> Result<Box<dyn Participant>, Cause> {
//!         let east = table.get("east_m").and_then(|value| value.as_float()).ok_or("east_m is missing")?;
//!         let shift = start.plane.axes() * Vec3::north_east_down::<meter>(0.0, east, 0.0);
//!         Ok(Box::new(Shift(shift)))
//!     }
//! }
//!
//! struct Shift(Vec3<Ecef, Position>);
//!
//! impl Participant for Shift {
//!     fn step(&mut self, step: &mut Step<'_>) -> Result<(), Cause> {
//!         for event in &mut *step.events {
//!             if let SensorSample::Gnss(fix) = &mut event.sample {
//!                 fix.position = fix.position + self.0;
//!             }
//!         }
//!         Ok(())
//!     }
//! }
//! ```

use std::error::Error;
use std::fmt;

use serde::Serialize;
use serde_json::{Map, Value};
use strapdown::{Micros, SensorEvent, TangentPlane};
use strapdown_physics::BodyState;

pub use toml::Table;

use crate::config::FlightConfig;

/// Why an extension can't take part, or can't go on.
pub type Cause = Box<dyn Error + Send + Sync>;

/// Something that takes part in simulated flights. The [module](self) says how.
pub trait Extension {
    /// The name of its table in a config file, and the beginning of its channels in the log.
    fn name(&self) -> &'static str;

    /// A JSON Schema of its table, for a program that shows the settings. The hidden command `brant extension` prints it.
    fn schema(&self) -> Option<Value> {
        None
    }

    /// Gets ready for a flight whose config has this `table`.
    ///
    /// # Errors
    ///
    /// Returns an error that names the key if a setting can't be used. Then nothing flies.
    fn begin(&self, table: Table, start: &FlightStart) -> Result<Box<dyn Participant>, Cause>;
}

/// What the config file of a flight says in which an [`Extension`] can take part. [`FlightConfig::read_extended`] reads it.
#[derive(Clone, Debug, PartialEq)]
pub struct Extended {
    /// The flight.
    pub config: FlightConfig,
    /// A warning about settings that mean nothing in the frame of the flight.
    pub unused: Option<String>,
    /// The table of the extension. `None` if the file has none, and then the extension takes no part.
    pub table: Option<Table>,
}

/// What an [`Extension`] is told of a flight before it begins.
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub struct FlightStart {
    /// The seed of the flight. The same one has to give the same flight.
    pub seed: u64,
    /// Touches the Earth where the vehicle starts, at its height. In a flight in a local frame, it is that frame, and
    /// [`TangentPlane::is_local`] says so.
    pub plane: TangentPlane,
}

/// An [`Extension`] in one flight.
pub trait Participant {
    /// Changes what the autopilot gets next. It is called once for each step of the autopilot, 250 times a second, also while the
    /// vehicle waits on the ground.
    ///
    /// # Errors
    ///
    /// Returns an error if it can't go on. The flight ends badly then.
    fn step(&mut self, step: &mut Step<'_>) -> Result<(), Cause>;

    /// What to record once, when the log begins. For a mission, that is when the vehicle is armed, which is some time after the first
    /// step.
    ///
    /// # Errors
    ///
    /// As [`step`](Self::step).
    fn introduce(&mut self) -> Result<Vec<Record>, Cause> {
        Ok(Vec::new())
    }

    /// What it has to say when the flight is over.
    fn summary(&self) -> Option<ExtensionSummary> {
        None
    }
}

/// One step of a flight, before the autopilot takes it.
#[derive(Debug)]
#[non_exhaustive]
pub struct Step<'a> {
    /// The time in the simulation.
    pub time: Micros,
    /// Where the vehicle truly is, and how it moves. **An autopilot can't know this:** only what simulates something should use it.
    pub state: &'a BodyState,
    /// What the autopilot gets in this step. The sample of the IMU has the [time](Self::time) of the step. It is the last one, and comes
    /// after whatever is added.
    pub events: &'a mut Vec<SensorEvent>,
    /// What to write to the log. Before the log begins, it is thrown away.
    pub records: &'a mut Vec<Record>,
}

/// Something to write to the log.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Record {
    /// Its channel is `/extra/<name of the extension>/<name>`.
    pub name: &'static str,
    /// The fields of its JSON object. None can be called `vehicle` or `time_us`, which the log adds.
    pub fields: Map<String, Value>,
}

impl Record {
    /// A record with the fields of `content`.
    ///
    /// # Errors
    ///
    /// Returns an error if `content` isn't an object in JSON.
    pub fn new(name: &'static str, content: &impl Serialize) -> Result<Self, serde_json::Error> {
        let fields = serde_json::from_value(serde_json::to_value(content)?)?;
        Ok(Self { name, fields })
    }
}

/// What an [`Extension`] says of a flight.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ExtensionSummary {
    /// For people, without a line break at the end.
    pub text: String,
    /// The same for programs.
    pub results: Map<String, Value>,
}

impl fmt::Display for ExtensionSummary {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.text)
    }
}

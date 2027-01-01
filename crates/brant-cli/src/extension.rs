//! A way for another program to take part in what `brant fly`, `brant drive` and `brant sail` simulate.
//!
//! An [`Extension`] can change what the sensors of the vehicle measure, take measurements away and add some of its own, before the
//! autopilot gets them. That is for a sensor that Brant doesn't simulate, for something in the world that disturbs one, or for a
//! monitor that watches them. **The autopilot doesn't know of it:** it gets sensor events as always. The one thing that it is told
//! besides them is an [order of its sources of positions](Step::ranking), which a program on the vehicle may give it as well.
//!
//! - It has a [name](Extension::name). The table of that name in the config file of a flight, a drive or a trip is its own, and it
//!   checks what is in it. Without the table, the extension takes no part, and the files are the same as without it, bit for bit.
//! - For each flight, drive or trip, it makes a [`Participant`], which gets every [`Step`] of it.
//! - It can [say](Step::ranking) which source of positions the autopilot is to trust, as something on board could that watches them.
//! - What it [records](Record) is in the log on channels that begin with its name, such as `/extra/fog/visibility`. A replay passes
//!   over them. The changed sensor events are in the log as the autopilot got them, so a replay needs no extension. **That ends
//!   with the first order of the sources:** the log keeps the fixes that the autopilot then passes over, and a replay uses them. Each
//!   order is in the log as a record `ranking` of the extension, with the sources that it names and whether the others count.
//! - What it has to say [at the end](Participant::summary) is printed below the summary, and written with `--json` where a command
//!   has that.
//!
//! [`cli::run`](crate::cli::run) is the whole command line of `brant` with an extension. So a program that calls it takes the place of
//! `brant`. The one here has none, and refuses a table that it doesn't know. For a single run, there are
//! [`fly::run_extended`](crate::fly::run_extended), [`drive::run_extended`](crate::drive::run_extended) and
//! [`sail::run_extended`](crate::sail::run_extended).
//!
//! An extension can also bring [blocks of states](BlockKind) for the filter of the autopilot, and give the numbers of the sensor that
//! shows them. The rest of the navigation stays that of Brant.
//!
//! What an extension adds is its own: the outages of the config and the hidden height of a room are applied before it gets a
//! step, and not to what it adds.
//!
//! A budget can't be extended yet.
//!
//! # Examples
//!
//! A receiver that measures 5 m too far east:
//!
//! ```
//! use brant_cli::extension::{Cause, Extension, RunStart, Participant, Step, Table};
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
//!     fn begin(&self, table: Table, start: &RunStart) -> Result<Box<dyn Participant>, Cause> {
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

mod blocks;

use std::error::Error;
use std::fmt;

use brant_world::Scan;
use serde::Serialize;
use serde_json::{Map, Value};
use strapdown::{Micros, NavSolution, SensorEvent, TangentPlane};
use strapdown_physics::BodyState;

pub use blocks::BlockKind;
pub use brant_flight::{PositionSource, SourceRanking};
pub use strapdown_cli::replay::OwnBlock;
pub use toml::Table;

/// Why an extension can't take part, or can't go on.
pub type Cause = Box<dyn Error + Send + Sync>;

/// Something that takes part in simulated flights, drives and trips. The [module](self) says how.
///
/// A study of `brant doctor`, such as `brant doctor consistency`, makes many runs at the same time, and calls [`begin`](Self::begin) for each.
pub trait Extension: Sync {
    /// The name of its table in a config file, and the beginning of its channels in the log. It can't be that of a section of a flight,
    /// a drive or a trip, such as `mission` or `map`: the config isn't read then.
    fn name(&self) -> &'static str;

    /// A JSON Schema of its table, for a program that shows the settings. The hidden command `brant extension` prints it.
    fn schema(&self) -> Option<Value> {
        None
    }

    /// The blocks of states that it brings for the filter. A config names them under `[estimator.blocks]`, whether or not it has the
    /// table of the extension.
    fn blocks(&self) -> Vec<BlockKind> {
        Vec::new()
    }

    /// Gets ready for a flight, a drive or a trip whose config has this `table`.
    ///
    /// # Errors
    ///
    /// Returns an error that names the key if a setting can't be used. Then nothing moves.
    fn begin(&self, table: Table, start: &RunStart) -> Result<Box<dyn Participant>, Cause>;
}

/// What a config file says for a run in which an [`Extension`] can take part. `C` is a [`FlightConfig`](crate::config::FlightConfig), a
/// [`DriveFile`](crate::config::DriveFile) or a [`SailConfig`](crate::config::SailConfig), and each has a `read_extended`.
#[derive(Clone, Debug, PartialEq)]
pub struct Extended<C> {
    /// The flight, the drive or the trip.
    pub config: C,
    /// A warning about settings that mean nothing in its frame.
    pub unused: Option<String>,
    /// The table of the extension. `None` if the file has none, and then the extension takes no part.
    pub table: Option<Table>,
}

impl<C> Extended<C> {
    /// The same with what `change` makes of the config.
    pub(crate) fn map<D>(self, change: impl FnOnce(C) -> D) -> Extended<D> {
        Extended {
            config: change(self.config),
            unused: self.unused,
            table: self.table,
        }
    }
}

/// Which command simulates the vehicle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum RunKind {
    /// `brant fly`.
    Flight,
    /// `brant drive`.
    Drive,
    /// `brant sail`.
    Trip,
}

/// What an [`Extension`] is told of a flight, a drive or a trip before it begins.
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub struct RunStart {
    /// So that an extension can refuse a vehicle that it isn't made for.
    pub kind: RunKind,
    /// The seed of the run. The same one has to give the same run.
    pub seed: u64,
    /// Touches the Earth where the vehicle starts, at its height. For a drive, it is the floor, with the origin and the axes of the floor
    /// plan. In a local frame, it is that frame, and [`TangentPlane::is_local`] says so.
    pub plane: TangentPlane,
    /// Whether what it simulates has errors. `brant doctor budget` also makes runs without them, to find out what each sensor costs:
    /// then leave out noise and offsets, but state the same uncertainty as ever.
    pub has_errors: bool,
}

/// An [`Extension`] in one flight, drive or trip.
pub trait Participant {
    /// Changes what the autopilot gets next. It is called once for each step of the autopilot, also while the vehicle waits, and for as long
    /// as the simulation goes on after it is disarmed. That is 250 times a second, and 100 times in a drive.
    ///
    /// # Errors
    ///
    /// Returns an error if it can't go on. The flight or the trip ends badly then, and a drive with an error and without a log.
    fn step(&mut self, step: &mut Step<'_>) -> Result<(), Cause>;

    /// What to record once, when the log begins. For a mission or a trip, that is when the vehicle is armed, which is some time after the
    /// first step.
    ///
    /// # Errors
    ///
    /// As [`step`](Self::step).
    fn introduce(&mut self) -> Result<Vec<Record>, Cause> {
        Ok(Vec::new())
    }

    /// What it has to say when it is over.
    fn summary(&self) -> Option<ExtensionSummary> {
        None
    }
}

/// One step of a simulation, before the autopilot takes it.
#[derive(Debug)]
#[non_exhaustive]
pub struct Step<'a> {
    /// The time in the simulation.
    pub time: Micros,
    /// Where the vehicle truly is, and how it moves. **An autopilot can't know this:** only what simulates something should use it.
    pub state: &'a BodyState,
    /// Where the autopilot thinks it is, and how sure of it: what it knew after the step before. A sensor that only says how far the
    /// vehicle is from there, such as one that compares the ground with a map, can use this, as it could on a real vehicle.
    ///
    /// It is in the frame of [`RunStart::plane`]: on the Earth, unless that plane is a local one, and then in the frame of the room or
    /// the field, north, east and down of its origin.
    ///
    /// `None` while the vehicle of a mission or a trip is disarmed. A flight along legs and a drive have one from their first step.
    pub solution: Option<&'a NavSolution>,
    /// Put an order here, and the autopilot trusts its sources of positions in that order from this step on. A monitor that finds out
    /// that a receiver is wrong can leave GNSS out with [`SourceRanking::only`], and take it back in later.
    /// [The ranking](brant_flight::ranking) says what follows from an order.
    ///
    /// - **An order lasts**, for this flight and those after it, until another one. So give it once, and take it back with
    ///   [`SourceRanking::default`]. The same order again changes nothing.
    /// - **Before the vehicle of a mission or a trip is armed, an order also says where it starts from:** that is the place of the best
    ///   source in the ranking. After a change, the vehicle can only be armed some 6 s later.
    /// - **This is always `None` when a step begins.** It doesn't say which order holds now.
    /// - From the first order on, a replay of the log doesn't give the same solutions any more, since the log keeps the fixes that
    ///   the autopilot passes over. Each order is in the log as a record `ranking` of the extension, and no record of yours can have that name.
    ///
    /// A drive goes by its map alone, and passes over this.
    pub ranking: Option<SourceRanking>,
    /// What the autopilot gets in this step. In a flight or a trip, the sample of the first IMU has the [time](Self::time) of the step.
    /// It is the last one, and comes after whatever is added. A step in which that IMU has stopped has no such sample. What is added
    /// then stays behind the samples of the other IMUs, and the autopilot, which goes by the clock with several, takes it as well.
    pub events: &'a mut Vec<SensorEvent>,
    /// The scans that the lidar of a robot has finished in this step. It can take them away. Only a drive has any, and what is
    /// put here in a flight or a trip goes nowhere.
    pub scans: &'a mut Vec<Scan>,
    /// What to write to the log. Before the log begins, it is thrown away. After that, the log has all of it, also what comes once the
    /// vehicle is disarmed.
    pub records: &'a mut Vec<Record>,
}

/// The name of the record that the log gets for each [order of the sources of positions](Step::ranking).
pub(crate) const RANKING_RECORD: &str = "ranking";

/// The fields that the log adds to every record.
const RESERVED_FIELDS: [&str; 2] = ["vehicle", "time_us"];

/// Something to write to the log.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Record {
    /// Its channel is `/extra/<name of the extension>/<name>`.
    pub name: &'static str,
    /// The fields of its JSON object. None can be called `vehicle` or `time_us`, which the log adds: [`new`](Self::new) refuses them, and a record
    /// that was made without it is refused when it is on its way to the log.
    pub fields: Map<String, Value>,
}

impl Record {
    /// A record with the fields of `content`.
    ///
    /// # Errors
    ///
    /// Returns an error if `content` isn't an object in JSON, or has a field `vehicle` or `time_us`, which the log adds itself.
    pub fn new(name: &'static str, content: &impl Serialize) -> Result<Self, serde_json::Error> {
        let record = Self {
            name,
            fields: serde_json::from_value(serde_json::to_value(content)?)?,
        };
        record.check()?;
        Ok(record)
    }

    /// Refuses the name of the record of an order of the sources, and a field that the log adds itself. Every record passes here once more on its way to the log, since one can be made
    /// without [`new`](Self::new).
    pub(crate) fn check(&self) -> Result<(), serde_json::Error> {
        let name = self.name;
        if name == RANKING_RECORD {
            let refusal =
                format!("a record can't be called `{name}`: that is the one of an order of the sources of positions");
            return Err(serde::de::Error::custom(refusal));
        }
        let Some(taken) = RESERVED_FIELDS.iter().find(|field| self.fields.contains_key(**field)) else {
            return Ok(());
        };
        let refusal = format!("the record `{name}` can't have a field `{taken}`, which the log adds itself");
        Err(serde::de::Error::custom(refusal))
    }
}

/// What an [`Extension`] says of a run.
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

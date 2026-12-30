//! `brant` with fog. A flight or a trip whose config has a `[fog]` table loses the fixes of its GNSS receiver above some height.
//!
//! ```sh
//! cargo run --release -p brant-examples --example fog -- fly flight.toml
//! ```

use std::process::ExitCode;

// --8<-- [start:extension]
use brant_cli::extension::{Cause, Extension, ExtensionSummary, Participant, Record, RunStart, Step, Table};
use serde_json::{Map, json};
use strapdown::uom::si::length::meter;
use strapdown::{SensorSample, TangentPlane};

struct Fog;

impl Extension for Fog {
    fn name(&self) -> &'static str {
        "fog"
    }

    fn begin(&self, table: Table, start: &RunStart) -> Result<Box<dyn Participant>, Cause> {
        let begins_at_m = table.get("begins_at_m").and_then(toml::Value::as_float);
        Ok(Box::new(InFog {
            begins_at_m: begins_at_m.ok_or("begins_at_m: it has to be a number, such as 10.0")?,
            plane: start.plane,
            lost: 0,
        }))
    }
}

struct InFog {
    begins_at_m: f64,
    plane: TangentPlane,
    lost: u32,
}

impl Participant for InFog {
    fn step(&mut self, step: &mut Step<'_>) -> Result<(), Cause> {
        let height_m = -self.plane.to_local(&step.state.position).get::<meter>().z;
        if height_m < self.begins_at_m {
            return Ok(());
        }
        let all = step.events.len();
        step.events
            .retain(|event| !matches!(event.sample, SensorSample::Gnss(_)));
        if step.events.len() < all {
            self.lost = self.lost.saturating_add(1);
            step.records.push(Record::new("lost", &json!({"height_m": height_m}))?);
        }
        Ok(())
    }

    fn summary(&self) -> Option<ExtensionSummary> {
        Some(ExtensionSummary {
            text: format!("The fog took {} fixes.", self.lost),
            results: Map::from_iter([("lost".into(), self.lost.into())]),
        })
    }
}
// --8<-- [end:extension]

// --8<-- [start:main]
fn main() -> ExitCode {
    brant_cli::cli::run(Some(&Fog))
}
// --8<-- [end:main]

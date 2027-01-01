//! What this `brant` has besides that of everybody: the block for the filter, and the radio in the simulation.

use brant_cli::extension::{BlockKind, Cause, Extension, Participant, RunStart, Step, Table};
use rand_chacha::ChaCha12Rng;
use rand_core::SeedableRng;
use rand_distr::{Distribution, StandardNormal};
use ranging::{Range, RangeOffset};
use serde::Deserialize;
use serde_json::{Value, json};
use strapdown::uom::si::length::meter;
use strapdown::{Ecef, Micros, Position, SensorEvent, SensorSample, Vec3};

/// Beacons on the ground, and a radio on the vehicle that measures the distance to one after the other.
pub struct Beacons;

/// What `[beacons]` can have.
#[derive(Debug, Deserialize)]
#[serde(default, deny_unknown_fields)]
struct Settings {
    /// How far north, east and down of the start each beacon is, in metres.
    at_ned_m: Vec<[f64; 3]>,
    /// From one distance to the next, in seconds.
    interval_s: f64,
    /// The noise of a distance, as a standard deviation in metres.
    sigma_m: f64,
    /// How much too long the radio measures. The filter isn't told.
    offset_m: f64,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            at_ned_m: vec![
                [200.0, 0.0, 0.0],
                [0.0, 200.0, 0.0],
                [-100.0, -100.0, 0.0],
                [200.0, 200.0, 0.0],
            ],
            interval_s: 0.1,
            sigma_m: 0.3,
            offset_m: 4.0,
        }
    }
}

// --8<-- [start:extension]
impl Extension for Beacons {
    fn name(&self) -> &'static str {
        "beacons"
    }

    fn schema(&self) -> Option<Value> {
        let number = |default: f64, text: &str| json!({"type": "number", "default": default, "description": text});
        let usual = Settings::default();
        Some(json!({"type": "object", "additionalProperties": false, "properties": {
            "at_ned_m": {
                "type": "array",
                "items": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                "default": usual.at_ned_m,
                "description": "How far north, east and down of the start each beacon is, in metres.",
            },
            "interval_s": number(usual.interval_s, "From one distance to the next, in seconds."),
            "sigma_m": number(usual.sigma_m, "The noise of a distance, as a standard deviation in metres."),
            "offset_m": number(usual.offset_m, "How much too long the radio measures, in metres. The filter isn't told."),
        }}))
    }

    /// Lets a config have `[estimator.blocks.range_offset]`.
    fn blocks(&self) -> Vec<BlockKind> {
        let usual = RangeOffset::default();
        let schema = json!({"type": "object", "properties": {
            "start_m": {
                "type": "number",
                "default": usual.start_m,
                "description": "How far off a radio is that nobody has calibrated, as a standard deviation in metres.",
            },
            "walk_m_per_sqrt_s": {
                "type": "number",
                "default": usual.walk_m_per_sqrt_s,
                "description": "How far it wanders in a second, in metres.",
            },
        }});
        vec![BlockKind::new::<RangeOffset, 1>("range_offset").with_schema(schema)]
    }

    fn begin(&self, table: Table, start: &RunStart) -> Result<Box<dyn Participant>, Cause> {
        if start.plane.is_local() {
            return Err("the beacons need the Earth, and not a local frame".into());
        }
        let mut settings: Settings = table.try_into()?;
        if !start.has_errors {
            settings.offset_m = 0.0;
        }
        let interval = Micros::from_seconds(settings.interval_s).filter(|interval| interval.0 > 0);
        let beacon = |[north, east, down]: &[f64; 3]| {
            start
                .plane
                .to_ecef(&Vec3::north_east_down::<meter>(*north, *east, *down))
        };
        Ok(Box::new(Radio {
            beacons: settings.at_ned_m.iter().map(beacon).collect(),
            interval: interval.ok_or("interval_s: it has to be more than 0")?,
            next: Micros(0),
            turn: 0,
            random: ChaCha12Rng::seed_from_u64(start.seed),
            has_noise: start.has_errors,
            settings,
        }))
    }
}
// --8<-- [end:extension]

/// The radio in one flight.
struct Radio {
    beacons: Vec<Vec3<Ecef, Position>>,
    interval: Micros,
    next: Micros,
    /// The place in the list of the beacon that comes next.
    turn: usize,
    random: ChaCha12Rng,
    has_noise: bool,
    settings: Settings,
}

// --8<-- [start:sensor]
impl Participant for Radio {
    fn step(&mut self, step: &mut Step<'_>) -> Result<(), Cause> {
        if step.time < self.next {
            return Ok(());
        }
        self.next = Micros(step.time.0.saturating_add(self.interval.0));
        let Some(beacon) = self.beacons.get(self.turn) else {
            return Ok(());
        };
        self.turn = (self.turn + 1) % self.beacons.len();
        let noise: f64 = if self.has_noise {
            StandardNormal.sample(&mut self.random)
        } else {
            0.0
        };
        let distance = (step.state.position - *beacon).si().norm();
        let range = Range {
            beacon: *beacon,
            distance_m: distance + self.settings.offset_m + self.settings.sigma_m * noise,
            sigma_m: self.settings.sigma_m,
        };
        let sample = range.sample().ok_or("sigma_m: it has to be a number")?;
        step.events.push(SensorEvent {
            measured_at: step.time,
            available_at: step.time,
            sample: SensorSample::Custom(sample),
        });
        Ok(())
    }
}
// --8<-- [end:sensor]

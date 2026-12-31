//! Flies PX4 without GNSS on the positions of a computer beside it, which could have them from a camera. Here it simply knows the truth.
//!
//! ```sh
//! cargo run --release -p brant-compare --example position_from_outside -- <px4>/build/px4_sitl_default
//! ```

use std::error::Error;
use std::io::{self, Write as _};
use std::path::{Path, PathBuf};

use brant_cli::config::{FlightConfig, MissionConfig};
use brant_compare::CompareError;
use brant_compare::degradation::Degradation;
use brant_compare::px4::{Aboard, Companion, Px4, Setting};
use mavlink::dialects::common::{GLOBAL_POSITION_SENSOR_DATA, GlobalPositionFlags, GlobalPositionSrc, MavMessage};
use num_traits::ToPrimitive;
use strapdown::uom::si::angle::degree;
use strapdown::{Geodetic, Micros};

/// The number of the source, which PX4 has to know.
const SOURCE: u8 = 1;
/// The time from one position to the next. PX4 gives up a source that is silent for 5 s.
const INTERVAL: Micros = Micros(1_000_000);
/// How good the positions are, in metres.
const DEVIATION: f32 = 1.0;

/// A program that knows where the vehicle is.
struct Knowing {
    next: Micros,
}

impl Companion for Knowing {
    fn settings(&self) -> Vec<Setting> {
        let setting = |name, value: String, reason| Setting { name, value, reason };
        vec![
            setting("EKF2_AGP0_ID", SOURCE.to_string(), "the number of the source"),
            setting("EKF2_AGP0_CTRL", "1".to_owned(), "PX4 uses its positions"),
            setting("EKF2_AGP0_DELAY", "0".to_owned(), "they are as new as they can be"),
        ]
    }

    fn step(&mut self, aboard: &Aboard<'_>) -> Result<Vec<MavMessage>, CompareError> {
        if aboard.time < self.next {
            return Ok(Vec::new());
        }
        self.next = Micros(aboard.time.0.saturating_add(INTERVAL.0));
        let place = Geodetic::from_ecef(&aboard.truth.position)?;
        let ten_millionths = |angle: f64| (angle * 1e7).round().to_i32().unwrap_or_default();
        Ok(vec![MavMessage::GLOBAL_POSITION_SENSOR(GLOBAL_POSITION_SENSOR_DATA {
            target_system: 0,
            target_component: 0,
            id: SOURCE,
            time_usec: aboard.time.0,
            processing_time: 0,
            source: GlobalPositionSrc::GLOBAL_POSITION_SRC_VISION,
            flags: GlobalPositionFlags::empty(),
            lat: ten_millionths(place.latitude().get::<degree>()),
            lon: ten_millionths(place.longitude().get::<degree>()),
            alt_ellipsoid: f32::NAN,
            alt: f32::NAN,
            eph: DEVIATION,
            epv: f32::NAN,
        })])
    }
}

fn main() -> Result<(), Box<dyn Error>> {
    let build = std::env::args_os()
        .nth(1)
        .ok_or("the first argument has to be PX4's build folder")?;
    let comparisons = Path::new(env!("CARGO_MANIFEST_DIR")).join("comparisons");
    let config = FlightConfig::read(&comparisons.join("box.toml"))?;
    let mission = MissionConfig::read(&comparisons.join("box-mission.toml"))?;
    let degradation = Degradation {
        gnss_outage: Some(600.0),
        ..Degradation::default()
    };
    let px4 = Px4 {
        build: PathBuf::from(build),
        instance: 0,
    };
    let mut companion = Knowing { next: Micros(0) };
    let folder = Path::new("target").join("position-from-outside");
    let flight = px4.fly_with(&mut companion, &config, &mission, &degradation, 1, &folder)?;
    let largest = flight
        .estimates
        .iter()
        .map(|error| error.position.xy().norm())
        .fold(0.0, f64::max);
    let mut out = io::stdout().lock();
    writeln!(
        out,
        "PX4 was {largest:.1} m off at most, and touched the ground: {}",
        flight.contact.is_some()
    )?;
    flight
        .problems
        .iter()
        .try_for_each(|problem| writeln!(out, "{problem}"))?;
    Ok(())
}

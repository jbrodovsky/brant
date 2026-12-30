//! The landing figure, from the same seeded flight as `brant fly examples/demo/multirotor.toml`.

use std::io::{Write, stdout};
use std::path::Path;

use brant_cli::config::{FlightConfig, FlightSource, WindConfig};
use brant_cli::fly;
use brant_examples::figure::{FlightPoint, HeroFlight};
use brant_examples::{ExampleResult, wants_figure};
use strapdown::uom::si::length;
use strapdown::{Geodetic, TangentPlane};
use strapdown_cli::log::{LogItem, LogReader};

fn main() -> ExampleResult {
    demo().map(|_| ())
}

/// Runs the demo once, returning the measured outage error so the page claim can be tested.
fn demo() -> Result<f64, Box<dyn std::error::Error>> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mut config = FlightConfig::read(&root.join("examples/demo/multirotor.toml"))?;
    let mission = config.mission.as_mut().ok_or("demo has no mission")?;
    mission.file = root.join(&mission.file);
    config.output.folder = root.join("target/hero");
    let summary = fly::run(&config)?;
    let outage = summary.outage.ok_or("demo has no GNSS outage")?;
    let FlightSource::Simulator {
        wind: WindConfig::Steady {
            to_north_m_s,
            to_east_m_s,
        },
        ..
    } = config.source
    else {
        return Err("demo needs a simulated flight with a steady wind".into());
    };
    let track = track(&config.output.folder.join("flight.mcap"))?;
    let hero = HeroFlight {
        track: &track,
        outage_s: (outage.begin.0 as f64 * 1e-6)..(outage.end.0 as f64 * 1e-6),
        navigation_error_m: outage.position_error.get::<length::meter>(),
        wind_north_east_m_s: (to_north_m_s, to_east_m_s),
    };
    writeln!(
        stdout().lock(),
        "GNSS outage: {:.0}–{:.0} s; peak navigation error: {:.0} m",
        hero.outage_s.start,
        hero.outage_s.end,
        hero.navigation_error_m
    )?;
    if wants_figure() {
        hero.save()?;
    }
    Ok(hero.navigation_error_m)
}

/// Keep the truth at one-second intervals, plus the last record. The outage boundaries are whole seconds.
fn track(path: &Path) -> Result<Vec<FlightPoint>, Box<dyn std::error::Error>> {
    let mut plane = None;
    let mut points = Vec::new();
    let mut next = 0;
    let mut last = None;
    for record in LogReader::open(path)? {
        if let LogItem::Truth(truth) = record?.item {
            let plane = plane.get_or_insert(TangentPlane::new(Geodetic::from_ecef(&truth.state.position)?));
            let local = plane.to_local(&truth.state.position).get::<length::meter>();
            let point = FlightPoint {
                seconds: truth.time.0 as f64 * 1e-6,
                north_m: local.x,
                east_m: local.y,
            };
            if truth.time.0 >= next {
                points.push(point);
                next = next.saturating_add(1_000_000);
            }
            last = Some(point);
        }
    }
    if let Some(last) = last
        && points.last() != Some(&last)
    {
        points.push(last);
    }
    Ok(points)
}

#[cfg(test)]
mod tests {
    #[test]
    fn demo_still_matches_the_landing_figure_contract() {
        use brant_cli::config::{FlightConfig, FlightSource};
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let config = FlightConfig::read(&root.join("examples/demo/multirotor.toml")).unwrap();
        let FlightSource::Simulator { gnss_outage, seed, .. } = config.source else {
            panic!("demo must be simulated");
        };
        let outage = gnss_outage.unwrap();
        assert_eq!((outage.begin_s, outage.duration_s, seed), (100.0, 30.0, 1));
        // Run the actual flight too: a guessed error cannot satisfy this check.
        assert_eq!(super::demo().unwrap().round(), 32.0);
    }
}

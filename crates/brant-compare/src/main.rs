//! The `brant-compare` program.

use std::error::Error;
use std::fs;
use std::io::{self, Write};
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::Mutex;
use std::sync::atomic::{AtomicU64, Ordering};
use std::thread;

use brant_cli::config::{FlightConfig, MissionConfig};
use brant_compare::degradation::Degradation;
use brant_compare::px4::{Px4, settings};
use brant_compare::report::{ScoredFlight, csv, summary, track_csv};
use brant_compare::route::Route;
use brant_compare::{CompareError, brant};
use clap::Parser;

/// How many PX4 can run at once: that is how many ports it has for this.
const MOST_JOBS: u8 = 10;

/// Flies one mission with Brant and with PX4, in the same simulated world with the same seeds, and compares them.
#[derive(Debug, Parser)]
#[command(name = "brant-compare", version)]
struct Arguments {
    /// The config file, as for `brant fly`. It needs the multirotor and a `[mission]`. What it says of the estimator, the
    /// guidance and the controller is for Brant.
    config: PathBuf,
    /// The folder in which PX4 was built, `build/px4_sitl_default` of its source.
    #[arg(long, value_name = "FOLDER")]
    px4: PathBuf,
    /// How many flights each autopilot makes. Their seeds are 1, 2, 3 and so on.
    #[arg(long, default_value_t = 1)]
    seeds: u64,
    /// How many flights to simulate at once.
    #[arg(long, default_value_t = 1, value_parser = clap::value_parser!(u8).range(1..=i64::from(MOST_JOBS)))]
    jobs: u8,
    #[command(flatten)]
    degradation: Degradation,
    /// The folder for the results and the logs.
    #[arg(short, long, default_value = "target/compare")]
    output: PathBuf,
}

fn main() -> ExitCode {
    let arguments = Arguments::parse();
    match compare(&arguments) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            let _ = writeln!(io::stderr().lock(), "error: {error}");
            ExitCode::FAILURE
        }
    }
}

fn compare(arguments: &Arguments) -> Result<(), Box<dyn Error>> {
    let config = arguments.degradation.apply(&FlightConfig::read(&arguments.config)?)?;
    let case = arguments.degradation.name();
    let source = config
        .mission
        .as_ref()
        .ok_or(CompareError::Mission("the config names no `[mission]`"))?;
    let mission = MissionConfig::read(&source.file)?;
    let route = Route::new(&mission)?;
    fs::create_dir_all(&arguments.output)?;

    let flights = fly_all(arguments, &config, &mission, &route)?;
    fs::write(arguments.output.join("flights.csv"), csv(&case, &flights))?;
    let summary = summary(&case, &flights);
    fs::write(arguments.output.join("summary.md"), &summary)?;
    let mut out = io::stdout().lock();
    writeln!(out, "{summary}")?;
    for scored in flights.iter().filter(|scored| !scored.is_good()) {
        let problems = scored.flight.problems.join("; ");
        let flight = &scored.flight;
        writeln!(out, "{} with seed {}: {problems}", flight.contender, flight.seed)?;
        if !scored.score.is_finished {
            writeln!(out, "    It didn't come to the end of its mission.")?;
        }
    }
    for scored in flights.iter().filter(|scored| !scored.flight.warnings.is_empty()) {
        let flight = &scored.flight;
        let warnings = flight.warnings.join("; ");
        writeln!(out, "{} with seed {} warned: {warnings}", flight.contender, flight.seed)?;
    }
    writeln!(out, "\nPX4 flies with its own settings for the x500, but for these:")?;
    for setting in settings(&config) {
        writeln!(out, "    {} = {}: {}", setting.name, setting.value, setting.reason)?;
    }
    Ok(())
}

/// All flights, first those of Brant and then those of PX4, each in the order of their seeds.
fn fly_all(
    arguments: &Arguments,
    config: &FlightConfig,
    mission: &MissionConfig,
    route: &Route,
) -> Result<Vec<ScoredFlight>, CompareError> {
    let next_seed = AtomicU64::new(1);
    let results = Mutex::new(Vec::new());
    thread::scope(|scope| {
        for instance in 0..arguments.jobs {
            let (next_seed, results) = (&next_seed, &results);
            scope.spawn(move || {
                let px4 = Px4 {
                    build: arguments.px4.clone(),
                    instance,
                };
                loop {
                    let seed = next_seed.fetch_add(1, Ordering::Relaxed);
                    if seed > arguments.seeds {
                        break;
                    }
                    let pair = fly_both(&px4, config, mission, route, seed, arguments);
                    let has_failed = pair.is_err();
                    // Nobody panics while they hold it.
                    if let Ok(mut results) = results.lock() {
                        results.push(pair);
                    }
                    if has_failed {
                        // The others stop after their flights.
                        next_seed.store(arguments.seeds.saturating_add(1), Ordering::Relaxed);
                    }
                }
            });
        }
    });
    let pairs = results.into_inner().unwrap_or_default();
    let mut flights = Vec::new();
    for pair in pairs {
        flights.extend(pair?);
    }
    flights.sort_by_key(|scored| (scored.flight.contender.to_string(), scored.flight.seed));
    Ok(flights)
}

fn fly_both(
    px4: &Px4,
    config: &FlightConfig,
    mission: &MissionConfig,
    route: &Route,
    seed: u64,
    arguments: &Arguments,
) -> Result<[ScoredFlight; 2], CompareError> {
    let degradation = &arguments.degradation;
    let folder = |name: &str| arguments.output.join(format!("{name}-{seed}"));
    let by_brant = brant::fly(config, degradation, seed, &folder("brant"))?;
    let by_px4 = px4.fly(config, mission, degradation, seed, &folder("px4"))?;
    for flight in [&by_brant, &by_px4] {
        let name = flight.contender.to_string().to_lowercase();
        fs::write(folder(&name).join("track.csv"), track_csv(flight))?;
    }
    Ok([by_brant, by_px4].map(|flight| ScoredFlight::new(route, flight)))
}

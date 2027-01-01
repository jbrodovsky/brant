//! What a single run says of the filter of a vehicle.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use brant_cli::consistency::consistency;
use brant_cli::covariance::{error_budget, observe, section_of};
use brant_cli::study::{StudyConfig, StudyError};
use serde_json::Value;

/// A config in a folder of its own, made from an example.
fn config(name: &str, example: &str, changes: &[(&str, &str)]) -> PathBuf {
    let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    let mut text = fs::read_to_string(examples.join(example)).unwrap();
    for (from, to) in changes {
        assert!(text.contains(from), "{from}");
        text = text.replacen(from, to, 1);
    }
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("covariance").join(name);
    fs::create_dir_all(&folder).unwrap();
    let path = folder.join("config.toml");
    fs::write(&path, text).unwrap();
    path
}

fn read(name: &str, example: &str, changes: &[(&str, &str)]) -> StudyConfig {
    StudyConfig::read(&config(name, example, changes)).unwrap()
}

/// The boat, whose mission is in a file of its own.
fn trip(name: &str) -> StudyConfig {
    let mission = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/sail-mission.toml");
    let mission = mission.to_str().unwrap().replace('\\', "/");
    read(name, "sail.toml", &[("examples/sail-mission.toml", &mission)])
}

/// The errors that the arithmetic of the filter promises from one flight are those that many flights have.
#[test]
fn the_budget_of_one_flight_is_what_many_flights_show() {
    let flight = read("many", "multirotor.toml", &[]);
    let budget = error_budget(&flight).unwrap();
    let study = consistency(&flight, 10).unwrap();
    let many = study.over_the_run().unwrap().errors;
    let count = budget.moments.len() as f64;
    let rms = |number: fn(&strapdown_cli::simulation::Parts) -> f64| {
        let sum: f64 = budget
            .moments
            .iter()
            .map(|moment| number(&moment.deviations).powi(2))
            .sum();
        (sum / count).sqrt()
    };
    let velocity = rms(|parts| parts.velocity) / many.velocity.value;
    let position = rms(|parts| parts.horizontal.hypot(parts.height)) / many.position.value;
    assert!((0.7..1.4).contains(&velocity), "{velocity} {budget}{study}");
    assert!((0.7..1.4).contains(&position), "{position} {budget}{study}");
}

/// Each moment says where all of the variance comes from, and a sensor has the section of the config that sets it.
#[test]
fn the_shares_of_each_moment_are_all_of_it() {
    for (name, vehicle) in [
        ("flight", read("shares", "fixed-wing.toml", &[])),
        ("trip", trip("shares-trip")),
    ] {
        let budget = error_budget(&vehicle).unwrap();
        assert!(
            (50..=110).contains(&budget.moments.len()),
            "{name}: {}",
            budget.moments.len()
        );
        for moment in &budget.moments {
            let whole: f64 = moment.sources.iter().map(|share| share.parts.velocity).sum();
            assert!((whole - 1.0).abs() < 1e-6, "{name}: {whole}");
            for share in &moment.sources {
                assert!(
                    section_of(share.source).is_some()
                        || share.source == "wind"
                        || share.source.ends_with("at the start"),
                    "{}",
                    share.source
                );
            }
        }
    }
}

/// Without a magnetometer, only the turns and the changes of speed show the heading.
#[test]
fn the_way_shows_what_no_sensor_measures() {
    let with = observe(&read("with-mag", "multirotor.toml", &[])).unwrap();
    let without = observe(&read("without-mag", "multirotor.toml", &[("[sensors.mag]", "")])).unwrap();
    let places = &without.places;
    assert_eq!(places.len(), without.report.times_s.len());
    let farthest = places
        .iter()
        .map(|place| place.ned_m[0].hypot(place.ned_m[1]))
        .fold(0.0, f64::max);
    assert!((50.0..1000.0).contains(&farthest), "{farthest}");
    let (with, without) = (with.report, without.report);
    let left = |report: &strapdown_cli::simulation::ObservabilityReport| {
        let heading = report.states.iter().find(|state| state.name() == "attitude down");
        heading.unwrap().left_at_the_end()
    };
    assert!(left(&without) > left(&with), "{with}{without}");
    assert!(without.parts_of_the_way.len() > 2, "{without}");
    assert!(observe(&trip("observe-trip")).is_ok());
}

/// The planar filter of a robot has no such analysis, and the reason says what does work.
#[test]
fn a_robot_is_told_why_not() {
    let drive = read("drive", "drive.toml", &[]);
    for error in [observe(&drive).unwrap_err(), error_budget(&drive).unwrap_err()] {
        assert!(matches!(error, StudyError::OtherFilter));
        assert!(error.to_string().contains("brant doctor consistency"), "{error}");
    }
}

/// The commands print the tables, and write the numbers of each moment as JSON.
#[test]
fn the_commands_write_what_they_print() {
    let path = config("commands", "multirotor.toml", &[("target/multirotor", "never-written")]);
    let folder = path.parent().unwrap();
    let run = |arguments: &[&str]| {
        let run = Command::new(env!("CARGO_BIN_EXE_brant"))
            .current_dir(folder)
            .arg("doctor")
            .args(arguments)
            .output()
            .unwrap();
        (
            run.status.success(),
            String::from_utf8(run.stdout).unwrap(),
            String::from_utf8(run.stderr).unwrap(),
        )
    };
    let json = |file: &str| -> Value { serde_json::from_slice(&fs::read(folder.join(file)).unwrap()).unwrap() };

    let (is_fine, text, problem) = run(&["budget", "config.toml", "--over-time", "--json", "budget.json"]);
    assert!(is_fine && text.contains("gyroscope noise"), "{text}{problem}");
    let budget = json("budget.json");
    let moment = &budget["moments"][20];
    assert!(moment["real"]["horizontal_m"].as_f64().unwrap() > 0.0, "{moment}");
    let sources = moment["sources"].as_array().unwrap();
    let gnss = sources
        .iter()
        .find(|source| source["source"] == "GNSS position noise")
        .unwrap();
    assert_eq!(gnss["section"], "sensors.gnss");
    assert!(gnss["share"]["horizontal"].as_f64().unwrap() > 0.0);

    let (is_fine, text, problem) = run(&["observe", "config.toml", "--json", "observe.json"]);
    assert!(
        is_fine && text.contains("what the measurements show"),
        "{text}{problem}"
    );
    let report = json("observe.json");
    assert_eq!(report["format"], 1);
    assert_ne!(report["states"].as_array().unwrap().len(), 0);
    assert_eq!(
        report["places"].as_array().unwrap().len(),
        report["times_s"].as_array().unwrap().len()
    );

    let (is_fine, _, problem) = run(&["budget", "config.toml", "--over-time", "--runs", "3"]);
    assert!(!is_fine && problem.contains("--runs"), "{problem}");
    assert!(!folder.join("never-written").exists());
}

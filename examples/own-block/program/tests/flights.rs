//! Flights of `beacons.toml`, which loses GNSS after 20 s.

// Says that the helpers are test code too.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use serde_json::Value;
use strapdown_cli::log::{LogItem, LogReader};

const CONFIG: &str = include_str!("../../beacons.toml");

/// Runs this `brant`, and returns what it wrote as JSON.
fn brant(folder: &Path, config: &str, more: &[&str]) -> Value {
    fs::create_dir_all(folder).unwrap();
    let [path, json] = ["flight.toml", "results.json"].map(|name| folder.join(name));
    fs::write(&path, config).unwrap();
    let mut command = Command::new(env!("CARGO_BIN_EXE_brant"));
    let command = command.arg("fly").arg(&path).arg("--json").arg(&json);
    let done = command.args(more).output().unwrap();
    assert!(done.status.success(), "{}", String::from_utf8_lossy(&done.stderr));
    serde_json::from_slice(&fs::read(json).unwrap()).unwrap()
}

fn folder(name: &str) -> PathBuf {
    Path::new(env!("CARGO_TARGET_TMPDIR")).join(name)
}

/// How far off the position was at most without GNSS, in metres, if the filter has this `role` for the offset.
fn largest_error(role: &str, seed: u32) -> f64 {
    let folder = folder(&format!("{role}_{seed}"));
    let config = CONFIG
        .replace("seed = 1", &format!("seed = {seed}"))
        .replace("start_m = 5.0", &format!("start_m = 5.0\nrole = \"{role}\""));
    let flown = folder.join("flown");
    let results = brant(&folder, &config, &["--output", flown.to_str().unwrap()]);
    results["outage"]["position_error_largest_m"].as_f64().unwrap()
}

#[test]
fn the_state_is_what_makes_the_distances_of_use() {
    for seed in 1..=4 {
        let errors = ["estimated", "considered", "left_out"].map(|role| largest_error(role, seed));
        println!("{seed}: {errors:?}");
        let [estimated, considered, left_out] = errors;
        assert!(estimated < 2.0, "{seed}: {errors:?}");
        assert!(
            considered > 2.0 * estimated && left_out > 2.0 * considered,
            "{seed}: {errors:?}"
        );
    }
}

/// What the navigation said, and what became of each measurement.
fn navigation(log: &Path) -> [Vec<String>; 2] {
    let mut said = [Vec::new(), Vec::new()];
    let [solutions, reports] = &mut said;
    for record in LogReader::open(log).unwrap() {
        match record.unwrap().item {
            LogItem::Solution { solution, .. } => solutions.push(format!("{solution:?}")),
            LogItem::Report { report, .. } => reports.push(format!("{report:?}")),
            _ => {}
        }
    }
    said
}

#[test]
fn a_replay_with_the_same_config_gives_the_same_navigation() {
    let folder = folder("replay");
    let [flown, again] = ["flown", "again"].map(|name| folder.join(name));
    brant(&folder, CONFIG, &["--output", flown.to_str().unwrap()]);
    let log = flown.join("flight.mcap");
    let replay = ["--replay", log.to_str().unwrap(), "--output", again.to_str().unwrap()];
    brant(&folder, CONFIG, &replay);
    let first = navigation(&log);
    assert!(first[1].iter().any(|item| item.contains("Position(SourceId(20))")));
    assert!(first == navigation(&again.join("replay.mcap")));
}

/// What `brant doctor` with this `study` and `more` makes of the flight, as JSON.
fn doctor(study: &str, more: &[&str]) -> Value {
    let folder = folder(study);
    fs::create_dir_all(&folder).unwrap();
    let [config, json] = ["flight.toml", "results.json"].map(|name| folder.join(name));
    fs::write(&config, CONFIG).unwrap();
    let mut command = Command::new(env!("CARGO_BIN_EXE_brant"));
    let command = command.args(["doctor", study]).arg(&config).arg("--json").arg(&json);
    let done = command.args(more).output().unwrap();
    assert!(done.status.success(), "{}", String::from_utf8_lossy(&done.stderr));
    serde_json::from_slice(&fs::read(json).unwrap()).unwrap()
}

#[test]
fn the_studies_have_the_radio_in_every_run() {
    let budget = doctor("budget", &["--runs", "2"]);
    let parts = budget["parts"].as_array().unwrap();
    let radio = parts.iter().find(|part| part["source"] == "extension").unwrap();
    // Nobody finds the way for 50 s without GNSS, unless the distances are there.
    assert!(budget["whole_m"].as_f64().unwrap() < 5.0, "{budget}");
    assert!(radio["alone_m"].as_f64().unwrap() > 0.0, "{budget}");
}

#[test]
fn the_flight_shows_the_state() {
    let observed = doctor("observe", &[]);
    let offset = observed["states"].as_array().unwrap().last().unwrap();
    assert_eq!(offset["block"], "range offset", "{offset}");
    let left = offset["left"].as_array().unwrap().last().unwrap();
    assert!(left.as_f64().unwrap() < 0.1, "{offset}");
}

#[test]
fn the_report_of_the_filter_says_what_shows_the_state() {
    let folder = folder("states");
    fs::create_dir_all(&folder).unwrap();
    let [config, json] = ["flight.toml", "states.json"].map(|name| folder.join(name));
    fs::write(&config, CONFIG).unwrap();
    let mut command = Command::new(env!("CARGO_BIN_EXE_brant"));
    let command = command.args(["doctor", "states"]).arg(&config).arg("--json").arg(&json);
    let done = command.output().unwrap();
    assert!(done.status.success(), "{}", String::from_utf8_lossy(&done.stderr));
    let report: Value = serde_json::from_slice(&fs::read(json).unwrap()).unwrap();
    let filter = &report["filters"][0];
    let offset = &filter["states"].as_array().unwrap().last().unwrap()["index"];
    let measurements = filter["measurements"].as_array().unwrap();
    let shows_it = |measurement: &&Value| measurement["shows"].as_array().unwrap().contains(offset);
    let names: Vec<_> = measurements
        .iter()
        .filter(shows_it)
        .map(|measurement| &measurement["name"])
        .collect();
    assert_eq!(names, ["custom"]);
}

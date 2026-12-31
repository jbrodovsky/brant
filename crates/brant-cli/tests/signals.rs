//! What a log has about the control loops, for a program that shows them while the vehicle runs.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::{Path, PathBuf};

use brant_cli::config::{
    ControllerConfig, DriveFile, FlightConfig, MissionSource, SailConfig, SignalsConfig, VehicleKind,
};
use brant_cli::drive::{self, DriveConfig};
use brant_cli::signals::{loops_fields, loops_of};
use brant_cli::{fly, sail};
use serde_json::{Map, Value};
use strapdown_cli::log::{LogItem, LogReader};

/// A little way, 10 m above the start.
const MISSION: &str = r#"
[[item]]
kind = "take-off"
height_m = 10.0
[[item]]
kind = "waypoint"
north_m = 20.0
east_m = 0.0
height_m = 10.0
[[item]]
kind = "land"
"#;

fn folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("signals").join(name);
    if folder.exists() {
        fs::remove_dir_all(&folder).unwrap();
    }
    fs::create_dir_all(&folder).unwrap();
    fs::write(folder.join("mission.toml"), MISSION).unwrap();
    folder
}

fn example(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples").join(name)
}

/// The fields of the `/extra/loops` and of all `/extra/signals` in a log, each with its time in microseconds, and all other items.
struct Log {
    loops: Vec<(u64, Map<String, Value>)>,
    signals: Vec<(u64, Map<String, Value>)>,
    others: Vec<LogItem>,
}

impl Log {
    fn read(path: &Path) -> Self {
        let mut log = Self {
            loops: Vec::new(),
            signals: Vec::new(),
            others: Vec::new(),
        };
        for record in LogReader::open(path).unwrap() {
            match record.unwrap().item {
                LogItem::Extra { name, time, fields } if name == "loops" => log.loops.push((time.0, fields)),
                LogItem::Extra { name, time, fields } if name == "signals" => log.signals.push((time.0, fields)),
                other => log.others.push(other),
            }
        }
        log
    }

    /// The name of each loop, and whether it is a diagram.
    fn names(&self) -> Vec<(String, bool)> {
        let [(_, record)] = self.loops.as_slice() else {
            panic!("{} records of the loops", self.loops.len());
        };
        assert_eq!(record["version"], 1);
        let loops = record["loops"].as_array().unwrap();
        loops
            .iter()
            .map(|shown| (shown["name"].as_str().unwrap().to_owned(), !shown["diagram"].is_null()))
            .collect()
    }

    /// It has the loops that the `example` shows without a run.
    fn check_loops(&self, example_name: &str, change: &[(&str, &str)]) {
        let mut text = fs::read_to_string(example(example_name)).unwrap();
        for (old, new) in change {
            assert!(text.contains(old), "{old}");
            text = text.replace(old, new);
        }
        let path = folder("shown").join(example_name);
        fs::write(&path, text).unwrap();
        let shown = Value::Object(loops_fields(&loops_of(&path).unwrap()));
        let (_, record) = self.loops.first().unwrap();
        assert_eq!(
            (&record["version"], &record["loops"]),
            (&shown["version"], &shown["loops"])
        );
    }

    /// Each loop that is a diagram once had a signal for every node that a wire with a value starts at, and no other. All of
    /// them could be read.
    fn check_signals(&self) {
        let mut seen = BTreeMap::<&str, BTreeSet<&str>>::new();
        for (_, record) in &self.signals {
            for (name, signals) in record["loops"].as_object().unwrap() {
                let signals = signals.as_object().unwrap();
                seen.entry(name).or_default().extend(signals.keys().map(String::as_str));
                check_values(&Value::Object(signals.clone()));
            }
        }
        let (_, record) = self.loops.first().unwrap();
        for shown in record["loops"].as_array().unwrap() {
            let name = shown["name"].as_str().unwrap();
            let Some(nodes) = shown["diagram"]["nodes"].as_array() else {
                assert!(!seen.contains_key(name), "{name}");
                continue;
            };
            let has_signal =
                |node: &&Value| !["output", "constant", "parameter"].contains(&node["kind"].as_str().unwrap());
            let expected = nodes.iter().filter(has_signal);
            let expected: BTreeSet<_> = expected.map(|node| node["name"].as_str().unwrap()).collect();
            assert_eq!(seen.get(name), Some(&expected), "{name}");
        }
    }
}

/// No part of a signal is still as Rust prints it.
fn check_values(value: &Value) {
    match value {
        Value::Array(items) => items.iter().for_each(check_values),
        Value::Object(fields) => fields.values().for_each(check_values),
        Value::String(text) => assert!(text.chars().all(char::is_alphanumeric), "{text}"),
        _ => {}
    }
}

fn names(expected: &[(&str, bool)]) -> Vec<(String, bool)> {
    expected
        .iter()
        .map(|(name, drawn)| ((*name).to_owned(), *drawn))
        .collect()
}

fn mission(vehicle: VehicleKind, controller: ControllerConfig, name: &str) -> FlightConfig {
    let example_name = match vehicle {
        VehicleKind::Multirotor => "multirotor.toml",
        VehicleKind::FixedWing => "fixed-wing.toml",
    };
    let mut config = FlightConfig::read(&example(example_name)).unwrap();
    config.controller = controller;
    config.output.folder = folder(name);
    if vehicle == VehicleKind::Multirotor {
        config.leg.clear();
        config.mission = Some(MissionSource {
            file: config.output.folder.join("mission.toml"),
        });
    }
    config
}

#[test]
fn a_mission_with_its_signals_is_the_same_mission() {
    let mut config = mission(VehicleKind::Multirotor, ControllerConfig::PID, "multirotor");
    fly::run(&config).unwrap();
    let path = config.output.folder.join("flight.mcap");
    let without = Log::read(&path);
    assert!(without.loops.is_empty() && without.signals.is_empty());

    config.signals = Some(SignalsConfig { rate_hz: 20.0 });
    fly::run(&config).unwrap();
    let with = Log::read(&path);
    assert_eq!(with.others, without.others);

    let expected = [
        ("path", true),
        ("position", true),
        ("position.against_wind", true),
        ("attitude", true),
        ("allocation", false),
    ];
    assert_eq!(with.names(), names(&expected));
    with.check_loops("multirotor.toml", &[("kind = \"geometric\"", "kind = \"pid\"")]);
    with.check_signals();
    let times: Vec<_> = with.signals.iter().map(|(time, _)| *time).collect();
    // The steps are 4 ms apart, so 50 ms are 12 or 13 of them.
    assert!(
        times
            .windows(2)
            .all(|pair| [48_000, 52_000].contains(&(pair[1] - pair[0])))
    );
}

#[test]
fn a_fixed_wing_shows_the_loop_in_its_loop_and_that_its_controller_is_no_diagram() {
    let mut config = mission(VehicleKind::FixedWing, ControllerConfig::GEOMETRIC, "fixed_wing");
    config.signals = Some(SignalsConfig { rate_hz: 5.0 });
    fly::run(&config).unwrap();
    let log = Log::read(&config.output.folder.join("flight.mcap"));
    let expected = [
        ("path", true),
        ("motion", true),
        ("motion.energy", true),
        ("attitude", false),
        ("allocation", false),
    ];
    assert_eq!(log.names(), names(&expected));
    log.check_loops("fixed-wing.toml", &[("kind = \"pid\"", "kind = \"geometric\"")]);
    log.check_signals();
}

#[test]
fn a_boat_shows_how_it_steers() {
    let mut config = SailConfig::read(&example("sail.toml")).unwrap();
    config.output.folder = folder("boat");
    config.mission = Some(MissionSource {
        file: config.output.folder.join("mission.toml"),
    });
    config.signals = Some(SignalsConfig { rate_hz: 5.0 });
    sail::run(&config).unwrap();
    let log = Log::read(&config.output.folder.join("sail.mcap"));
    let expected = [
        ("path", true),
        ("motion", false),
        ("steering", true),
        ("allocation", false),
    ];
    assert_eq!(log.names(), names(&expected));
    log.check_loops("sail.toml", &[]);
    log.check_signals();
}

#[test]
fn a_robot_shows_that_its_law_is_no_diagram() {
    let file = DriveFile::read(&example("drive.toml")).unwrap();
    let mut config = DriveConfig::try_from(&file).unwrap();
    config.output.folder = folder("robot");
    config.signals = Some(SignalsConfig { rate_hz: 5.0 });
    drive::run(&config).unwrap();
    let log = Log::read(&config.output.folder.join("drive.mcap"));
    let expected = [
        ("path", true),
        ("motion", false),
        ("steering", false),
        ("allocation", false),
    ];
    assert_eq!(log.names(), names(&expected));
    log.check_loops("drive.toml", &[]);
}

#[test]
fn a_rate_that_can_not_be_used_is_refused_before_the_flight() {
    let mut config = mission(VehicleKind::Multirotor, ControllerConfig::PID, "bad_rate");
    config.signals = Some(SignalsConfig { rate_hz: 0.0 });
    let problem = fly::run(&config).unwrap_err().to_string();
    assert!(
        problem.contains("[signals]") && problem.contains("rate_hz"),
        "{problem}"
    );
}

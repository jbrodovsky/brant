//! What an error budget says, against flights in which the errors are truly smaller.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use brant_cli::budget::{self, Budget, BudgetConfig, BudgetError, Measure, Part};
use brant_cli::config::{FlightConfig, FlightSource, LegConfig, OutageConfig, SensorsConfig};
use brant_cli::fly::ErrorSource;
use serde_json::Value;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;

/// The multirotor of the examples on one straight leg, with no GNSS for 15 s of it. Its gyroscope is so noisy that this
/// costs the most, and the estimator knows.
fn flight() -> FlightConfig {
    let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    let mut config = FlightConfig::read(&examples.join("multirotor.toml")).unwrap();
    config.leg = vec![LegConfig::Line {
        north_m: 300.0,
        east_m: 0.0,
        height_m: 260.0,
        speed_m_s: 5.0,
    }];
    let FlightSource::Simulator { gnss_outage, .. } = &mut config.source else {
        panic!("expected simulator source");
    };
    *gnss_outage = Some(OutageConfig {
        begin_s: 20.0,
        duration_s: 15.0,
    });
    config.sensors = Some(with_gyro_noise(&config, 0.02));
    config.estimator.gyro_noise_rad_s_per_sqrt_hz = Some(0.02);
    config
}

fn with_gyro_noise(config: &FlightConfig, noise: f64) -> SensorsConfig {
    let mut sensors = config.sensors_on_board();
    sensors.imu.first_mut().unwrap().gyro_noise_rad_s_per_sqrt_hz = Some(noise);
    sensors
}

/// The budget says what a better gyroscope would bring, and then the flights have one.
#[test]
fn the_gain_that_it_promises_for_a_better_sensor_is_the_one_that_comes() {
    let config = flight();
    let told = budget::run(&config, 8).unwrap();
    let gyro = told.parts[0];
    assert_eq!(gyro.source, ErrorSource::GyroNoise, "{told}");
    assert_eq!(told.measure, Measure::LargestInOutage);
    assert!(told.left_over().abs() < 0.3, "{told}");
    assert!(told.without_any < 0.1 * told.whole, "{told}");

    let better = FlightConfig {
        sensors: Some(with_gyro_noise(&config, 0.01)),
        ..config
    };
    let better = budget::run(&better, 8).unwrap();
    let promised = told.whole_with(&gyro, 0.5);
    assert!(promised < 0.8 * told.whole, "{told}");
    assert!((better.whole / promised).value - 1.0 < 0.2, "{told}\n{better}");
    assert!((better.whole / promised).value - 1.0 > -0.2, "{told}\n{better}");
}

#[test]
fn a_sensor_that_is_not_on_board_costs_nothing() {
    let mut config = flight();
    config.sensors = Some(SensorsConfig {
        baro: None,
        mag: None,
        ..config.sensors_on_board()
    });
    (config.estimator.baro, config.estimator.mag) = (false, false);
    config.estimator.baro_bias_walk_m_per_sqrt_h = None;
    config.estimator.mag_bias_walk_ut_per_sqrt_h = None;
    let budget = budget::run(&config, 1).unwrap();
    let is_there = |source| budget.parts.iter().any(|part| part.source == source);
    assert!(!is_there(ErrorSource::Baro) && !is_there(ErrorSource::Mag), "{budget}");
    assert!(is_there(ErrorSource::Gnss) && is_there(ErrorSource::Start), "{budget}");
}

#[test]
fn what_can_not_be_compared_is_refused() {
    let config = flight();
    assert!(matches!(budget::run(&config, 0), Err(BudgetError::NoRuns)));
    let mut commanded = config.clone();
    commanded.mavlink = Some(toml::from_str("").unwrap());
    assert!(matches!(budget::run(&commanded, 1), Err(BudgetError::GroundStation)));
    let mut unusable = config;
    let FlightSource::Simulator { start, .. } = &mut unusable.source else {
        panic!("expected simulator source");
    };
    start.as_mut().unwrap().height_m = f64::NAN;
    let error = budget::run(&unusable, 1).unwrap_err().to_string();
    assert!(error.contains("height_m"), "{error}");
}

/// Its error over the flight would be another number than the one that was asked for.
#[test]
fn a_flight_that_is_over_before_its_outage_is_refused() {
    let mut config = flight();
    let FlightSource::Simulator { gnss_outage, .. } = &mut config.source else {
        panic!("expected simulator source");
    };
    *gnss_outage = Some(OutageConfig {
        begin_s: 1_000.0,
        duration_s: 15.0,
    });
    let error = budget::run(&config, 1).unwrap_err();
    assert!(
        matches!(error, BudgetError::OutageNotReached { seed: 1, .. }),
        "{error}"
    );
}

#[test]
fn the_command_says_why_there_is_no_budget() {
    let config = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/multirotor.toml");
    let output = Command::new(env!("CARGO_BIN_EXE_brant"))
        .args(["doctor", "budget", "--runs", "0"])
        .arg(config)
        .output()
        .unwrap();
    assert!(!output.status.success());
    let said = String::from_utf8(output.stderr).unwrap();
    assert!(said.contains("at least one run"), "{said}");
}

fn new_folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("budget").join(name);
    if folder.exists() {
        fs::remove_dir_all(&folder).unwrap();
    }
    fs::create_dir_all(&folder).unwrap();
    folder
}

const SHORT_FLIGHT: &str = r#"
[source]
kind = "simulator"
seed = 1
date = 2026-06-21

[source.start]
latitude_deg = 45.0
longitude_deg = 10.0
height_m = 250.0
course_deg = 0.0

[vehicle]
kind = "multirotor"

[estimator]
kind = "ekf"

[guidance]
kind = "line-of-sight"

[controller]
kind = "geometric"

[[leg]]
kind = "line"
north_m = 80.0
east_m = 0.0
height_m = 250.0
speed_m_s = 5.0

[output]
folder = "out-flight"
"#;

const SHORT_SAIL_MISSION: &str = r#"
[[item]]
kind = "take-off"
height_m = 10.0
[[item]]
kind = "waypoint"
north_m = 20.0
east_m = 0.0
height_m = 10.0
[[item]]
kind = "loiter"
seconds = 5.0
radius_m = 20.0
[[item]]
kind = "return"
[[item]]
kind = "land"
"#;

const SHORT_SAIL: &str = r#"
[source]
kind = "simulator"
seed = 3
date = 2026-06-21

[source.start]
latitude_deg = 45.6
longitude_deg = 10.65
height_m = 112.0
course_deg = 0.0

[source.current]
to_north_m_s = 0.0
to_east_m_s = 0.2

[vehicle]
kind = "two-propellers"

[estimator]
kind = "ekf"
baro = true
mag = true

[guidance]
kind = "integral-line-of-sight"

[mission]
file = "sail-mission.toml"

[output]
folder = "out-sail"
"#;

#[test]
fn doctor_budget_runs_flight_config_and_writes_json() {
    let folder = new_folder("cli-flight");
    let flight_path = folder.join("flight.toml");
    fs::write(&flight_path, SHORT_FLIGHT).unwrap();

    let output = Command::new(env!("CARGO_BIN_EXE_brant"))
        .args([
            "doctor",
            "budget",
            "flight.toml",
            "--runs",
            "2",
            "--json",
            "flight-budget.json",
        ])
        .current_dir(&folder)
        .output()
        .unwrap();
    assert!(output.status.success(), "{}", String::from_utf8_lossy(&output.stderr));
    let json: Value = serde_json::from_str(&fs::read_to_string(folder.join("flight-budget.json")).unwrap()).unwrap();
    assert_eq!(json["format"], 1);
    assert_eq!(json["first_seed"], 1);
    assert_eq!(json["runs"], 2);
    assert_eq!(json["measure"], "over_flight");
    assert!(json["whole_m"].as_f64().unwrap() > 0.0);
    assert!(json["without_any_m"].as_f64().is_some());
    assert!(json["left_over_share"].as_f64().is_some());
    let parts = json["parts"].as_array().unwrap();
    assert!(parts.iter().any(|part| part["source"] == "start in the air"));
    for part in parts {
        assert!(part["source"].as_str().is_some());
        assert!(part["alone_m"].as_f64().is_some());
        assert!(part["share"].as_f64().is_some());
        assert!(part["whole_with_half_m"].as_f64().is_some());
    }

    // Never overwrite the config file itself.
    let before = fs::read_to_string(&flight_path).unwrap();
    let refused = Command::new(env!("CARGO_BIN_EXE_brant"))
        .args([
            "doctor",
            "budget",
            "flight.toml",
            "--runs",
            "1",
            "--json",
            "flight.toml",
        ])
        .current_dir(&folder)
        .output()
        .unwrap();
    assert_eq!(refused.status.code(), Some(1));
    assert_eq!(fs::read_to_string(&flight_path).unwrap(), before);
}

#[test]
fn doctor_budget_runs_sail_config_and_writes_json() {
    let folder = new_folder("cli-sail");
    fs::write(folder.join("sail-mission.toml"), SHORT_SAIL_MISSION).unwrap();
    fs::write(folder.join("sail.toml"), SHORT_SAIL).unwrap();

    let output = Command::new(env!("CARGO_BIN_EXE_brant"))
        .args([
            "doctor",
            "budget",
            "sail.toml",
            "--runs",
            "2",
            "--json",
            "sail-budget.json",
        ])
        .current_dir(&folder)
        .output()
        .unwrap();
    assert!(output.status.success(), "{}", String::from_utf8_lossy(&output.stderr));
    let json: Value = serde_json::from_str(&fs::read_to_string(folder.join("sail-budget.json")).unwrap()).unwrap();
    assert_eq!(json["format"], 1);
    assert_eq!(json["first_seed"], 3);
    assert_eq!(json["runs"], 2);
    assert_eq!(json["measure"], "over_flight");
    assert!(json["whole_m"].as_f64().unwrap() > 0.0);
    let parts = json["parts"].as_array().unwrap();
    assert!(!parts.iter().any(|part| part["source"] == "start in the air"));
    assert!(parts.iter().any(|part| part["source"] == "GNSS"));
}

#[test]
fn budget_config_read_preserves_clear_errors() {
    let folder = new_folder("config-errors");
    let replay_path = folder.join("replay.toml");
    fs::write(
        &replay_path,
        "[source]\nkind = \"recording\"\npath = \"flight.mcap\"\n[output]\nfolder = \"out\"\n",
    )
    .unwrap();
    assert!(matches!(
        BudgetConfig::read(&replay_path),
        Err(BudgetError::NotSimulated)
    ));
    let compare = fs::read_to_string(&replay_path).unwrap() + "\n[[estimator]]\nkind = \"ekf\"\n";
    fs::write(&replay_path, compare).unwrap();
    assert!(matches!(
        BudgetConfig::read(&replay_path),
        Err(BudgetError::NotSimulated)
    ));

    let bad_sail = folder.join("bad-sail.toml");
    fs::write(&bad_sail, SHORT_SAIL.replace("two-propellers", "submarine")).unwrap();
    let error = BudgetConfig::read(&bad_sail).unwrap_err().to_string();
    assert!(error.contains("two-propellers"), "{error}");
}

/// A whole of 5 m, of which 4 m and 3 m are explained, and one of 10 m with the same parts.
#[test]
fn it_says_what_is_missing() {
    let meters = Length::new::<meter>;
    let part = |source, alone| Part {
        source,
        alone: meters(alone),
    };
    let budget = |whole| Budget {
        first_seed: 3,
        runs: 20,
        measure: Measure::OverFlight,
        whole: meters(whole),
        without_any: meters(0.0),
        parts: vec![part(ErrorSource::Gnss, 4.0), part(ErrorSource::Baro, 3.0)],
    };
    let (complete, incomplete) = (budget(5.0), budget(10.0));
    assert!(complete.left_over().abs() < 1e-12);
    assert!((incomplete.left_over() - 0.75).abs() < 1e-12);
    let without_gnss = complete.whole_with(&complete.parts[0], 0.0);
    assert!((without_gnss - meters(3.0)).abs() < meters(1e-12));
    let text = complete.to_string();
    for words in ["5.00 m", "seeds 3 to 22", "GNSS", "64", "36", "left over"] {
        assert!(text.contains(words), "no {words} in: {text}");
    }
}

#[test]
fn budget_refuses_report_that_aliases_the_mission_before_running() {
    let folder = new_folder("cli-protect-mission");
    let mission = folder.join("sail-mission.toml");
    fs::write(&mission, SHORT_SAIL_MISSION).unwrap();
    fs::write(folder.join("sail.toml"), SHORT_SAIL).unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_brant"))
        .args([
            "doctor",
            "budget",
            "sail.toml",
            "--runs",
            "0",
            "--json",
            "./sail-mission.toml",
        ])
        .current_dir(&folder)
        .output()
        .unwrap();
    assert_eq!(output.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&output.stderr).contains("choose a separate path"));
    assert_eq!(fs::read_to_string(mission).unwrap(), SHORT_SAIL_MISSION);
}

/// A drive names its rooms and its map. No study may write over them.
#[test]
fn no_study_replaces_the_rooms_or_the_map_of_a_drive() {
    let folder = new_folder("cli-protect-rooms");
    let config = "[source]\nkind = \"simulator\"\nseed = 1\nrooms = \"floor.toml\"\n[vehicle]\nkind = \"differential-drive\"\n\
                  [map]\nfile = \"map.yaml\"\nnorth_m = 1.0\neast_m = 1.0\nheading_deg = 0.0\n[output]\nfolder = \"out\"\n";
    fs::write(folder.join("drive.toml"), config).unwrap();
    for command in ["budget", "consistency"] {
        for file in ["floor.toml", "map.yaml"] {
            fs::write(folder.join(file), "mine").unwrap();
            let output = Command::new(env!("CARGO_BIN_EXE_brant"))
                .args(["doctor", command, "drive.toml", "--runs", "1", "--json", file])
                .current_dir(&folder)
                .output()
                .unwrap();
            assert_eq!(output.status.code(), Some(1));
            let said = String::from_utf8_lossy(&output.stderr);
            assert!(said.contains("choose a separate path"), "{command} {file}: {said}");
            assert_eq!(fs::read_to_string(folder.join(file)).unwrap(), "mine");
        }
    }
}

/// A drive has a budget too. Each source has the section of the config that sets it, and more noise in one of them costs more.
#[test]
fn a_drive_has_a_budget_that_names_its_sections() {
    let config = |turn_scale: f64| {
        let text = fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drive.toml")).unwrap();
        let text = text.replacen(
            "kind = \"wheels\"",
            &format!("kind = \"wheels\"\nturn_scale = {turn_scale}"),
            1,
        );
        let path = new_folder("drive").join(format!("{turn_scale}.toml"));
        fs::write(&path, text).unwrap();
        BudgetConfig::read(&path).unwrap()
    };
    let budget = config(0.01).run(2).unwrap();
    let sources: Vec<_> = budget
        .parts
        .iter()
        .map(|part| (part.source, part.source.section()))
        .collect();
    assert_eq!(sources.len(), 2, "{budget}");
    assert!(
        sources.contains(&(ErrorSource::Odometry, Some("sensors.odometry"))),
        "{budget}"
    );
    assert!(
        sources.contains(&(ErrorSource::Lidar, Some("sensors.lidar"))),
        "{budget}"
    );
    assert_eq!(budget.measure, Measure::OverFlight);
    assert!(budget.without_any < budget.whole, "{budget}");

    let odometry = |budget: &Budget| {
        let part = budget.parts.iter().find(|part| part.source == ErrorSource::Odometry);
        part.unwrap().alone
    };
    let worse = config(0.1).run(2).unwrap();
    assert!(odometry(&worse) > odometry(&budget), "{budget}{worse}");
}

/// An error that lasts is one of the receiver, as its noise is: nothing of it is in the row of another sensor, nor in a flight without errors.
#[test]
fn the_lasting_error_of_a_receiver_counts_for_the_receiver_alone() {
    let folder = new_folder("lasting");
    let path = folder.join("flight.toml");
    let receiver = r#"
[sensors.imu]
model = "industrial"

[sensors.gnss]
lasting = { position_ned_m = [3.0, 3.0, 3.0], time_constant_s = 1000 }

[sensors.mag]

[sensors.baro]
"#;
    fs::write(&path, format!("{SHORT_FLIGHT}{receiver}")).unwrap();
    let budget = BudgetConfig::read(&path).unwrap().run(2).unwrap();
    let metres = |length: Length| length.get::<meter>();
    assert!(metres(budget.without_any) < 0.1, "{budget}");
    for part in &budget.parts {
        let is_of_the_receiver = part.source == ErrorSource::Gnss;
        assert_eq!(metres(part.alone) > 2.5, is_of_the_receiver, "{budget}");
    }
}

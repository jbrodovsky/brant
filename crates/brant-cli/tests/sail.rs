//! `brant sail`: trips of a boat on simulated water, from the command line and from code.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};

use brant_cli::config::{CurrentConfig, FlightConfig, OutageConfig, SailConfig, SailSource, WavesConfig};
use brant_cli::fly::{FlightError, FlightSummary, Medium};
use brant_cli::sail;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;
use strapdown::{MeasurementReport, NavSolution};
use strapdown_cli::config::{ReplayConfig, Source};
use strapdown_cli::log::{LogItem, LogReader};
use strapdown_cli::replay;

/// From the pier 30 m to the north, 20 s there, and back.
const MISSION: &str = r#"
[[item]]
kind = "take-off"
height_m = 10.0
[[item]]
kind = "waypoint"
north_m = 30.0
east_m = 0.0
height_m = 10.0
[[item]]
kind = "loiter"
seconds = 20.0
radius_m = 20.0
[[item]]
kind = "return"
[[item]]
kind = "land"
"#;

/// A new empty folder for the files of one test.
fn folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("sail").join(name);
    if folder.exists() {
        fs::remove_dir_all(&folder).unwrap();
    }
    fs::create_dir_all(&folder).unwrap();
    folder
}

/// The trip of [`MISSION`], with its results in `out` of the folder.
fn there_and_back(folder: &Path) -> SailConfig {
    let mission = folder.join("mission.toml");
    fs::write(&mission, MISSION).unwrap();
    let mut config = SailConfig::new(mission, folder.join("out"));
    config.estimator.baro = true;
    config.estimator.mag = true;
    config
}

const fn flowing(to_north_m_s: f64, to_east_m_s: f64) -> CurrentConfig {
    CurrentConfig {
        to_north_m_s,
        to_east_m_s,
    }
}

fn brant(arguments: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_brant"))
        .args(arguments)
        .output()
        .unwrap()
}

/// Fails unless the boat stayed within so many metres of each line and of each place.
fn assert_close(summary: &FlightSummary, limit: f64) {
    let mission = summary.mission.as_ref().unwrap();
    assert_eq!(mission.medium, Medium::Water);
    assert_eq!((&mission.touchdown, mission.failsafes.len()), (&None, 0), "{summary}");
    assert!(summary.failures.is_empty(), "{summary}");
    let distances: Vec<_> = mission.stages.iter().filter_map(|stage| stage.distance).collect();
    assert!(distances.len() >= 4, "{summary}");
    for distance in distances {
        assert!(distance.largest < Length::new::<meter>(limit), "{summary}");
    }
}

#[test]
fn it_goes_there_and_back_in_a_current_and_waves() {
    let folder = folder("there_and_back");
    let mut config = there_and_back(&folder);
    let SailSource::Simulator { current, waves, .. } = &mut config.source else {
        panic!("expected simulator source");
    };
    *current = Some(flowing(-0.2, 0.4));
    *waves = Some(WavesConfig {
        height_m: 0.2,
        period_s: 2.5,
        towards_deg: 90.0,
    });
    let summary = sail::run(&config).unwrap();
    assert_close(&summary, 6.0);
    let text = summary.to_string();
    for part in [
        "The trip took",
        "casts off",
        "holds its place",
        "sails back",
        "is moored",
    ] {
        assert!(text.contains(part), "no {part} in {text}");
    }
    // The same again gives the same, and other waves don't.
    let log = |config: &SailConfig| fs::read(config.output.folder.join("sail.mcap")).unwrap();
    let mut again = config.clone();
    again.output.folder = folder.join("again");
    assert_eq!(sail::run(&again).unwrap(), summary);
    assert!(log(&config) == log(&again));
    let SailSource::Simulator { seed, .. } = &mut again.source else {
        panic!("expected simulator source");
    };
    *seed = 2;
    sail::run(&again).unwrap();
    assert!(log(&config) != log(&again));
}

/// The solutions and the reports in a log, each in their order.
fn navigation(log: &Path) -> (Vec<NavSolution>, Vec<MeasurementReport>) {
    let (mut solutions, mut reports) = (Vec::new(), Vec::new());
    for record in LogReader::open(log).unwrap() {
        match record.unwrap().item {
            LogItem::Solution { solution, .. } => solutions.push(solution),
            LogItem::Report { report, .. } => reports.push(report),
            _ => {}
        }
    }
    (solutions, reports)
}

/// The estimator begins anew when the boat is armed, and the log has that start.
#[test]
fn a_replay_gives_the_same_navigation() {
    let folder = folder("replay");
    let config = there_and_back(&folder);
    sail::run(&config).unwrap();
    let sailed = config.output.folder.join("sail.mcap");
    let mut output = config.output.clone();
    output.folder = folder.join("replay");
    let SailSource::Simulator { date, .. } = config.source else {
        panic!("expected simulator source");
    };
    replay::run(&ReplayConfig {
        withhold: None,
        corrupt: None,
        source: Source::Recording {
            path: sailed.clone(),
            date,
            align: false,
        },
        estimator: vec![config.estimator],
        output,
    })
    .unwrap();
    let (solutions, reports) = navigation(&sailed);
    let (replayed_solutions, replayed_reports) = navigation(&folder.join("replay/replay.mcap"));
    assert!(solutions.len() > 50 && reports.len() > 10);
    // `Debug` prints every bit of an `f64`.
    assert_eq!(format!("{solutions:?}"), format!("{replayed_solutions:?}"));
    assert_eq!(format!("{reports:?}"), format!("{replayed_reports:?}"));
}

/// Without GNSS, it stops its propellers before it is 10 m unsure, and goes on when the fixes are back.
#[test]
fn it_waits_for_gnss_and_goes_on() {
    let folder = folder("outage");
    let mut config = there_and_back(&folder);
    let SailSource::Simulator { gnss_outage, .. } = &mut config.source else {
        panic!("expected simulator source");
    };
    *gnss_outage = Some(OutageConfig {
        begin_s: 25.0,
        duration_s: 40.0,
    });
    let summary = sail::run(&config).unwrap();
    let mission = summary.mission.as_ref().unwrap();
    assert_eq!(mission.failsafes.len(), 1, "{summary}");
    let text = summary.to_string();
    assert!(text.contains("drifts") && text.contains("is moored"), "{text}");
}

/// Fails unless the trip is refused before it begins, with a message that has all of `parts`.
fn assert_refused(name: &str, change: impl FnOnce(&mut SailConfig), parts: &[&str]) {
    let mut config = there_and_back(&folder(&format!("refused_{name}")));
    change(&mut config);
    let error = sail::run(&config).unwrap_err();
    assert!(!matches!(error, FlightError::EndedBadly { .. }), "{error}");
    assert_eq!(sail::check(&config).unwrap_err().to_string(), error.to_string());
    for part in parts {
        assert!(error.to_string().contains(part), "no {part} in: {error}");
    }
    assert!(!config.output.folder.exists(), "{name}");
}

#[test]
fn what_it_cannot_do_is_refused() {
    let waves = WavesConfig {
        height_m: 0.2,
        period_s: 2.5,
        towards_deg: 0.0,
    };
    assert_refused(
        "current",
        |config| {
            let SailSource::Simulator { current, .. } = &mut config.source else {
                panic!("expected simulator source");
            };
            *current = Some(flowing(0.0, -1.4));
        },
        &["[source.current]", "1.4 m/s", "2.8 m/s"],
    );
    assert_refused(
        "arming",
        |config| config.arming.position_m = 0.0,
        &["[arming]", "position_m"],
    );
    assert_refused(
        "no number",
        |config| {
            let SailSource::Simulator { current, .. } = &mut config.source else {
                panic!("expected simulator source");
            };
            *current = Some(flowing(f64::NAN, 0.0));
        },
        &["[source.current]", "to_north_m_s"],
    );
    assert_refused(
        "height",
        |config| {
            let SailSource::Simulator {
                waves: config_waves, ..
            } = &mut config.source
            else {
                panic!("expected simulator source");
            };
            *config_waves = Some(WavesConfig {
                height_m: -0.1,
                ..waves
            });
        },
        &["[source.waves]", "height_m"],
    );
    assert_refused(
        "period",
        |config| {
            let SailSource::Simulator {
                waves: config_waves, ..
            } = &mut config.source
            else {
                panic!("expected simulator source");
            };
            *config_waves = Some(WavesConfig { period_s: 0.0, ..waves });
        },
        &["[source.waves]", "period_s"],
    );
    assert_refused(
        "speed",
        |config| {
            let SailSource::Simulator { start, .. } = &mut config.source else {
                panic!("expected simulator source");
            };
            start.as_mut().unwrap().speed_m_s = Some(1.0);
        },
        &["[source.start]", "speed_m_s"],
    );
    assert_refused(
        "mission",
        |config| config.mission.as_mut().unwrap().file = PathBuf::from("no/such/mission.toml"),
        &["no/such/mission.toml"],
    );
    let limited = folder("limited").join("limited.toml");
    fs::write(&limited, format!("{MISSION}[heights]\nceiling_m = 120\n")).unwrap();
    assert_refused(
        "heights",
        |config| config.mission.as_mut().unwrap().file.clone_from(&limited),
        &["limited.toml", "[heights]", "only a vehicle that flies"],
    );
}

/// What a boat has no use for isn't an option, so nobody waits for its effect.
#[test]
fn a_flight_is_no_trip() {
    let example = |name: &str| Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples").join(name);
    let error = SailConfig::read(&example("multirotor.toml")).unwrap_err().to_string();
    assert!(error.contains("multirotor.toml"), "{error}");
    let error = FlightConfig::read(&example("sail.toml")).unwrap_err().to_string();
    assert!(error.contains("sail.toml"), "{error}");
    let config = SailConfig::read(&example("sail.toml")).unwrap();
    assert!(config.estimator.baro && config.estimator.mag);
}

#[test]
fn the_command_line_wins_over_the_file() {
    let folder = folder("command");
    let mission = folder.join("mission.toml");
    fs::write(&mission, MISSION).unwrap();
    let config = folder.join("sail.toml");
    let template = String::from_utf8(brant(&["setup", "sail"]).stdout).unwrap();
    let named = format!("file = '{}'", mission.display());
    fs::write(&config, template.replace("file = \"mission.toml\"", &named)).unwrap();
    let (out, json) = (folder.join("out"), folder.join("results.json"));
    let output = brant(&[
        "sail",
        config.to_str().unwrap(),
        "--seed",
        "3",
        "--output",
        out.to_str().unwrap(),
        "--json",
        json.to_str().unwrap(),
    ]);
    let text = String::from_utf8(output.stdout).unwrap();
    assert!(output.status.success() && text.contains("The trip took"), "{text}");
    let results: serde_json::Value = serde_json::from_str(&fs::read_to_string(json).unwrap()).unwrap();
    let stages = results["mission"]["stages"].as_array().unwrap();
    assert_eq!(stages.last().unwrap()["part"], "is moored");
    assert!(stages.iter().all(|stage| stage["height_rms_m"].is_null()), "{stages:?}");
    for name in ["sail.mcap", "track.svg", "speed-heading.svg"] {
        assert!(out.join(name).exists(), "{name}");
    }

    let output = brant(&["sail", "no-such-file.toml"]);
    assert_eq!(output.status.code(), Some(1));
    assert!(String::from_utf8(output.stderr).unwrap().contains("no-such-file.toml"));
}

#[test]
fn sail_cli_replays_a_recording_via_flag_and_config() {
    let folder = folder("cli_replay");
    let config = there_and_back(&folder);
    sail::run(&config).unwrap();
    let sailed = config.output.folder.join("sail.mcap");

    // 1. `--replay` without a config file.
    let out_flag = folder.join("out-flag");
    let json_flag = folder.join("flag.json");
    let output = brant(&[
        "sail",
        "--replay",
        sailed.to_str().unwrap(),
        "-o",
        out_flag.to_str().unwrap(),
        "--json",
        json_flag.to_str().unwrap(),
    ]);
    assert!(output.status.success(), "{}", String::from_utf8_lossy(&output.stderr));
    assert!(out_flag.join("replay.mcap").is_file());
    assert!(out_flag.join("track.svg").is_file());
    let results: serde_json::Value = serde_json::from_str(&fs::read_to_string(&json_flag).unwrap()).unwrap();
    assert_eq!(results["format"], 1);
    assert_eq!(results["filters"][0]["name"], "ekf");

    // 2. Minimal recording-only config omitting simulation-only sections and `[estimator]`.
    let recording_cfg = folder.join("sail-replay.toml");
    let out_cfg = folder.join("out-cfg");
    fs::write(
        &recording_cfg,
        format!("[source]\nkind = \"recording\"\npath = {sailed:?}\n\n[output]\nfolder = {out_cfg:?}\n"),
    )
    .unwrap();
    let output = brant(&["sail", recording_cfg.to_str().unwrap()]);
    assert!(output.status.success(), "{}", String::from_utf8_lossy(&output.stderr));
    assert!(out_cfg.join("replay.mcap").is_file());

    // 3. `--replay` with full config matches solutions and reports bit-for-bit.
    let full_cfg = folder.join("full-sail.toml");
    let template = String::from_utf8(brant(&["setup", "sail"]).stdout).unwrap();
    let mission = folder.join("mission.toml");
    let named = format!("file = '{}'", mission.display());
    fs::write(&full_cfg, template.replace("file = \"mission.toml\"", &named)).unwrap();
    let out_full = folder.join("out-full");
    let output = brant(&["sail", full_cfg.to_str().unwrap(), "-o", out_full.to_str().unwrap()]);
    assert!(output.status.success(), "{}", String::from_utf8_lossy(&output.stderr));
    let out_replayed = folder.join("out-full-replay");
    let output = brant(&[
        "sail",
        full_cfg.to_str().unwrap(),
        "--replay",
        out_full.join("sail.mcap").to_str().unwrap(),
        "-o",
        out_replayed.to_str().unwrap(),
    ]);
    assert!(output.status.success(), "{}", String::from_utf8_lossy(&output.stderr));
    let (solutions, reports) = navigation(&out_full.join("sail.mcap"));
    let (replayed_solutions, replayed_reports) = navigation(&out_replayed.join("replay.mcap"));
    assert_eq!(format!("{solutions:?}"), format!("{replayed_solutions:?}"));
    assert_eq!(format!("{reports:?}"), format!("{replayed_reports:?}"));

    // 4. `--seed` is refused when replaying.
    let refused = brant(&["sail", "--replay", sailed.to_str().unwrap(), "--seed", "7"]);
    assert_eq!(refused.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&refused.stderr).contains("--seed"));
}

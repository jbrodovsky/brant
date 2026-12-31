//! The same flight again: from a file and from code, twice, and from its log.

use std::fs;
use std::path::Path;

use brant_cli::config::{
    ControllerConfig, EstimatorConfig, EstimatorKind, FlightConfig, FlightSource, GuidanceConfig, LateMeasurements,
    Output, VehicleKind,
};
use brant_cli::fly;
use strapdown::{MeasurementReport, Micros, NavSolution, SensorSample};
use strapdown_cli::config::{ReplayConfig, Source};
use strapdown_cli::log::LogItem;
use strapdown_cli::replay;

use crate::common::{assert_all_kinds_accepted, change_receiver, file, folder, in_code, one_line, read_log};

const VEHICLES: [VehicleKind; 2] = [VehicleKind::Multirotor, VehicleKind::FixedWing];
const OUTPUTS: [&str; 3] = ["flight.mcap", "track.svg", "height-airspeed.svg"];

fn assert_same_files(one: &Path, other: &Path) {
    for name in OUTPUTS {
        // Not with `assert_eq!`, which would print megabytes.
        let same = fs::read(one.join(name)).unwrap() == fs::read(other.join(name)).unwrap();
        assert!(same, "{name} differs");
    }
}

#[test]
fn code_and_file_give_the_same_bytes() {
    for vehicle in VEHICLES {
        let folder = folder(&format!("same_{vehicle:?}"));
        let (from_file, from_code) = (folder.join("file"), folder.join("code"));
        let path = folder.join("flight.toml");
        fs::write(&path, file(vehicle, &from_file)).unwrap();
        let config = FlightConfig::read(&path).unwrap();
        assert_eq!(config, in_code(vehicle, &from_file));
        let summary = fly::run(&config).unwrap();
        assert_all_kinds_accepted(&config, &summary);
        assert_eq!(fly::run(&in_code(vehicle, &from_code)).unwrap(), summary);
        assert_same_files(&from_file, &from_code);
    }
}

#[test]
fn another_seed_gives_another_flight() {
    let folder = folder("seeds");
    let mut config = one_line(VehicleKind::Multirotor, 1.0, &folder.join("one"));
    fly::run(&config).unwrap();
    let FlightSource::Simulator { seed, .. } = &mut config.source else {
        panic!("expected simulator source");
    };
    *seed = 8;
    config.output.folder = folder.join("other");
    fly::run(&config).unwrap();
    let log = |name: &str| fs::read(folder.join(name).join("flight.mcap")).unwrap();
    assert!(log("one") != log("other"));
}

/// The solutions and the reports in a log, each in their order.
fn navigation(log: &Path) -> (Vec<NavSolution>, Vec<MeasurementReport>) {
    let (mut solutions, mut reports) = (Vec::new(), Vec::new());
    for item in read_log(log) {
        match item {
            LogItem::Solution { solution, .. } => solutions.push(solution),
            LogItem::Report { report, .. } => reports.push(report),
            _ => {}
        }
    }
    (solutions, reports)
}

/// Flies as `config` says, and replays the log with the estimator of the flight.
fn check_replay(config: &FlightConfig, folder: &Path) {
    let summary = fly::run(config).unwrap();
    assert_all_kinds_accepted(config, &summary);
    let flown = config.output.folder.join("flight.mcap");
    let FlightSource::Simulator { date, .. } = config.source else {
        panic!("expected simulator source");
    };
    let replayed = ReplayConfig {
        parts: None,
        withhold: None,
        corrupt: None,
        source: Source::Recording {
            path: flown.clone(),
            date,
            align: false,
        },
        estimator: vec![config.estimator.clone()],
        output: Output {
            folder: folder.join("replay"),
            ..config.output.clone()
        },
    };
    replay::run(&replayed).unwrap();
    let (solutions, reports) = navigation(&flown);
    let (replayed_solutions, replayed_reports) = navigation(&folder.join("replay/replay.mcap"));
    assert!(solutions.len() > 50 && reports.len() > 10);
    // `Debug` prints every bit of an `f64`.
    assert_eq!(format!("{solutions:?}"), format!("{replayed_solutions:?}"));
    assert_eq!(format!("{reports:?}"), format!("{replayed_reports:?}"));
}

/// The estimators of a flight: the two filters, with and without a barometer and a magnetometer.
fn estimators() -> impl Iterator<Item = EstimatorConfig> {
    let kinds = [EstimatorKind::Ekf, EstimatorKind::Ukf].into_iter();
    let sensors = [(false, false), (true, false), (false, true), (true, true)];
    kinds.flat_map(move |kind| {
        sensors.map(|(baro, mag)| EstimatorConfig {
            baro,
            mag,
            ..EstimatorConfig::new(kind)
        })
    })
}

#[test]
fn a_replay_of_a_flight_gives_the_same_navigation() {
    for (vehicle, estimator) in VEHICLES
        .into_iter()
        .flat_map(|vehicle| estimators().map(move |e| (vehicle, e)))
    {
        let name = format!(
            "replay_{vehicle:?}_{}_{}_{}",
            estimator.name(),
            estimator.baro,
            estimator.mag
        );
        let folder = folder(&name);
        let mut config = in_code(vehicle, &folder.join("flight"));
        config.estimator = estimator;
        check_replay(&config, &folder);
    }
}

/// The IMU has a sample every 4 ms, and the first fix comes 2 ms after the first interval. So with an interval of 502
/// ms, each second one is measured together with a sample, and goes after it.
#[test]
fn a_replay_is_the_same_if_a_fix_comes_with_a_sample() {
    let folder = folder("replay_together");
    let mut config = one_line(VehicleKind::Multirotor, 5.0, &folder.join("flight"));
    change_receiver(&mut config, |receiver| receiver.interval_s = Some(0.502));
    config.output.solution_interval_s = 0.0;
    check_replay(&config, &folder);

    let items = read_log(&config.output.folder.join("flight.mcap"));
    let with_a_sample = |item: &&LogItem| {
        matches!(item, LogItem::Event(event)
            if matches!(event.sample, SensorSample::Gnss(_)) && event.available_at.0.is_multiple_of(4_000))
    };
    assert!(items.iter().filter(with_a_sample).count() > 2);
}

/// The estimator holds reports back until the end of the flight, and the log has them too.
#[test]
fn a_replay_is_the_same_if_the_fixes_come_late() {
    for vehicle in VEHICLES {
        for late_measurements in [LateMeasurements::Rollback, LateMeasurements::DelayedHorizon] {
            let folder = folder(&format!("replay_late_{vehicle:?}_{late_measurements:?}"));
            let mut config = one_line(vehicle, 5.0, &folder.join("flight"));
            change_receiver(&mut config, |receiver| receiver.delay_s = 0.2);
            config.estimator.late_measurements = late_measurements;
            check_replay(&config, &folder);
        }
    }
}

/// How the parts fly further than this is checked elsewhere.
#[test]
fn every_combination_of_parts_flies_its_first_second() {
    let laws = [
        GuidanceConfig::VectorField {
            approach_angle_deg: None,
            gain_per_m: None,
        },
        GuidanceConfig::LineOfSight { lookahead_m: None },
        GuidanceConfig::IntegralLineOfSight {
            lookahead_m: None,
            integral_gain_m_s: None,
        },
        GuidanceConfig::PurePursuit { lookahead_m: None },
    ];
    let mut flown = Vec::new();
    for vehicle in VEHICLES {
        for kind in [EstimatorKind::Ekf, EstimatorKind::Ukf] {
            for guidance in laws {
                for controller in [ControllerConfig::GEOMETRIC, ControllerConfig::PID] {
                    let folder = folder(&format!("combination_{}", flown.len()));
                    let mut config = one_line(vehicle, 1.0, &folder);
                    config.estimator.kind = kind;
                    config.guidance = guidance;
                    config.controller = controller;
                    let summary = fly::run(&config).unwrap();
                    let parts = format!("{vehicle:?}, {kind:?}, {guidance:?}, {controller:?}");
                    assert!(summary.duration >= Micros(900_000), "{parts}: {summary}");
                    assert!(summary.failures.is_empty(), "{parts}: {summary}");
                    flown.push(fs::read(folder.join("flight.mcap")).unwrap());
                }
            }
        }
    }
    // Each part makes a difference.
    assert_eq!(flown.len(), 32);
    for (index, log) in flown.iter().enumerate() {
        assert!(flown.iter().skip(index + 1).all(|other| other != log), "number {index}");
    }
}

#[test]
fn fly_cli_replays_a_recording_via_flag_and_config() {
    let folder = folder("cli_replay");
    let config_path = folder.join("flight.toml");
    let flight_out = folder.join("flight");
    fs::write(&config_path, file(VehicleKind::Multirotor, &flight_out)).unwrap();
    let config = FlightConfig::read(&config_path).unwrap();
    fly::run(&config).unwrap();
    let flown = flight_out.join("flight.mcap");

    let run_brant = |args: &[&str]| {
        std::process::Command::new(env!("CARGO_BIN_EXE_brant"))
            .args(args)
            .current_dir(&folder)
            .output()
            .unwrap()
    };

    // 1. `--replay` without a config file uses default EKF + rollback and writes `--json`.
    let out_flag = folder.join("out-flag");
    let json_flag = folder.join("flag.json");
    let output = run_brant(&[
        "fly",
        "--replay",
        flown.to_str().unwrap(),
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
    assert!(results["filters"][0]["accepted"].as_u64().unwrap() > 10);

    // 2. `--replay` with the original simulator config preserves its estimator + date and matches bit-for-bit.
    let out_override = folder.join("out-override");
    let output = run_brant(&[
        "fly",
        config_path.to_str().unwrap(),
        "--replay",
        flown.to_str().unwrap(),
        "-o",
        out_override.to_str().unwrap(),
    ]);
    assert!(output.status.success(), "{}", String::from_utf8_lossy(&output.stderr));
    let (solutions, reports) = navigation(&flown);
    let (replayed_solutions, replayed_reports) = navigation(&out_override.join("replay.mcap"));
    assert_eq!(format!("{solutions:?}"), format!("{replayed_solutions:?}"));
    assert_eq!(format!("{reports:?}"), format!("{replayed_reports:?}"));

    // 3. Minimal recording-only config omitting simulation-only sections and `[estimator]`.
    let minimal_cfg = folder.join("minimal-replay.toml");
    let out_minimal = folder.join("out-minimal");
    fs::write(
        &minimal_cfg,
        format!("[source]\nkind = \"recording\"\npath = {flown:?}\n\n[output]\nfolder = {out_minimal:?}\n"),
    )
    .unwrap();
    let output = run_brant(&["fly", minimal_cfg.to_str().unwrap()]);
    assert!(output.status.success(), "{}", String::from_utf8_lossy(&output.stderr));
    assert!(out_minimal.join("replay.mcap").is_file());

    // 4. Recording config with explicit `[estimator]` + `date`.
    let ukf_cfg = folder.join("ukf-replay.toml");
    let out_ukf = folder.join("out-ukf");
    fs::write(
        &ukf_cfg,
        format!(
            "[source]\nkind = \"recording\"\npath = {flown:?}\ndate = 2026-06-21\n\n[estimator]\nkind = \"ukf\"\nbaro = true\nmag = true\n\n[output]\nfolder = {out_ukf:?}\n"
        ),
    )
    .unwrap();
    let output = run_brant(&["fly", ukf_cfg.to_str().unwrap()]);
    let stdout = String::from_utf8(output.stdout).unwrap();
    assert!(output.status.success(), "{}", String::from_utf8_lossy(&output.stderr));
    assert!(stdout.contains("ukf"), "{stdout}");
    assert!(out_ukf.join("replay.mcap").is_file());

    // 5. `--seed` is refused when replaying.
    let refused_seed = run_brant(&["fly", "--replay", flown.to_str().unwrap(), "--seed", "2"]);
    assert_eq!(refused_seed.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&refused_seed.stderr).contains("--seed"));

    // 6. `--json` refuses to overwrite either the recording log or the config file.
    let before = fs::read_to_string(&minimal_cfg).unwrap();
    let refused_json = run_brant(&[
        "fly",
        minimal_cfg.to_str().unwrap(),
        "--json",
        minimal_cfg.to_str().unwrap(),
    ]);
    assert_eq!(refused_json.status.code(), Some(1));
    assert_eq!(fs::read_to_string(&minimal_cfg).unwrap(), before);

    // 7. Top-level `brant replay` is rejected by clap.
    let removed = run_brant(&["replay", minimal_cfg.to_str().unwrap()]);
    assert_eq!(removed.status.code(), Some(2));
}

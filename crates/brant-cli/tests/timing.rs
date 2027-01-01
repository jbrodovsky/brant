//! What `brant doctor timing` says about when the sensors measure and what becomes of it.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use brant_cli::timing::{self, MeasurementTiming, SensorTiming, Timing};
use serde_json::Value;

fn examples() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples")
}

/// The timing of the example of this `name`, with these `changes` to its text.
fn timing_of(test: &str, name: &str, changes: &[(&str, &str)]) -> Result<Timing, timing::TimingError> {
    timing::read(&changed(test, name, changes), None)
}

fn changed(test: &str, name: &str, changes: &[(&str, &str)]) -> PathBuf {
    let mut text = fs::read_to_string(examples().join(name)).unwrap();
    for (from, to) in changes {
        assert!(text.contains(from), "{name} has no {from}");
        text = text.replacen(from, to, 1);
    }
    // Its other files are named from the folder of the repository.
    let text = text.replace("\"examples/", &format!("\"{}/", examples().display()));
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("timing");
    fs::create_dir_all(&folder).unwrap();
    let path = folder.join(format!("{test}-{name}"));
    fs::write(&path, text).unwrap();
    path
}

fn sensor<'a>(timing: &'a Timing, name: &str) -> &'a SensorTiming {
    let found = timing.sensors.iter().find(|one| one.sensor == name);
    found.unwrap_or_else(|| panic!("{name} is none of {:?}", timing.sensors))
}

fn measurement<'a>(timing: &'a Timing, name: &str) -> &'a MeasurementTiming {
    let found = timing.measurements.iter().find(|one| one.name == name);
    found.unwrap_or_else(|| panic!("{name} is none of {:?}", timing.measurements))
}

fn assert_near(value: f64, expected: f64) {
    assert!((value - expected).abs() < expected * 0.02, "{value} is not {expected}");
}

/// The example of a flight whose fixes come this late, with these further `settings` of the estimator.
fn late(test: &str, delay_s: &str, settings: &str) -> Timing {
    let changes = [
        ("interval_s = 1.0", &*format!("interval_s = 0.2\ndelay_s = {delay_s}")),
        ("[estimator]\n", &*format!("[estimator]\n{settings}\n")),
    ];
    timing_of(test, "multirotor.toml", &changes).unwrap()
}

#[test]
fn a_sensor_measures_as_often_and_as_late_as_the_config_says() {
    let timing = late("as-stated", "0.12", "");
    let gnss = sensor(&timing, "GNSS receiver");
    assert_near(gnss.interval_s.unwrap(), 0.2);
    assert_near(gnss.delay_s, 0.12);
    assert_near(sensor(&timing, "IMU").interval_s.unwrap(), 0.004);
    let fixes = measurement(&timing, "gnss_position");
    assert_near(fixes.per_second, 5.0);
    assert!(fixes.left_out_per_second.abs() < 1e-9, "{fixes:?}");
}

/// The filter that goes back can do so for some time only, and one that never does takes nothing that is late.
#[test]
fn what_is_too_late_for_the_filter_is_left_out() {
    for (test, delay_s, settings) in [
        ("too-late", "0.9", ""),
        ("not-waited-for", "0.12", "late_measurements = \"unused\""),
    ] {
        let timing = late(test, delay_s, settings);
        let fixes = measurement(&timing, "gnss_position");
        assert_near(fixes.left_out_per_second, fixes.per_second);
        let height = measurement(&timing, "baro_height");
        assert!(height.left_out_per_second.abs() < 1e-9, "{height:?}");
    }
}

#[test]
fn a_sensor_is_known_by_its_section_too() {
    for (example, name, section) in [
        ("multirotor.toml", "IMU", "sensors.imu"),
        ("multirotor.toml", "GNSS receiver", "sensors.gnss"),
        ("room.toml", "pose", "navigation.pose"),
    ] {
        let timing = timing_of("sections", example, &[]).unwrap();
        assert_eq!(sensor(&timing, name).section, section);
    }
}

#[test]
fn every_kind_of_vehicle_has_a_timing() {
    for (name, given) in [
        ("multirotor.toml", "GNSS receiver"),
        ("fixed-wing.toml", "GNSS receiver"),
        ("room.toml", "pose"),
        ("harbour.toml", "pose"),
        ("sail.toml", "GNSS receiver"),
        ("drive.toml", "odometry"),
    ] {
        let timing = timing_of("each", name, &[]).unwrap();
        assert!(sensor(&timing, given).interval_s.is_some(), "{name}");
        let left_out: f64 = timing.measurements.iter().map(|one| one.left_out_per_second).sum();
        assert!(left_out < 1e-9, "{name}: {timing:?}");
        assert!(!timing.loops.is_empty(), "{name}");
        assert!(timing.estimator_took_s > 0.0, "{name}");
        assert!(
            timing.measurements.iter().any(|one| one.per_second > 0.0),
            "{name}: {timing:?}"
        );
    }
}

/// It is no sensor of the filter, and its pictures aren't drawn for this.
#[test]
fn the_camera_is_among_the_sensors() {
    let with_a_camera = |interval_s: &str| {
        let camera = format!("[sensors.camera]\ninterval_s = {interval_s}\n\n[estimator]\n");
        timing_of("camera", "room.toml", &[("[estimator]\n", &camera)])
    };
    let timing = with_a_camera("0.5").unwrap();
    let camera = sensor(&timing, "camera");
    assert_eq!((camera.section, camera.number), ("sensors.camera", 0));
    assert_near(camera.interval_s.unwrap(), 0.5);
    assert!(camera.delay_s.abs() < 1e-9);
    let error = with_a_camera("0.0").unwrap_err().to_string();
    assert!(error.contains("[sensors.camera]"), "{error}");
    // A flight along legs can't have one, and says so here as well.
    let changes = [("[estimator]\n", "[sensors.camera]\n[estimator]\n")];
    let error = timing_of("camera", "multirotor.toml", &changes)
        .unwrap_err()
        .to_string();
    assert!(error.contains("camera: only a flight with a mission"), "{error}");
}

/// With room for all blocks, a step is more work than with 15 states. The least of some tries counts, for the computer has other things
/// to do, too.
#[test]
fn a_filter_with_more_states_takes_longer() {
    let took = |changes: &[(&str, &str)]| {
        let tries = (0..5).map(|_| timing_of("cost", "multirotor.toml", changes).unwrap().estimator_took_s);
        tries.fold(f64::INFINITY, f64::min)
    };
    let usual = took(&[]);
    let composed = took(&[("[estimator]\n", "[estimator]\nblocks = { gnss_error = {} }\n")]);
    assert!(composed > usual, "{composed} s is not more than {usual} s");
}

/// It is what a flight would say, too.
#[test]
fn a_rate_that_cannot_be_is_refused() {
    let changes = [("interval_s = 1.0", "interval_s = 0.0")];
    let error = timing_of("refused", "multirotor.toml", &changes)
        .unwrap_err()
        .to_string();
    assert!(
        error.contains("[sensors.gnss]") && error.contains("interval_s"),
        "{error}"
    );
}

#[test]
fn the_command_says_it_to_a_person_and_to_a_program() {
    let path = changed("command", "multirotor.toml", &[]);
    let json = path.with_extension("json");
    if json.exists() {
        fs::remove_file(&json).unwrap();
    }
    let command = Command::new(env!("CARGO_BIN_EXE_brant"))
        .args(["doctor", "timing"])
        .arg(&path)
        .arg("--json")
        .arg(&json)
        .output()
        .unwrap();
    assert!(command.status.success(), "{}", String::from_utf8_lossy(&command.stderr));
    let said = String::from_utf8(command.stdout).unwrap();
    assert!(
        said.contains("GNSS receiver") && said.contains("gnss_position"),
        "{said}"
    );
    let written: Value = serde_json::from_str(&fs::read_to_string(&json).unwrap()).unwrap();
    assert_eq!(written["format"], 1);
    assert!(said.contains("The estimator needs "), "{said}");
    assert!(written["estimator_took_s"].as_f64().is_some_and(|took| took > 0.0));
    assert!(written["sensors"].as_array().is_some_and(|sensors| sensors.len() >= 4));
}

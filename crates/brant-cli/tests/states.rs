//! What `brant doctor states` says about the filter of each kind of vehicle.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};

use brant_cli::states::{self, FilterOfImu};
use serde_json::Value;

fn examples() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples")
}

/// A config like the example of this `name`, with these changes to its text. Each call writes a file of its own, since the tests run
/// at the same time.
fn changed(name: &str, changes: &[(&str, &str)]) -> PathBuf {
    static WRITTEN: AtomicUsize = AtomicUsize::new(0);
    let mut text = fs::read_to_string(examples().join(name)).unwrap();
    for (from, to) in changes {
        assert!(text.contains(from), "{name} has no {from}");
        text = text.replacen(from, to, 1);
    }
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("states");
    fs::create_dir_all(&folder).unwrap();
    let number = WRITTEN.fetch_add(1, Ordering::Relaxed);
    let path = folder.join(format!("{number}-{name}"));
    fs::write(&path, text).unwrap();
    path
}

fn blocks(filter: &FilterOfImu) -> Vec<&str> {
    let mut blocks: Vec<_> = filter.filter.states.iter().map(|state| state.block).collect();
    blocks.dedup();
    blocks
}

/// Whether the vehicle has what gives the measurement of this `name`.
fn is_on_board(filter: &FilterOfImu, name: &str) -> Option<bool> {
    let measurements = &filter.filter.measurements;
    let known: Vec<_> = measurements.iter().map(|one| one.name).collect();
    let found = measurements.iter().find(|one| one.name == name);
    found
        .unwrap_or_else(|| panic!("{name} is none of {known:?}"))
        .in_scenario
}

#[test]
fn a_setting_of_the_estimator_adds_its_states() {
    let plain = states::read(&examples().join("multirotor.toml"), None).unwrap();
    let more = changed(
        "multirotor.toml",
        &[("kind = \"ekf\"", "imu_calibration = true\nkind = \"ekf\"")],
    );
    let more = states::read(&more, None).unwrap();
    assert_eq!((plain.len(), plain[0].imu), (1, Some(0)));
    assert!(more[0].filter.states.len() > plain[0].filter.states.len());
    assert!(blocks(&more[0]).len() > blocks(&plain[0]).len());
}

#[test]
fn a_config_chooses_the_states() {
    let config = changed(
        "multirotor.toml",
        &[(
            "kind = \"ekf\"",
            "blocks = { accel_bias = { role = \"considered\" }, gnss_error = {}, mag_bias = {} }\nkind = \"ekf\"",
        )],
    );
    let filters = states::read(&config, None).unwrap();
    assert!(blocks(&filters[0]).contains(&"GNSS error"));
    let states = filters[0].filter.states.iter();
    let considered: Vec<_> = states
        .filter(|state| state.considered)
        .map(|state| state.block)
        .collect();
    assert_eq!(considered, ["accelerometer bias"; 3]);
}

#[test]
fn a_vehicle_in_a_room_a_boat_there_and_a_robot_have_the_filters_for_that() {
    let room = states::read(&examples().join("room.toml"), None).unwrap();
    assert_eq!((room[0].filter.name.as_str(), room[0].imu), ("local", None));
    let harbour = states::read(&examples().join("harbour.toml"), None).unwrap();
    assert_eq!((harbour[0].filter.name.as_str(), harbour[0].imu), ("planar", None));
    let drive = states::read(&examples().join("drive.toml"), None).unwrap();
    assert_eq!(drive[0].filter.name, "planar");
    let trip = states::read(&examples().join("sail.toml"), None).unwrap();
    assert_eq!((trip[0].filter.name.as_str(), trip[0].imu), ("ekf", Some(0)));
}

#[test]
fn several_imus_have_a_filter_each_and_the_same_one_is_printed_once() {
    let filters = states::read(&examples().join("three-imus.toml"), None).unwrap();
    let imus: Vec<_> = filters.iter().map(|filter| filter.imu).collect();
    assert_eq!(imus, [Some(0), Some(1), Some(2)]);
    let text = states::text_of(&filters);
    assert!(text.starts_with("Each of the 3 IMUs has such a filter."), "{text}");
    assert_eq!(text.matches("position, x").count(), 1, "{text}");
}

#[test]
fn it_says_which_sensors_are_on_board() {
    let filters = states::read(&examples().join("multirotor.toml"), None).unwrap();
    assert_eq!(is_on_board(&filters[0], "gnss_position"), Some(true));
    let drive = states::read(&examples().join("drive.toml"), None).unwrap();
    assert_eq!(is_on_board(&drive[0], "gnss_position"), Some(false));
    // The autopilot finds the robot on its map, which is no sensor.
    assert_eq!(is_on_board(&drive[0], "position"), None);
}

#[test]
fn a_program_gets_it_as_json() {
    let json = Path::new(env!("CARGO_TARGET_TMPDIR")).join("states.json");
    let output = Command::new(env!("CARGO_BIN_EXE_brant"))
        .args(["doctor", "states", "examples/multirotor.toml", "--json"])
        .arg(&json)
        .current_dir(examples().join(".."))
        .output()
        .unwrap();
    assert!(output.status.success(), "{}", String::from_utf8_lossy(&output.stderr));
    let results: Value = serde_json::from_str(&fs::read_to_string(&json).unwrap()).unwrap();
    let filter = &results["filters"][0];
    assert_eq!((&results["format"], &filter["imu"]), (&1.into(), &0.into()));
    let first = &filter["states"][0];
    for key in ["index", "block", "component", "unit", "needed_by"] {
        assert!(first.get(key).is_some(), "{key} in {first}");
    }
    assert!(filter["measurements"][0]["shows"].is_array());
}

#[test]
fn a_file_that_is_no_config_is_refused_by_its_name() {
    let error = states::read(&examples().join("my-parts.toml"), None).unwrap_err();
    assert!(error.to_string().contains("my-parts.toml"), "{error}");
}

#[test]
fn a_switch_of_the_estimator_says_which_states_it_adds() {
    let added = |key| {
        let added = states::added_by(key).unwrap();
        added
            .iter()
            .map(|added| (added.block, added.states))
            .collect::<Vec<_>>()
    };
    // The filter has room for both biases or for none.
    let biases = [("barometer bias", 1), ("magnetometer bias", 3)];
    assert_eq!((added("baro"), added("mag")), (biases.to_vec(), biases.to_vec()));
    assert_eq!((added("gate"), added("moves_nose_first")), (Vec::new(), Vec::new()));
    assert_eq!(
        added("imu_calibration").iter().map(|(_, states)| states).sum::<usize>(),
        18
    );
    assert!(states::added_by("no_such_key").is_err());
}

/// The replays of a flight and of a drive can be written with the same words. Their filters differ, so the vehicle has to be named.
#[test]
fn a_recording_needs_its_vehicle() {
    let read = |name: &str, sections: &str| {
        let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("states");
        fs::create_dir_all(&folder).unwrap();
        let path = folder.join(format!("{name}-recording.toml"));
        let text = format!(
            "[source]\nkind = \"recording\"\npath = \"log.mcap\"\n\n[output]\nfolder = \"replay\"\n\n{sections}"
        );
        fs::write(&path, text).unwrap();
        states::read(&path, None)
    };
    let error = read("any", "").unwrap_err().to_string();
    assert!(error.contains("`kind` in `[vehicle]`"), "{error}");
    let states = |filters: Vec<FilterOfImu>| {
        filters[0]
            .filter
            .states
            .iter()
            .map(|state| state.block)
            .collect::<Vec<_>>()
    };
    let of_a_drive = states(read("drive", "[vehicle]\nkind = \"differential-drive\"\n").unwrap());
    let of_a_flight = states(read("flight", "[vehicle]\nkind = \"multirotor\"\n").unwrap());
    assert_ne!(of_a_drive, of_a_flight);
    assert_eq!(
        states(read("estimator", "[estimator]\nkind = \"ekf\"\n").unwrap()),
        of_a_flight
    );
}

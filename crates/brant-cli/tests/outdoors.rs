//! `brant drive` outside of a building, with and without GNSS, and with GNSS in a building.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};

use brant_cli::config::DriveFile;
use brant_cli::drive::{DriveConfig, DriveError, DriveSummary, run};
use strapdown::SensorSample;
use strapdown::uom::si::length::meter;
use strapdown_cli::log::{LogItem, LogReader};

const RECEIVER: &str = "\n[sensors.gnss]\n";
const OPEN: &str = "unseen_ground = \"open\"";

/// A new empty folder for the output of one test.
fn folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("outdoors").join(name);
    if folder.exists() {
        fs::remove_dir_all(&folder).unwrap();
    }
    fs::create_dir_all(&folder).unwrap();
    folder
}

/// The text of `examples/drive-outdoors.toml`, each of these texts in it replaced by the other.
fn changed(changes: &[[&str; 2]]) -> String {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mut text = fs::read_to_string(root.join("examples/drive-outdoors.toml")).unwrap();
    for [before, after] in changes {
        assert!(text.contains(before), "no {before}");
        text = text.replace(before, after);
    }
    text.replace("\"examples/", &format!("\"{}/examples/", root.display()))
}

/// That drive, with its output in a folder of this name.
fn drive(name: &str, changes: &[[&str; 2]]) -> Result<DriveConfig, DriveError> {
    let folder = folder(name);
    let file = folder.join("drive.toml");
    fs::write(&file, changed(changes)).unwrap();
    let mut config = DriveConfig::try_from(&DriveFile::read(&file).unwrap())?;
    config.output.folder = folder;
    Ok(config)
}

/// The seconds of the fixes in the log.
fn fixes(config: &DriveConfig) -> Vec<f64> {
    let log = LogReader::open(&config.output.folder.join("drive.mcap")).unwrap();
    log.filter_map(|record| match record.unwrap().item {
        LogItem::Event(event) if matches!(event.sample, SensorSample::Gnss(_)) => Some(event.measured_at.as_seconds()),
        _ => None,
    })
    .collect()
}

/// The farthest that the robot was from a goal when it took itself to be there, in metres.
fn farthest_off(summary: &DriveSummary) -> f64 {
    let off = summary.goals.iter().map(|goal| goal.off.get::<meter>());
    off.fold(0.0, f64::max)
}

#[test]
fn it_leaves_its_shed_and_crosses_a_yard_with_gnss() {
    let config = drive("with", &[]).unwrap();
    let summary = run(&config).unwrap();
    assert!(summary.is_success(), "{summary}");
    assert_eq!(summary.goals.len(), 3);
    assert!(farthest_off(&summary) < 1.0, "{summary}");
    assert!(
        summary.navigation_position_error.largest.get::<meter>() < 1.5,
        "{summary}"
    );
    let printed = summary.to_string();
    assert!(printed.contains("set out at once") && printed.contains("error of the navigation"));

    let fixes = fixes(&config);
    assert!(fixes.len() > 100, "{}", fixes.len());
    assert!(fixes.iter().all(|&time| time >= 12.0), "there is a roof until then");
}

/// Its wheels and what it sees of the yard bring it to the same places.
#[test]
fn it_leaves_its_shed_and_crosses_a_yard_without_gnss() {
    let config = drive("without", &[[RECEIVER, "\n"]]).unwrap();
    let summary = run(&config).unwrap();
    assert!(summary.is_success(), "{summary}");
    assert_eq!(summary.goals.len(), 3);
    assert!(farthest_off(&summary) < 2.0, "{summary}");
    assert!(!summary.to_string().contains("error of the navigation"));
    assert_eq!(fixes(&config).len(), 0);
}

/// Nor does it need a place on the Earth.
#[test]
fn it_crosses_a_yard_that_is_nowhere_on_the_earth() {
    let changes = [
        [RECEIVER, "\n"],
        ["frame = \"geodetic\"", "frame = \"local\""],
        ["[[goal]]\nnorth_m = 12.0\neast_m = 32.0\n", ""],
    ];
    let summary = run(&drive("nowhere", &changes).unwrap()).unwrap();
    assert!(summary.is_success(), "{summary}");
}

/// Its map has drifted by then, so it must not go by that: it would jump by metres, and might never fit its fixes again.
#[test]
fn it_goes_on_by_its_motion_when_gnss_goes_on_a_field() {
    let changes = [
        ["surroundings = \"examples/yard.toml\"\n", ""],
        ["seed = 1\n", "seed = 3\n"],
        ["begin_s = 0, duration_s = 12", "begin_s = 120, duration_s = 60"],
        ["cell_m = 0.1", "cell_m = 0.25"],
        ["north_m = 40.0\neast_m = 15.0", "north_m = 100.0\neast_m = 20.0"],
        ["[[goal]]\nnorth_m = 12.0\neast_m = 32.0\n", ""],
        ["north_m = 8.5\neast_m = 2.5", "north_m = 100.0\neast_m = 100.0"],
    ];
    let summary = run(&drive("gone", &changes).unwrap()).unwrap();
    assert!(summary.is_success(), "{summary}");
    assert!(farthest_off(&summary) < 1.0, "{summary}");
}

/// A way of 200 m over a field, on which the lidar shows nothing, without GNSS.
const FIELD: [[&str; 2]; 5] = [
    ["surroundings = \"examples/yard.toml\"\n", ""],
    ["cell_m = 0.1", "cell_m = 0.25"],
    ["north_m = 40.0\neast_m = 15.0", "north_m = 100.0\neast_m = 20.0"],
    ["[[goal]]\nnorth_m = 12.0\neast_m = 32.0\n", ""],
    ["north_m = 8.5\neast_m = 2.5", "north_m = 100.0\neast_m = 100.0"],
];

/// Nothing but the magnetometer shows that its heading drifts.
#[test]
fn a_magnetometer_holds_the_heading_on_a_field_without_gnss() {
    let farthest = |name, source, sensors| {
        let mut changes = FIELD.to_vec();
        changes.extend([["seed = 1\n", source], [RECEIVER, sensors]]);
        let summary = run(&drive(name, &changes).unwrap()).unwrap();
        assert!(summary.is_success(), "{summary}");
        farthest_off(&summary)
    };
    let without = farthest("drifts", "seed = 1\n", "\n");
    let with = farthest("compass", "seed = 1\ndate = 2026-06-21\n", "\n[sensors.mag]\n");
    assert!(with < 0.5 * without, "{with} m, and {without} m without");
}

/// The walls hold the map there, and the map is better than any fix.
#[test]
fn gnss_does_not_spoil_a_drive_in_a_building() {
    let changes = [
        ["rooms = \"examples/shed.toml\"\n", ""],
        ["surroundings = \"examples/yard.toml\"\n", ""],
        ["gnss_outage = { begin_s = 0, duration_s = 12 }", ""],
        [OPEN, ""],
        ["cell_m = 0.1", ""],
        ["north_m = 40.0\neast_m = 15.0", "north_m = 7.5\neast_m = 9.5"],
        ["north_m = 12.0\neast_m = 32.0", "north_m = 3.0\neast_m = 13.5"],
        ["north_m = 8.5\neast_m = 2.5", "north_m = 5.5\neast_m = 1.0"],
    ];
    let config = drive("indoors", &changes).unwrap();
    let summary = run(&config).unwrap();
    assert!(summary.is_success(), "{summary}");
    assert!(farthest_off(&summary) < 0.2, "{summary}");
    assert!(fixes(&config).len() > 100);
}

#[test]
fn it_says_what_is_missing() {
    let local = ["frame = \"geodetic\"", "frame = \"local\""];
    let several = [RECEIVER, "\n[sensors.gnss]\nreceivers = 2\n"];
    let outage = ["duration_s = 12", "duration_s = -12"];
    for (name, changes, expected) in [
        ("local", local, "[navigation.origin]"),
        ("several", several, "receivers: a drive can use only one yet"),
        ("outage", outage, "gnss_outage"),
        ("day", [RECEIVER, "\n[sensors.mag]\n"], "Set `date` in `[source]`"),
        ("closed", [OPEN, ""], "way"),
    ] {
        let error = drive(name, &[changes]).and_then(|config| run(&config)).unwrap_err();
        assert!(error.to_string().contains(expected), "no {expected} in: {error}");
    }
}

/// The goal is far beyond what the lidar sees from where the robot stops.
#[test]
fn the_plot_has_the_whole_way_and_the_goals() {
    let changes = [
        ["surroundings = \"examples/yard.toml\"\n", ""],
        ["north_m = 40.0\neast_m = 15.0", "north_m = 30.0\neast_m = 2.0"],
        ["[[goal]]\nnorth_m = 12.0\neast_m = 32.0\n", ""],
        ["[[goal]]\nnorth_m = 8.5\neast_m = 2.5\n", ""],
    ];
    let config = drive("plot", &changes).unwrap();
    run(&config).unwrap();
    let plot = fs::read_to_string(config.output.folder.join("track.svg")).unwrap();
    let after = |text: &str| plot.split_once(text).unwrap().1.split('"').next().unwrap().to_owned();
    assert!(after("cy=\"").parse::<f64>().unwrap() > 0.0, "{}", after("cy=\""));
}

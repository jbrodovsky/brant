//! `brant doctor outage` as a command: its output, its plot and its errors.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use brant_cli::config::FlightConfig;
use brant_cli::fly;
use brant_examples::logs::{Fault, px4_log};

fn new_folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("outage").join(name);
    if folder.exists() {
        fs::remove_dir_all(&folder).unwrap();
    }
    fs::create_dir_all(&folder).unwrap();
    folder
}

/// Runs `brant doctor outage` with these `arguments`, and gives the exit code with what it printed.
fn outage(folder: &Path, arguments: &[&str]) -> (Option<i32>, String) {
    let output = Command::new(env!("CARGO_BIN_EXE_brant"))
        .args(["doctor", "outage"])
        .args(arguments)
        .current_dir(folder)
        .output()
        .unwrap();
    let words = [output.stdout, output.stderr].concat();
    (output.status.code(), String::from_utf8(words).unwrap())
}

#[test]
fn a_flight_of_brant_drifts_without_gnss() {
    let folder = new_folder("brant");
    let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/multirotor.toml");
    let mut config = FlightConfig::read(&example).unwrap();
    config.output.folder.clone_from(&folder);
    fly::run(&config).unwrap();

    let arguments = ["flight.mcap", "--length-s", "20", "--plot", "outage.svg"];
    let (code, words) = outage(&folder, &arguments);
    assert_eq!(code, Some(0), "{words}");
    assert!(words.starts_with("GNSS lost ") && words.contains(" times for 20 s, every 10 s in the air."));
    let last = words.lines().find(|line| line.starts_with("20 s")).unwrap();
    let half: f64 = last.split_whitespace().nth(2).unwrap().parse().unwrap();
    assert!((1.0..50.0).contains(&half), "{words}");
    assert!(
        fs::read_to_string(folder.join("outage.svg"))
            .unwrap()
            .contains("Without GNSS")
    );

    assert_eq!(
        outage(&folder, &arguments),
        (code, words),
        "it isn't the same each time"
    );

    let (code, words) = outage(&folder, &["flight.mcap", "--length-s", "3000"]);
    assert_eq!(code, Some(1));
    assert!(words.contains("no loss of 3000 s fits into this log"), "{words}");
    let (code, words) = outage(&folder, &["flight.mcap", "--gnss-delay-s", "0.1"]);
    assert_eq!(code, Some(1));
    assert!(words.contains("this log says when each fix was measured"), "{words}");
    let (code, words) = outage(&folder, &["flight.mcap", "--every-s", "0"]);
    assert_eq!(code, Some(1));
    assert!(words.contains("at least 1 s"), "{words}");

    let before = fs::read(folder.join("flight.mcap")).unwrap();
    let (code, words) = outage(&folder, &["flight.mcap", "--length-s", "20", "--json", "flight.mcap"]);
    assert_eq!(code, Some(1), "{words}");
    assert_eq!(fs::read(folder.join("flight.mcap")).unwrap(), before);
}

#[test]
fn a_log_without_an_imu_is_refused() {
    let folder = new_folder("no-imu");
    fs::write(folder.join("flight.ulg"), px4_log(Fault::None, 1)).unwrap();
    let (code, words) = outage(&folder, &["flight.ulg"]);
    assert_eq!(code, Some(1));
    assert!(words.contains("no data of the IMU"), "{words}");
}

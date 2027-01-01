//! `brant doctor` as a command: its output, its files and its exit codes.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};

use brant::doctor::Severity;
use brant_cli::config::FlightConfig;
use brant_cli::{doctor, fly};
use brant_examples::logs::{Fault, px4_log};

/// A new empty folder with the log of a flight in it.
fn folder_with_log(name: &str, fault: Fault) -> (PathBuf, PathBuf) {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("doctor").join(name);
    if folder.exists() {
        fs::remove_dir_all(&folder).unwrap();
    }
    fs::create_dir_all(&folder).unwrap();
    let log = folder.join("flight.ulg");
    fs::write(&log, px4_log(fault, 1)).unwrap();
    (folder, log)
}

fn brant(arguments: &[&str], folder: &Path) -> Output {
    Command::new(env!("CARGO_BIN_EXE_brant"))
        .arg("doctor")
        .args(arguments)
        .current_dir(folder)
        .output()
        .unwrap()
}

#[test]
fn findings_are_printed_and_written() {
    let (folder, _) = folder_with_log("written", Fault::GnssJump);
    let shorthand = brant(
        &["flight.ulg", "--html", "report.html", "--json", "report.json"],
        &folder,
    );
    assert_eq!(shorthand.status.code(), Some(0));
    let text = String::from_utf8(shorthand.stdout).unwrap();
    assert!(text.contains("SERIOUS [rule 4] The estimator refused the GNSS position"));
    let html = fs::read_to_string(folder.join("report.html")).unwrap();
    assert!(html.contains("<title>flight.ulg: brant doctor</title>"));
    let json: serde_json::Value = serde_json::from_slice(&fs::read(folder.join("report.json")).unwrap()).unwrap();
    assert_eq!(json["worst"], "serious");

    let explicit = brant(
        &["check", "flight.ulg", "--html", "check.html", "--json", "check.json"],
        &folder,
    );
    assert_eq!(explicit.status.code(), Some(0));
    assert_eq!(String::from_utf8(explicit.stdout).unwrap(), text);
    assert_eq!(fs::read_to_string(folder.join("check.html")).unwrap(), html);
    assert_eq!(
        fs::read_to_string(folder.join("check.json")).unwrap(),
        fs::read_to_string(folder.join("report.json")).unwrap()
    );
}

#[test]
fn the_exit_code_says_how_bad_it_is() {
    // The heading that jumps is a warning.
    let (folder, _) = folder_with_log("code", Fault::HeadingReset);
    for (limit, code) in [("note", 3), ("warning", 3), ("serious", 0)] {
        for arguments in [
            &["flight.ulg", "--fail-on", limit][..],
            &["check", "flight.ulg", "--fail-on", limit],
        ] {
            let output = brant(arguments, &folder);
            assert_eq!(output.status.code(), Some(code), "{limit} {arguments:?}");
            assert!(output.stdout.starts_with(b"PX4 1.16.0"));
        }
    }
    let (folder, _) = folder_with_log("good", Fault::None);
    let output = brant(&["flight.ulg", "--fail-on", "note"], &folder);
    assert_eq!(output.status.code(), Some(0));
}

#[test]
fn what_cannot_be_read_is_an_error() {
    let (folder, _) = folder_with_log("errors", Fault::None);
    fs::write(folder.join("notes.txt"), "no log").unwrap();
    let output = brant(&["notes.txt", "--fail-on", "serious"], &folder);
    assert_eq!(output.status.code(), Some(1));
    let error = String::from_utf8(output.stderr).unwrap();
    assert_eq!(
        error,
        "error: notes.txt: not a PX4 ULog, an ArduPilot DataFlash log or a Brant log\n"
    );
}

#[test]
fn the_log_is_never_replaced() {
    let (folder, log) = folder_with_log("replaced", Fault::None);
    let before = fs::read(&log).unwrap();
    for arguments in [
        &["flight.ulg", "--html", "../replaced/flight.ulg"][..],
        &["check", "flight.ulg", "--json", "../replaced/flight.ulg"],
    ] {
        let output = brant(arguments, &folder);
        assert_eq!(output.status.code(), Some(1));
        assert_eq!(fs::read(&log).unwrap(), before);
    }
    #[cfg(unix)]
    {
        let alias = folder.join("hard-link.json");
        fs::hard_link(&log, &alias).unwrap();
        let output = brant(&["check", "flight.ulg", "--json", "hard-link.json"], &folder);
        assert_eq!(output.status.code(), Some(1));
        assert_eq!(fs::read(&log).unwrap(), before);
    }
}

#[test]
fn reports_refuse_shared_destinations_before_reading_the_log() {
    let (folder, _) = folder_with_log("shared-report", Fault::None);
    for arguments in [
        &["check", "missing.ulg", "--html", "report", "--json", "./report"][..],
        &["outage", "missing.ulg", "--plot", "report", "--json", "./report"],
    ] {
        let output = brant(arguments, &folder);
        assert_eq!(output.status.code(), Some(1));
        assert!(String::from_utf8_lossy(&output.stderr).contains("choose a separate path"));
        assert!(!folder.join("report").exists());
    }
}

#[test]
fn doctor_without_arguments_shows_help_and_top_level_budget_and_outage_are_gone() {
    let (folder, _) = folder_with_log("cli-shape", Fault::None);
    let help = brant(&[], &folder);
    assert_eq!(help.status.code(), Some(2));
    let stderr = String::from_utf8(help.stderr).unwrap();
    for word in ["check", "outage", "budget", "compare"] {
        assert!(stderr.contains(word), "missing {word} in: {stderr}");
    }

    for removed in ["budget", "outage"] {
        let output = Command::new(env!("CARGO_BIN_EXE_brant"))
            .arg(removed)
            .current_dir(&folder)
            .output()
            .unwrap();
        assert_eq!(output.status.code(), Some(2), "{removed}");
        let stderr = String::from_utf8(output.stderr).unwrap();
        assert!(stderr.contains("unrecognized subcommand"), "{removed}: {stderr}");
    }
}

#[test]
fn a_flight_of_brant_is_read_too() {
    let (folder, _) = folder_with_log("brant", Fault::None);
    let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/multirotor.toml");
    let mut config = FlightConfig::read(&example).unwrap();
    config.output.folder.clone_from(&folder);
    fly::run(&config).unwrap();
    let diagnosis = doctor::examine(&folder.join("flight.mcap")).unwrap();
    assert_eq!(diagnosis.autopilot, "Brant");
    assert!(diagnosis.in_the_air.unwrap() > 100.0);
    assert!(diagnosis.worst <= Some(Severity::Note), "{:?}", diagnosis.findings());
}

/// The drive of a robot through its rooms.
#[test]
fn a_log_that_is_nowhere_on_the_earth_is_read_as_far_as_that_goes() {
    let (folder, _) = folder_with_log("local", Fault::None);
    let run = |arguments: &[&str]| {
        let output = Command::new(env!("CARGO_BIN_EXE_brant"))
            .args(arguments)
            .current_dir(&folder)
            .output()
            .unwrap();
        let words = [output.stdout, output.stderr].concat();
        (output.status.code(), String::from_utf8(words).unwrap())
    };
    let (code, words) = run(&["drive", "--to", "5.5,3", "-o", "."]);
    assert_eq!(code, Some(0), "{words}");

    let (code, words) = run(&["doctor", "drive.mcap", "--json", "report.json", "--html", "report.html"]);
    assert_eq!(code, Some(0), "{words}");
    assert!(words.contains("in a local frame, nowhere on the Earth"), "{words}");
    for rule in ["10. Delay of the GNSS receiver: ", "12. GNSS quality and jumps: "] {
        let line = words.lines().find(|line| line.contains(rule)).unwrap();
        assert!(line.contains("there is no GNSS in a local frame"), "{line}");
    }
    let json: serde_json::Value = serde_json::from_slice(&fs::read(folder.join("report.json")).unwrap()).unwrap();
    assert_eq!(json["is_local"], true);
    let html = fs::read_to_string(folder.join("report.html")).unwrap();
    assert!(html.contains("in a local frame, nowhere on the Earth"));

    let (code, words) = run(&["doctor", "outage", "drive.mcap"]);
    assert_eq!(code, Some(1));
    assert!(words.contains("there is no GNSS to lose"), "{words}");
    let (code, words) = run(&["convert", "drive.mcap", "-o", "again.mcap"]);
    assert_eq!(code, Some(1));
    assert!(words.contains("nowhere on the Earth"), "{words}");
    let (code, words) = run(&["convert", "drive.mcap", "-o", "drive.parquet"]);
    assert_eq!(code, Some(0), "{words}");
}

#[test]
fn a_log_that_no_filter_can_start_on_is_not_converted() {
    let (folder, _) = folder_with_log("converted", Fault::None);
    let output = Command::new(env!("CARGO_BIN_EXE_brant"))
        .args(["convert", "flight.ulg", "-o", "flight.mcap"])
        .current_dir(&folder)
        .output()
        .unwrap();
    assert_eq!(output.status.code(), Some(1));
    let words = String::from_utf8(output.stderr).unwrap();
    assert!(words.contains("no data of the IMU"), "{words}");
    assert!(!folder.join("flight.mcap").exists());
}

/// Runs `brant convert flight.ulg` with more `arguments`, and gives the exit code with what it printed.
fn convert(folder: &Path, arguments: &[&str]) -> (Option<i32>, String) {
    let output = Command::new(env!("CARGO_BIN_EXE_brant"))
        .args(["convert", "flight.ulg"])
        .args(arguments)
        .current_dir(folder)
        .output()
        .unwrap();
    let words = [output.stdout, output.stderr].concat();
    (output.status.code(), String::from_utf8(words).unwrap())
}

#[test]
fn the_name_of_the_output_says_what_a_log_becomes() {
    let (folder, _) = folder_with_log("exported", Fault::None);
    let (code, words) = convert(&folder, &["-o", "flight.parquet"]);
    assert_eq!(code, Some(0), "{words}");
    assert!(words.starts_with("signals: "), "{words}");
    assert!(folder.join("flight.parquet").exists());

    let (code, words) = convert(&folder, &["-o", "flight.csv"]);
    assert_eq!(code, Some(1));
    assert!(words.contains(".mcap or .parquet"), "{words}");
    let (code, words) = convert(&folder, &["-o", "other.parquet", "--gnss-delay-s", "0.1"]);
    assert_eq!(code, Some(1));
    assert!(words.contains("only for a .mcap file"), "{words}");
}

//! What the estimator is told of its start, from a config.

#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};

use brant_cli::config::{FlightConfig, SailConfig};
use brant_cli::{fly, sail};

const USUAL_IN_THE_AIR: &str = "position_m = 2.0\nvelocity_m_s = 0.2\ntilt_deg = 1.0\nheading_deg = 2.0";
const USUAL_BIASES: &str = "accel_bias_m_s2 = 0.03\ngyro_bias_rad_s = 0.001\nbaro_bias_m = 42.0\nmag_bias_ut = 1.0";

/// A folder of its own for each flight.
fn new_folder() -> PathBuf {
    static COUNT: AtomicUsize = AtomicUsize::new(0);
    let number = COUNT.fetch_add(1, Ordering::Relaxed);
    Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("start-uncertainty-{number}"))
}

/// A flight of a few seconds along a leg, or that of a mission file.
fn flight(uncertainty: &str, mission: Option<&Path>, folder: &Path) -> FlightConfig {
    let way = mission.map_or_else(
        || "[[leg]]\nkind = \"line\"\nnorth_m = 20.0\neast_m = 0.0\nheight_m = 250.0\nspeed_m_s = 5.0".to_owned(),
        |file| format!("[mission]\nfile = \"{}\"", file.display()),
    );
    let text = format!(
        r#"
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
        [start_uncertainty]
        {uncertainty}
        [guidance]
        kind = "line-of-sight"
        [controller]
        kind = "geometric"
        {way}
        [output]
        folder = "{}"
        "#,
        folder.display()
    );
    toml::from_str(&text).unwrap_or_else(|error| panic!("{error}\n{text}"))
}

fn mission_file(folder: &Path) -> PathBuf {
    fs::create_dir_all(folder).unwrap();
    let file = folder.join("mission.toml");
    let items = "[[item]]\nkind = \"take-off\"\nheight_m = 5.0\n[[item]]\nkind = \"land\"\n";
    fs::write(&file, items).unwrap();
    file
}

fn log_of(uncertainty: &str, on_a_mission: bool) -> Vec<u8> {
    let folder = new_folder();
    let mission = on_a_mission.then(|| mission_file(&folder));
    let results = folder.join("results");
    fly::run(&flight(uncertainty, mission.as_deref(), &results)).unwrap();
    let log = fs::read(results.join("flight.mcap")).unwrap();
    fs::remove_dir_all(folder).unwrap();
    log
}

fn refusal(uncertainty: &str, on_a_mission: bool) -> String {
    let folder = new_folder();
    let mission = on_a_mission.then(|| mission_file(&folder));
    let config = flight(uncertainty, mission.as_deref(), &folder.join("results"));
    fly::check(&config).unwrap_err().to_string()
}

/// Whoever writes down the numbers that the documentation gives flies the same bits.
#[test]
fn the_usual_numbers_change_nothing() {
    let all = format!("{USUAL_IN_THE_AIR}\n{USUAL_BIASES}");
    assert!(log_of("", false) == log_of(&all, false), "legs");
    assert!(log_of("", true) == log_of(USUAL_BIASES, true), "a mission");
}

#[test]
fn every_number_changes_a_flight_that_begins_in_the_air() {
    let usual = log_of("", false);
    for number in [
        "position_m = 4.0",
        "velocity_m_s = 0.4",
        "tilt_deg = 2.0",
        "heading_deg = 4.0",
        "accel_bias_m_s2 = 0.06",
        "gyro_bias_rad_s = 0.002",
        "baro_bias_m = 10.0",
        "mag_bias_ut = 2.0",
    ] {
        assert!(usual != log_of(number, false), "{number}");
    }
}

#[test]
fn a_vehicle_that_waits_is_told_of_its_sensors_but_measures_its_start() {
    assert!(
        log_of("", true) != log_of("accel_bias_m_s2 = 0.06", true),
        "the accelerometer"
    );
    for key in ["position_m", "velocity_m_s", "tilt_deg", "heading_deg"] {
        let refusal = refusal(&format!("{key} = 1.0"), true);
        assert!(
            refusal.starts_with("[start_uncertainty]") && refusal.contains(key),
            "{refusal}"
        );
    }
}

#[test]
fn nothing_is_certain() {
    for number in ["0.0", "-1.0", "nan", "inf"] {
        let refusal = refusal(&format!("baro_bias_m = {number}"), false);
        assert!(refusal.contains("baro_bias_m"), "{refusal}");
    }
}

#[test]
fn a_boat_is_told_of_its_sensors_too() {
    let folder = new_folder();
    let mut config = SailConfig::new(mission_file(&folder), folder.join("results"));
    config.start_uncertainty.position_m = Some(1.0);
    let refusal = sail::check(&config).unwrap_err().to_string();
    assert!(refusal.contains("position_m"), "{refusal}");
}

/// Whoever replays a log with the config of a simulation is told that the numbers don't count there.
#[test]
fn a_replay_and_real_sensors_refuse_it() {
    let folder = new_folder();
    fs::create_dir_all(&folder).unwrap();
    let table = "[start_uncertainty]\nposition_m = -1.0\n";
    let recording = "[source]\nkind = 'recording'\npath = 'nowhere.mcap'\n";
    let hardware = "[source]\nkind = 'hardware'\n[source.gnss]\nport = 'no-gnss'\n\
                    [source.imu]\nbus = 'no-spi'\nx_axis = 'forward'\ny_axis = 'left'\n";
    let output = format!("[output]\nfolder = '{}'\n", folder.join("out").display());
    let simulation = "[source]\nkind = 'simulator'\nseed = 1\n[vehicle]\nkind = 'multirotor'\n[estimator]\nkind = 'ekf'\n\
                      [guidance]\nkind = 'line-of-sight'\n[controller]\nkind = 'geometric'\n";
    let boat = simulation.replace("multirotor", "two-propellers").replace(
        "[controller]\nkind = 'geometric'\n",
        &format!("[mission]\nfile = '{}'\n", mission_file(&folder).display()),
    );
    for (command, text, replay) in [
        ("fly", recording, false),
        ("fly", hardware, false),
        ("fly", simulation, true),
        (
            "sail",
            &*recording.replacen("[source]", "[vehicle]\nkind = 'two-propellers'\n[source]", 1),
            false,
        ),
        ("sail", &*boat, true),
    ] {
        let path = folder.join("config.toml");
        fs::write(&path, format!("{text}{table}{output}")).unwrap();
        let mut brant = Command::new(env!("CARGO_BIN_EXE_brant"));
        brant.arg(command).arg(&path);
        if replay {
            brant.args(["--replay", "nowhere.mcap"]);
        }
        let output = brant.output().unwrap();
        let error = String::from_utf8(output.stderr).unwrap();
        assert!(
            !output.status.success() && error.contains("[start_uncertainty]: only a simulation"),
            "{command} {text}: {error}"
        );
    }
}

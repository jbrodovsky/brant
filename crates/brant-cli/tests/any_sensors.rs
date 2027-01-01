//! Vehicles with any sensors, or hardly any. What counts is how certain they are of their own state.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};

use brant_cli::config::{DriveFile, FlightConfig, MavlinkConfig, OdometryConfig, SailConfig};
use brant_cli::drive::{DriveConfig, Stopped, run as drive};
use brant_cli::{fly, sail};

const IMU: &str = "[sensors.imu]\n";
const BARO: &str = "[sensors.baro]\n";
const MAG: &str = "[sensors.mag]\n";
const GNSS: &str = "[sensors.gnss]\n";
const TOLD: &str = "[start_uncertainty]\nheading_deg = 2.0\n";

/// An empty folder for the output of one test.
fn folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("any_sensors").join(name);
    fs::create_dir_all(&folder).unwrap();
    folder
}

/// A mission of 40 m there and back for a multirotor, or of ten times that for a fixed-wing.
fn mission(folder: &Path, kind: &str) -> PathBuf {
    let (height, north) = if kind == "fixed-wing" {
        (60.0, 400.0)
    } else {
        (10.0, 40.0)
    };
    let text = format!(
        "[[item]]\nkind = \"take-off\"\nheight_m = {height:.1}\n[[item]]\nkind = \"waypoint\"\nnorth_m = {north:.1}\n\
         east_m = 0.0\nheight_m = {height:.1}\n[[item]]\nkind = \"return\"\n[[item]]\nkind = \"land\"\n"
    );
    let file = folder.join("mission.toml");
    fs::write(&file, text).unwrap();
    file
}

/// A flight from the ground without wind. `sections` has its sensors and its limits.
fn flight(name: &str, kind: &str, sections: &str) -> FlightConfig {
    let folder = folder(name);
    let mission = mission(&folder, kind);
    let text = format!(
        "[source]\nkind = \"simulator\"\nseed = 1\ndate = 2026-06-21\n[source.start]\nlatitude_deg = 45.0\n\
         longitude_deg = 10.0\nheight_m = 250.0\ncourse_deg = 30.0\n[source.wind]\nkind = \"none\"\n[vehicle]\n\
         kind = \"{kind}\"\n{sections}[estimator]\nkind = \"ekf\"\n[guidance]\nkind = \"line-of-sight\"\n[controller]\n\
         kind = \"geometric\"\n[mission]\nfile = {mission:?}\n[output]\nfolder = {:?}\n",
        folder.join("out")
    );
    let file = folder.join("flight.toml");
    fs::write(&file, text).unwrap();
    FlightConfig::read(&file).unwrap()
}

/// A flight 60 m above the ground.
fn imu_alone(kind: &str, sensors: &str, seed: u32, wind: &str) -> FlightConfig {
    let name = format!("imu_alone_{kind}_{seed}");
    flight(&name, kind, &format!("{IMU}{sensors}{TOLD}"));
    let file = folder(&name).join("flight.toml");
    let text = fs::read_to_string(&file).unwrap();
    let text = text
        .replace("seed = 1\n", &format!("seed = {seed}\n"))
        .replace("[source.wind]\nkind = \"none\"\n", wind);
    fs::write(&file, text).unwrap();
    mission(&folder(&name), "fixed-wing");
    FlightConfig::read(&file).unwrap()
}

/// `examples/{example}.toml` with each of these texts replaced by the other.
fn example(name: &str, example: &str, changes: &[[&str; 2]]) -> PathBuf {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mut text = fs::read_to_string(root.join(format!("examples/{example}.toml"))).unwrap();
    for [before, after] in changes {
        assert!(text.contains(before), "no {before}");
        text = text.replace(before, after);
    }
    let folder = folder(name);
    let text = text
        .replace("\"examples/", &format!("\"{}/examples/", root.display()))
        .replace("\"target/", &format!("\"{}/", folder.display()));
    let file = folder.join("config.toml");
    fs::write(&file, text).unwrap();
    file
}

fn trip(name: &str, changes: &[[&str; 2]]) -> SailConfig {
    SailConfig::read(&example(name, "sail-without-gnss", changes)).unwrap()
}

#[test]
fn no_choice_of_sensors_is_refused() {
    let optional = [
        BARO,
        MAG,
        GNSS,
        "[sensors.airspeed]\n",
        "[sensors.range]\n",
        "[[sensors.odometry]]\nkind = \"visual\"\n",
    ];
    for choice in 0..1_u32 << optional.len() {
        let chosen = (0..).zip(optional).filter(|(bit, _)| choice >> bit & 1 == 1);
        let sensors: String = std::iter::once(IMU).chain(chosen.map(|(_, sensor)| sensor)).collect();
        for kind in ["multirotor", "fixed-wing"] {
            if let Err(refused) = fly::check(&flight("choice", kind, &sensors)) {
                panic!("{kind}, {sensors}: {refused}");
            }
        }
    }
}

/// Nothing shows its heading, and nobody has told it, so it could set out in any direction.
#[test]
fn an_unknown_heading_keeps_a_vehicle_on_the_ground() {
    let error = fly::run(&flight("unknown", "multirotor", IMU)).unwrap_err().to_string();
    for part in [
        "uncertain by 104 degrees, and 30 are allowed",
        "[sensors.mag]",
        "`heading_deg`",
        "[start_uncertainty]",
    ] {
        assert!(error.contains(part), "no {part} in: {error}");
    }
}

/// A good gyroscope feels how the Earth turns, and that points north.
#[test]
fn a_good_gyroscope_finds_the_heading_without_a_magnetometer() {
    for (grade, kind) in [
        ("tactical", "multirotor"),
        ("navigation", "multirotor"),
        ("navigation", "fixed-wing"),
    ] {
        let sections = format!("[sensors.imu]\nmodel = \"{grade}\"\n{BARO}{GNSS}");
        let config = flight(&format!("north_{grade}_{kind}"), kind, &sections);
        let summary = fly::run(&config).unwrap_or_else(|error| panic!("{grade}, {kind}: {error}"));
        println!("{grade}, {kind}: {summary}");
        let mission = summary.mission.unwrap();
        assert!(
            mission.failsafes.is_empty() && mission.touchdown.is_some(),
            "{grade}, {kind}: {mission:?}"
        );
    }
}

/// With GNSS, it finds its heading as it moves.
#[test]
fn it_flies_with_an_unknown_heading_if_the_config_allows_that() {
    let allowed = "[arming]\nheading_deg = 110.0\n[failsafe]\nheading_deg = 180.0\n";
    let sections = format!("{IMU}{BARO}{GNSS}{allowed}");
    let summary = fly::run(&flight("allowed", "multirotor", &sections)).unwrap();
    let mission = summary.mission.unwrap();
    assert!(
        mission.failsafes.is_empty() && mission.touchdown.is_some(),
        "{mission:?}"
    );
}

#[test]
fn an_aircraft_without_gnss_flies_until_its_position_is_too_uncertain() {
    for (kind, sections) in [
        ("multirotor", format!("{IMU}{BARO}{MAG}")),
        ("multirotor", format!("{IMU}{BARO}{TOLD}")),
        ("fixed-wing", format!("{IMU}{BARO}[sensors.airspeed]\n{TOLD}")),
    ] {
        let config = flight("without_gnss", kind, &sections);
        let warning = fly::warning(&config).unwrap().unwrap();
        assert!(warning.contains("[sensors.gnss]"), "{warning}");
        let mission = fly::run(&config).unwrap().mission.unwrap();
        assert!(!mission.failsafes.is_empty(), "{kind}, {sections}");
        assert!(mission.touchdown.is_some(), "{kind}, {sections}");
    }
}

/// Nothing shows these aircraft how high they are or how fast they sink.
#[test]
fn an_aircraft_with_an_imu_alone_comes_down_and_notices_the_ground() {
    let gusts = "[source.wind]\nkind = \"gusts\"\nto_north_m_s = -4.8\nto_east_m_s = 3.6\nspeed_at_20_feet_m_s = 15.4\n\
                 height_above_ground_m = 30.0\nairspeed_m_s = 25.0\n";
    for (kind, sensors, hardest) in [
        ("multirotor", "", 5.5),
        ("fixed-wing", "", 4.5),
        ("fixed-wing", "[sensors.airspeed]\n", 4.5),
    ] {
        for (seed, wind) in (1..=4).flat_map(|seed| [(seed, "[source.wind]\nkind = \"none\"\n"), (seed, gusts)]) {
            let config = imu_alone(kind, sensors, seed, wind);
            let mission = fly::run(&config).unwrap().mission.unwrap();
            let context = format!("{kind}, {sensors}, seed {seed}, {wind}");
            assert!(!mission.failsafes.is_empty(), "{context}");
            let sink_rate = mission.touchdown.expect(&context).sink_rate.value;
            println!("{context}: {sink_rate:.2} m/s");
            assert!(sink_rate < hardest, "{context}: {sink_rate} m/s");
        }
    }
}

/// A lidar that scans level shows where the vehicle is, but not how high.
#[test]
fn it_warns_of_a_missing_height_whatever_shows_the_position() {
    let comes_down_harder = "comes down harder";
    let room = |name: &str, pose: &str| {
        let pose = ["\"motion-capture\"\n", pose];
        let changes = [pose, ["[sensors.baro]\n", ""], ["[sensors.range]\n", ""]];
        FlightConfig::read(&example(name, "room", &changes)).unwrap()
    };
    let said = fly::warning(&room("flat_lidar", "\"flat-lidar\"\n")).unwrap().unwrap();
    assert!(said.contains(comes_down_harder), "{said}");
    assert!(!said.contains("its position"), "{said}");
    assert_eq!(fly::warning(&room("cameras", "\"motion-capture\"\n")).unwrap(), None);

    let on_the_earth = |sensors: &str| {
        let config = flight("no_height", "multirotor", &format!("{IMU}{sensors}{TOLD}"));
        fly::warning(&config).unwrap()
    };
    let said = on_the_earth("").unwrap();
    assert!(
        said.contains(comes_down_harder) && said.contains("its position"),
        "{said}"
    );
    assert!(on_the_earth("[sensors.range]\n").unwrap().contains(comes_down_harder));
    assert_eq!(on_the_earth(GNSS), None);
}

/// Another program can show a flight its position and its height as well.
#[test]
fn it_warns_of_nothing_missing_if_another_program_shows_it() {
    let mut config = FlightConfig::read(&example(
        "no_pose",
        "room",
        &[["[sensors.baro]\n", ""], ["[sensors.range]\n", ""]],
    ))
    .unwrap();
    config.local_frame.as_mut().unwrap().pose = None;
    assert!(fly::warning(&config).unwrap().unwrap().contains("[mavlink.odometry]"));
    config.mission = None;
    config.mavlink = Some(MavlinkConfig {
        odometry: Some(OdometryConfig::default()),
        ..MavlinkConfig::default()
    });
    assert_eq!(fly::warning(&config).unwrap(), None);
}

/// The multirotor that is allowed less comes down before it has got anywhere.
#[test]
fn the_config_says_when_the_navigation_is_lost() {
    let ends = ["", "[failsafe]\nposition_m = 6.0\nlasting_s = 1.0\n"].map(|limits| {
        let sections = format!("{IMU}{BARO}{MAG}{limits}");
        let mission = fly::run(&flight("limits", "multirotor", &sections))
            .unwrap()
            .mission
            .unwrap();
        mission.failsafes[0].0.as_seconds()
    });
    assert!(ends[1] < ends[0] - 10.0, "{ends:?}");
}

#[test]
fn a_boat_finds_back_to_its_mooring_without_gnss() {
    let summary = sail::run(&trip("boat", &[])).unwrap();
    let mission = summary.mission.unwrap();
    assert!(mission.failsafes.is_empty(), "{mission:?}");
}

#[test]
fn a_flight_in_a_room_needs_no_source_of_positions() {
    let without = [
        ["[navigation.pose]\nkind = \"motion-capture\"", ""],
        ["pose_outage", "#pose_outage"],
    ];
    let config = FlightConfig::read(&example("room", "room", &without)).unwrap();
    let mission = fly::run(&config).unwrap().mission.unwrap();
    assert!(
        !mission.failsafes.is_empty() && mission.touchdown.is_some(),
        "{mission:?}"
    );
}

#[test]
fn limits_that_make_no_sense_are_refused() {
    for (limits, parts) in [
        ("[arming]\nposition_m = 60.0\n", ["[failsafe]", "position_m"]),
        ("[failsafe]\nheading_deg = 5.0\n", ["[failsafe]", "heading_deg"]),
        ("[failsafe]\nlasting_s = 0.0\n", ["[failsafe]", "lasting_s"]),
        ("[failsafe]\ntilt_deg = -1.0\n", ["[failsafe]", "tilt_deg"]),
        ("[arming]\nvelocity_m_s = nan\n", ["[arming]", "velocity_m_s"]),
    ] {
        let config = flight("refused", "multirotor", &format!("{IMU}{GNSS}{MAG}{limits}"));
        let error = fly::check(&config).unwrap_err().to_string();
        assert!(parts.iter().all(|part| error.contains(part)), "{limits}: {error}");
    }
}

/// A robot stays level on its floor. What it does have, the config can change.
#[test]
fn a_robot_has_limits_too() {
    let robot = |name: &str, limits: &str| {
        let limits = format!("{limits}\n[output]");
        let file = example(name, "drive", &[["[output]", &limits]]);
        DriveConfig::try_from(&DriveFile::read(&file).unwrap()).unwrap()
    };
    for (limits, part) in [
        ("[arming]\nheight_m = 1.0", "height_m"),
        ("[failsafe]\ntilt_deg = 9.0", "tilt_deg"),
        ("[arming]\nmost_imu_noise = 2.0", "most_imu_noise"),
    ] {
        let error = drive(&robot("robot", limits)).unwrap_err().to_string();
        assert!(error.contains(part), "{limits}: {error}");
    }
    let strict = "[failsafe]\nposition_m = 0.001\nlasting_s = 0.1\n[arming]\nposition_m = 0.0005";
    let summary = drive(&robot("strict", strict)).unwrap();
    let Some(Stopped::Disarmed(reason)) = summary.stopped else {
        panic!("{summary}");
    };
    assert_eq!(reason, "the position is too uncertain");
}

//! The gains of the controllers and the response of the vehicles, from a config.

#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};

use brant_cli::config::{FlightConfig, SailConfig};
use brant_cli::{fly, sail};

/// A folder of its own for each flight.
fn new_folder() -> PathBuf {
    static COUNT: AtomicUsize = AtomicUsize::new(0);
    let number = COUNT.fetch_add(1, Ordering::Relaxed);
    Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("gains-{number}"))
}

const COPTER: &str = "multirotor";
const AIRCRAFT: &str = "fixed-wing";

/// A flight of a few seconds. `response` and `gains` are what the sections of the vehicle and of the controller have beside the kind.
fn flight(vehicle: &str, response: &str, controller: &str, gains: &str, folder: &Path) -> FlightConfig {
    let (north, speed) = if vehicle == COPTER { (20.0, 5.0) } else { (150.0, 25.0) };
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
        speed_m_s = {speed:?}
        [source.wind]
        kind = "steady"
        to_north_m_s = 0.0
        to_east_m_s = 6.0
        [vehicle]
        kind = "{vehicle}"
        [vehicle.response]
        {response}
        [estimator]
        kind = "ekf"
        [guidance]
        kind = "line-of-sight"
        [controller]
        kind = "{controller}"
        {gains}
        [[leg]]
        kind = "line"
        north_m = {north:?}
        east_m = 0.0
        height_m = 250.0
        speed_m_s = {speed:?}
        [output]
        folder = "{}"
        "#,
        folder.display()
    );
    toml::from_str(&text).unwrap_or_else(|error| panic!("{error}\n{text}"))
}

fn log_of(vehicle: &str, response: &str, controller: &str, gains: &str) -> Vec<u8> {
    let folder = new_folder();
    fly::run(&flight(vehicle, response, controller, gains, &folder)).unwrap();
    let log = fs::read(folder.join("flight.mcap")).unwrap();
    fs::remove_dir_all(folder).unwrap();
    log
}

fn refusal(vehicle: &str, response: &str, controller: &str, gains: &str) -> String {
    let folder = new_folder();
    let config = flight(vehicle, response, controller, gains, &folder);
    fly::check(&config).unwrap_err().to_string()
}

const COPTER_RESPONSE: &str =
    "position_time_s = 0.6\nvelocity_time_s = 0.2\nwind_time_s = 2.0\napproach_speed_m_s = 3.0";
const AIRCRAFT_RESPONSE: &str =
    "course_time_s = 2.0\nheight_time_s = 4.0\nairspeed_time_s = 3.0\nlearning_time_s = 6.0\nclimb_gain = 2.0";

/// Whoever writes down the numbers that the documentation gives flies the same bits.
#[test]
fn the_usual_numbers_change_nothing() {
    let copter = "attitude_gain_n_m_per_rad = 3.0\nrate_gain_n_m_s_per_rad = 0.5";
    let aircraft = "attitude_gain_n_m_per_rad = 100.0\nrate_gain_n_m_s_per_rad = 10.0";
    for (vehicle, response, gains, integral) in [
        (COPTER, COPTER_RESPONSE, copter, "0.5"),
        (AIRCRAFT, AIRCRAFT_RESPONSE, aircraft, "10.0"),
    ] {
        let with_integral = format!("{gains}\nintegral_gain_n_m_per_rad = {integral}");
        for (controller, gains) in [("geometric", gains), ("pid", &with_integral)] {
            let usual = log_of(vehicle, "", controller, "");
            let stated = log_of(vehicle, response, controller, gains);
            assert!(usual == stated, "{vehicle} with {controller}");
        }
    }
}

#[test]
fn every_number_changes_the_flight() {
    let copter = log_of(COPTER, "", "pid", "");
    for response in [
        "position_time_s = 0.8",
        "velocity_time_s = 0.19",
        "wind_time_s = 1.5",
        "approach_speed_m_s = 0.2",
    ] {
        let changed = log_of(COPTER, response, "pid", "");
        assert!(changed != copter, "{response}");
    }
    for gains in [
        "attitude_gain_n_m_per_rad = 4.0",
        "rate_gain_n_m_s_per_rad = 0.6",
        "integral_gain_n_m_per_rad = 0.0",
    ] {
        assert!(log_of(COPTER, "", "pid", gains) != copter, "{gains}");
    }
    let aircraft = log_of(AIRCRAFT, "", "pid", "");
    for response in [
        "course_time_s = 2.5",
        "height_time_s = 5.0",
        "airspeed_time_s = 2.0",
        "learning_time_s = 8.0",
        "climb_gain = 1.0",
    ] {
        assert!(log_of(AIRCRAFT, response, "pid", "") != aircraft, "{response}");
    }
}

/// An attitude that follows more slowly than the vehicle should move makes it swing.
#[test]
fn numbers_that_do_not_go_together_are_refused_by_their_keys() {
    for (vehicle, response, gains, expected) in [
        (
            COPTER,
            "",
            "attitude_gain_n_m_per_rad = 2.0",
            "[controller]: attitude_gain_n_m_per_rad: 2 is too low for a `velocity_time_s` of 0.2 in `[vehicle.response]`, \
             which takes 2.170",
        ),
        (
            COPTER,
            "velocity_time_s = 0.1",
            "",
            "[controller]: attitude_gain_n_m_per_rad: 3 is too low for a `velocity_time_s` of 0.1",
        ),
        (
            AIRCRAFT,
            "",
            "attitude_gain_n_m_per_rad = 1.0",
            "[controller]: attitude_gain_n_m_per_rad: 1 is too low for a `course_time_s` of 2",
        ),
        (
            COPTER,
            "",
            "rate_gain_n_m_s_per_rad = 0.0",
            "[controller]: rate_gain_n_m_s_per_rad: it must be more than zero",
        ),
        (
            COPTER,
            "velocity_time_s = 1.0",
            "",
            "[vehicle.response]: position_time_s: it is less than 3 times `velocity_time_s`",
        ),
        (
            COPTER,
            "wind_time_s = 0.5",
            "",
            "[vehicle.response]: wind_time_s: it is less",
        ),
        (
            COPTER,
            "approach_speed_m_s = 9.0",
            "",
            "[vehicle.response]: approach_speed_m_s: it is too high",
        ),
        (
            AIRCRAFT,
            "climb_gain = -1.0",
            "",
            "[vehicle.response]: climb_gain: it isn't zero or more",
        ),
        (
            AIRCRAFT,
            "course_time_s = 0.0",
            "",
            "[vehicle.response]: course_time_s: it isn't a positive number",
        ),
    ] {
        let refusal = refusal(vehicle, response, "geometric", gains);
        assert!(refusal.contains(expected), "{refusal}");
    }
    let refusal = refusal(COPTER, "", "pid", "integral_gain_n_m_per_rad = -1.0");
    assert!(
        refusal.contains("integral_gain_n_m_per_rad: it must be zero or more"),
        "{refusal}"
    );
}

/// With too little damping, a multirotor swings more and more until it falls. An aircraft with wings has the air for that.
#[test]
fn a_multirotor_that_would_swing_is_refused() {
    for (controller, gains, damping) in [
        ("pid", "rate_gain_n_m_s_per_rad = 0.01", "-"),
        ("geometric", "rate_gain_n_m_s_per_rad = 0.15", "0.29"),
        // The rate gain is enough without the integral, but not with it.
        (
            "pid",
            "rate_gain_n_m_s_per_rad = 0.21\nintegral_gain_n_m_per_rad = 2.0",
            "0.13",
        ),
    ] {
        let refusal = refusal(COPTER, "", controller, gains);
        assert!(
            refusal.contains("[controller]: rate_gain_n_m_s_per_rad: ")
                && refusal.contains(&format!("with a damping of {damping}")),
            "{refusal}"
        );
    }
    let enough = "rate_gain_n_m_s_per_rad = 0.21\nintegral_gain_n_m_per_rad = 0.0";
    log_of(COPTER, "", "pid", enough);
    log_of(AIRCRAFT, "", "pid", "rate_gain_n_m_s_per_rad = 3.0");
}

#[test]
fn a_vehicle_has_only_its_own_response() {
    let read = |vehicle: &str, controller: &str, key: &str, gain: &str| {
        toml::from_str::<FlightConfig>(&format!(
            "[source]\nkind = 'simulator'\nseed = 1\n[vehicle]\nkind = '{vehicle}'\n[vehicle.response]\n{key}\n[estimator]\nkind = \
             'ekf'\n[guidance]\nkind = 'line-of-sight'\n[controller]\nkind = '{controller}'\n{gain}\n[output]\nfolder = 'x'\n"
        ))
        .map_err(|error| error.to_string())
    };
    read(
        COPTER,
        "pid",
        "velocity_time_s = 0.2",
        "integral_gain_n_m_per_rad = 0.5",
    )
    .unwrap();
    let error = read(COPTER, "pid", "course_time_s = 2.0", "").unwrap_err();
    assert!(error.contains("course_time_s"), "{error}");
    let error = read(COPTER, "geometric", "", "integral_gain_n_m_per_rad = 0.5").unwrap_err();
    assert!(error.contains("integral_gain_n_m_per_rad"), "{error}");
}

#[test]
fn a_boat_steers_with_the_gains_of_its_config() {
    let example = fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/harbour.toml")).unwrap();
    let mission = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/");
    let example = example.replace("\"examples/", &format!("\"{mission}"));
    let sail = |steering: &str| {
        let vehicle = "kind = \"two-propellers\"\n";
        assert!(example.contains(vehicle), "{example}");
        let text = example.replacen(vehicle, &format!("{vehicle}[vehicle.steering]\n{steering}\n"), 1);
        let folder = new_folder();
        let mut config: SailConfig = toml::from_str(&text).unwrap();
        config.output.folder.clone_from(&folder);
        sail::run(&config).map(|_| fs::read(folder.join("sail.mcap")).unwrap())
    };
    let usual = sail("").unwrap();
    let stated = "heading_time_s = 2.0\nturn_gain_n_m_s_per_rad = 130.0\nturn_integral_gain_n_m_per_rad = 100.0\n\
                  speed_gain_n_s_per_m = 90.0\nspeed_integral_gain_n_per_m = 60.0";
    assert!(sail(stated).unwrap() == usual);
    for line in ["heading_time_s = 3.0", "speed_gain_n_s_per_m = 80.0"] {
        assert!(sail(line).unwrap() != usual, "{line}");
    }
    let refusal = sail("speed_integral_gain_n_per_m = 0.0").unwrap_err().to_string();
    assert!(
        refusal.contains("[vehicle.steering]: speed_integral_gain_n_per_m: it must be more than zero"),
        "{refusal}"
    );
}

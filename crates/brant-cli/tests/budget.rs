//! What an error budget says, against flights in which the errors are truly smaller.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::path::Path;
use std::process::Command;

use brant_cli::budget::{self, Budget, BudgetError, Measure, Part};
use brant_cli::config::{FlightConfig, LegConfig, OutageConfig, SensorsConfig};
use brant_cli::fly::ErrorSource;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;

/// The multirotor of the examples on one straight leg, with no GNSS for 15 s of it. Its gyroscope is so noisy that this
/// costs the most, and the estimator knows.
fn flight() -> FlightConfig {
    let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    let mut config = FlightConfig::read(&examples.join("multirotor.toml")).unwrap();
    config.leg = vec![LegConfig::Line {
        north_m: 300.0,
        east_m: 0.0,
        height_m: 260.0,
        speed_m_s: 5.0,
    }];
    config.source.gnss_outage = Some(OutageConfig {
        begin_s: 20.0,
        duration_s: 15.0,
    });
    config.sensors = Some(with_gyro_noise(&config, 0.02));
    config.estimator.gyro_noise_rad_s_per_sqrt_hz = Some(0.02);
    config
}

fn with_gyro_noise(config: &FlightConfig, noise: f64) -> SensorsConfig {
    let mut sensors = config.sensors_on_board();
    sensors.imu.first_mut().unwrap().gyro_noise_rad_s_per_sqrt_hz = Some(noise);
    sensors
}

/// The budget says what a better gyroscope would bring, and then the flights have one.
#[test]
fn the_gain_that_it_promises_for_a_better_sensor_is_the_one_that_comes() {
    let config = flight();
    let told = budget::run(&config, 8).unwrap();
    let gyro = told.parts[0];
    assert_eq!(gyro.source, ErrorSource::GyroNoise, "{told}");
    assert_eq!(told.measure, Measure::LargestInOutage);
    assert!(told.left_over().abs() < 0.3, "{told}");
    assert!(told.without_any < 0.1 * told.whole, "{told}");

    let better = FlightConfig {
        sensors: Some(with_gyro_noise(&config, 0.01)),
        ..config
    };
    let better = budget::run(&better, 8).unwrap();
    let promised = told.whole_with(&gyro, 0.5);
    assert!(promised < 0.8 * told.whole, "{told}");
    assert!((better.whole / promised).value - 1.0 < 0.2, "{told}\n{better}");
    assert!((better.whole / promised).value - 1.0 > -0.2, "{told}\n{better}");
}

#[test]
fn a_sensor_that_is_not_on_board_costs_nothing() {
    let mut config = flight();
    config.sensors = Some(SensorsConfig {
        baro: None,
        mag: None,
        ..config.sensors_on_board()
    });
    (config.estimator.baro, config.estimator.mag) = (false, false);
    config.estimator.baro_bias_walk_m_per_sqrt_h = None;
    config.estimator.mag_bias_walk_ut_per_sqrt_h = None;
    let budget = budget::run(&config, 1).unwrap();
    let is_there = |source| budget.parts.iter().any(|part| part.source == source);
    assert!(!is_there(ErrorSource::Baro) && !is_there(ErrorSource::Mag), "{budget}");
    assert!(is_there(ErrorSource::Gnss) && is_there(ErrorSource::Start), "{budget}");
}

#[test]
fn what_can_not_be_compared_is_refused() {
    let config = flight();
    assert!(matches!(budget::run(&config, 0), Err(BudgetError::NoRuns)));
    let mut commanded = config.clone();
    commanded.mavlink = Some(toml::from_str("").unwrap());
    assert!(matches!(budget::run(&commanded, 1), Err(BudgetError::GroundStation)));
    let mut unusable = config;
    unusable.source.start.as_mut().unwrap().height_m = f64::NAN;
    let error = budget::run(&unusable, 1).unwrap_err().to_string();
    assert!(error.contains("height_m"), "{error}");
}

/// Its error over the flight would be another number than the one that was asked for.
#[test]
fn a_flight_that_is_over_before_its_outage_is_refused() {
    let mut config = flight();
    config.source.gnss_outage = Some(OutageConfig {
        begin_s: 1_000.0,
        duration_s: 15.0,
    });
    let error = budget::run(&config, 1).unwrap_err();
    assert!(
        matches!(error, BudgetError::OutageNotReached { seed: 1, .. }),
        "{error}"
    );
}

#[test]
fn the_command_says_why_there_is_no_budget() {
    let config = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/multirotor.toml");
    let output = Command::new(env!("CARGO_BIN_EXE_brant"))
        .args(["budget", "--runs", "0"])
        .arg(config)
        .output()
        .unwrap();
    assert!(!output.status.success());
    let said = String::from_utf8(output.stderr).unwrap();
    assert!(said.contains("at least one run"), "{said}");
}

/// A whole of 5 m, of which 4 m and 3 m are explained, and one of 10 m with the same parts.
#[test]
fn it_says_what_is_missing() {
    let meters = Length::new::<meter>;
    let part = |source, alone| Part {
        source,
        alone: meters(alone),
    };
    let budget = |whole| Budget {
        first_seed: 3,
        runs: 20,
        measure: Measure::OverFlight,
        whole: meters(whole),
        without_any: meters(0.0),
        parts: vec![part(ErrorSource::Gnss, 4.0), part(ErrorSource::Baro, 3.0)],
    };
    let (complete, incomplete) = (budget(5.0), budget(10.0));
    assert!(complete.left_over().abs() < 1e-12);
    assert!((incomplete.left_over() - 0.75).abs() < 1e-12);
    let without_gnss = complete.whole_with(&complete.parts[0], 0.0);
    assert!((without_gnss - meters(3.0)).abs() < meters(1e-12));
    let text = complete.to_string();
    for words in ["5.00 m", "seeds 3 to 22", "GNSS", "64", "36", "left over"] {
        assert!(text.contains(words), "no {words} in: {text}");
    }
}

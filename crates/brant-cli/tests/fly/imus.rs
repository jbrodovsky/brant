//! Vehicles with several IMUs, and IMUs that fail.

use std::path::Path;

use brant_cli::config::{FlightConfig, ImuConfig, ImuFailureConfig, ImuFailureKind, ImuKey, VehicleKind};
use brant_cli::fly::{self, FlightSummary};
use brant_cli::results;
use serde_json::json;
use strapdown::uom::si::length::{meter, millimeter};
use strapdown::{ImuId, ImuTrouble};
use strapdown_cli::log::LogItem;

use crate::common::{change_sensors, file, folder, one_line, read_log};

const VEHICLES: [VehicleKind; 2] = [VehicleKind::Multirotor, VehicleKind::FixedWing];
/// When an IMU fails, in seconds from the start.
const FAILS_AT_S: f64 = 4.0;

/// 12 s straight ahead with so many IMUs, whose results go into a folder with this name.
fn with_imus(vehicle: VehicleKind, count: usize, name: &str) -> FlightConfig {
    let mut config = one_line(vehicle, 12.0, &folder(name));
    change_sensors(&mut config, |sensors| sensors.imu = vec![ImuConfig::default(); count]);
    config
}

/// A failure of the first IMU. If it jumps, it turns too fast by 0.5 rad/s, and if it drifts, by 0.03 rad/s more each
/// second.
fn failure(kind: ImuFailureKind) -> ImuFailureConfig {
    let gyro_rad_s = match kind {
        ImuFailureKind::Jumps => [0.5, 0.0, 0.0],
        ImuFailureKind::Drifts => [0.03, 0.0, 0.0],
        ImuFailureKind::Stops | ImuFailureKind::Sticks => [0.0; 3],
    };
    ImuFailureConfig {
        imu: 0,
        kind,
        begin_s: FAILS_AT_S,
        duration_s: None,
        gyro_rad_s,
        accel_m_s2: [0.0; 3],
    }
}

fn assert_flew_well(summary: &FlightSummary) {
    let largest = summary.position_error.size.largest.get::<meter>();
    assert!(largest < 6.0, "{summary}");
}

#[test]
fn one_section_is_one_imu_and_each_of_several_is_one_too() {
    let toml = file(VehicleKind::Multirotor, "out".as_ref());
    let one: FlightConfig = toml::from_str(&toml).unwrap();
    let as_list: FlightConfig = toml::from_str(&toml.replace("[sensors.imu]", "[[sensors.imu]]")).unwrap();
    assert_eq!(one, as_list);

    let three = "[[sensors.imu]]\nmodel = 'icm42688p'\n[[sensors.imu]]\n[[sensors.imu]]";
    let three: FlightConfig = toml::from_str(&toml.replace("[sensors.imu]", three)).unwrap();
    let scales: Vec<_> = (three.sensors.unwrap().imu.iter()).map(|imu| imu.noise_scale).collect();
    assert_eq!(scales, [5.0, 5.0, 4.0]);
}

#[test]
fn spare_imus_change_nothing_as_long_as_no_imu_fails() {
    let positions = |count: usize| {
        let config = with_imus(VehicleKind::Multirotor, count, &format!("healthy_imus_{count}"));
        let summary = fly::run(&config).unwrap();
        assert!(summary.imu_switches.is_empty(), "{summary}");
        let position = |item: &LogItem| match item {
            LogItem::Solution { solution, .. } => Some(solution.position),
            _ => None,
        };
        let items = read_log(&config.output.folder.join("flight.mcap"));
        items.iter().filter_map(position).collect::<Vec<_>>()
    };
    let one = positions(1);
    assert_ne!(one.len(), 0);
    for count in [2, 3] {
        let several = positions(count);
        assert_eq!(several.len(), one.len());
        for (several, one) in several.iter().zip(&one) {
            let apart = (*several - *one).norm().get::<millimeter>();
            assert!(apart < 0.1, "{apart} millimeters with {count} IMUs");
        }
    }
}

#[test]
fn a_vehicle_with_three_imus_flies_on_when_one_fails() {
    for vehicle in VEHICLES {
        for (kind, trouble, found_after_s) in [
            (ImuFailureKind::Stops, ImuTrouble::Silent, 0.03),
            (ImuFailureKind::Sticks, ImuTrouble::Disagrees, 4.0),
            (ImuFailureKind::Jumps, ImuTrouble::Disagrees, 0.2),
            (ImuFailureKind::Drifts, ImuTrouble::Disagrees, 4.0),
        ] {
            let mut config = with_imus(vehicle, 3, &format!("failing_imu_{vehicle:?}_{kind:?}"));
            let brant_cli::config::FlightSource::Simulator { imu_failure, .. } = &mut config.source else {
                panic!("expected simulator source");
            };
            *imu_failure = vec![failure(kind)];
            let summary = fly::run(&config).unwrap();
            let [switch] = summary.imu_switches[..] else {
                panic!("{vehicle:?}, {kind:?}: not one switch: {summary}");
            };
            assert_eq!(switch.from, ImuId::FIRST, "{summary}");
            assert_eq!(switch.trouble, Some(trouble), "{vehicle:?}, {kind:?}: {summary}");
            let after = switch.time.as_seconds() - FAILS_AT_S;
            assert!(
                (0.0..found_after_s).contains(&after),
                "{vehicle:?}, {kind:?}: {summary}"
            );
            let results = &results::flight(&summary, None)["imu_switches"][0];
            assert_eq!((&results["from"], &results["to"]), (&json!(0), &json!(switch.to.0)));
            assert_flew_well(&summary);
        }
    }
}

#[test]
fn the_summary_says_which_imu_took_over_and_why() {
    let mut config = with_imus(VehicleKind::Multirotor, 3, "imu_switch_line");
    let brant_cli::config::FlightSource::Simulator { imu_failure, .. } = &mut config.source else {
        panic!("expected simulator source");
    };
    *imu_failure = vec![failure(ImuFailureKind::Stops)];
    let summary = fly::run(&config).unwrap().to_string();
    assert!(summary.contains("took over from IMU 0, which was silent."), "{summary}");
}

#[test]
fn of_two_imus_the_one_that_stops_is_left() {
    let mut config = with_imus(VehicleKind::Multirotor, 2, "two_imus");
    let brant_cli::config::FlightSource::Simulator { imu_failure, .. } = &mut config.source else {
        panic!("expected simulator source");
    };
    *imu_failure = vec![failure(ImuFailureKind::Stops)];
    let summary = fly::run(&config).unwrap();
    assert_eq!(summary.imu_switches.len(), 1, "{summary}");
    assert_flew_well(&summary);
}

#[test]
fn a_spare_imu_that_fails_changes_nothing() {
    let mut config = with_imus(VehicleKind::Multirotor, 3, "failing_spare_imu");
    let brant_cli::config::FlightSource::Simulator { imu_failure, .. } = &mut config.source else {
        panic!("expected simulator source");
    };
    *imu_failure = vec![ImuFailureConfig {
        imu: 2,
        ..failure(ImuFailureKind::Jumps)
    }];
    let summary = fly::run(&config).unwrap();
    assert!(summary.imu_switches.is_empty(), "{summary}");
    assert_flew_well(&summary);
}

/// The bias of a grade wavers, and a filter can only take that as a faster walk.
#[test]
fn the_estimator_is_told_of_a_bias_that_wavers() {
    let walk = |model: &str| {
        let toml = file(VehicleKind::Multirotor, "out".as_ref());
        let imu = format!("[sensors.imu]\nmodel = '{model}'\n");
        let config: FlightConfig = toml::from_str(&toml.replace("[sensors.imu]\n", &imu)).unwrap();
        config.estimator.gyro_bias_walk_rad_s_per_sqrt_s.unwrap()
    };
    assert!((walk("bmi088") - 1e-6).abs() < 1e-18);
    assert!(walk("consumer") > 2e-6, "{}", walk("consumer"));
}

/// The example flies a whole mission, from the ground to the ground, and one of its IMUs drifts on the way.
#[test]
fn the_example_with_three_imus_lands() {
    let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    let mut config = FlightConfig::read(&examples.join("three-imus.toml")).unwrap();
    config.mission.as_mut().unwrap().file = examples.join("demo/mission.toml");
    config.output.folder = folder("three_imus");
    let summary = fly::run(&config).unwrap();
    assert_eq!(summary.imu_switches.len(), 1, "{summary}");
    assert!(summary.mission.is_some() && summary.failures.is_empty(), "{summary}");
    assert_flew_well(&summary);
}

/// The IMU that fails while the vehicle stands may be the first one or a spare one.
#[test]
fn a_vehicle_does_not_take_off_without_all_its_imus() {
    let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    for (imu, kind, expected) in [
        (0, ImuFailureKind::Stops, "nothing usable from IMU 0"),
        (2, ImuFailureKind::Stops, "nothing usable from IMU 2"),
        (1, ImuFailureKind::Jumps, "IMU 1 contradicts the others"),
    ] {
        let mut config = FlightConfig::read(&examples.join("three-imus.toml")).unwrap();
        config.mission.as_mut().unwrap().file = examples.join("demo/mission.toml");
        config.output.folder = folder(&format!("grounded_imu_{imu}_{kind:?}"));
        let brant_cli::config::FlightSource::Simulator { imu_failure, .. } = &mut config.source else {
            panic!("expected simulator source");
        };
        *imu_failure = vec![ImuFailureConfig { imu, ..failure(kind) }];
        let error = fly::run(&config).unwrap_err().to_string();
        assert!(error.contains(expected), "no {expected} in: {error}");
    }
}

/// A spare IMU may be noisier than stated, too, and its own estimator is told.
#[test]
fn a_noisy_spare_imu_is_named_and_does_no_harm() {
    let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    let mut config = FlightConfig::read(&examples.join("three-imus.toml")).unwrap();
    config.mission.as_mut().unwrap().file = examples.join("demo/mission.toml");
    config.output.folder = folder("noisy_spare_imu");
    config.estimator.accel_noise_m_s2_per_sqrt_hz = Some(8.6e-3);
    config.estimator.gyro_noise_rad_s_per_sqrt_hz = Some(1.2e-3);
    config.for_every_imu = vec![ImuKey::AccelNoise, ImuKey::GyroNoise, ImuKey::NoiseScale];
    change_sensors(&mut config, |sensors| sensors.imu[2].noise_scale *= 4.0);
    let summary = fly::run(&config).unwrap();
    let noisy = summary.noisy_imu.unwrap();
    assert_eq!(noisy.imu, ImuId(2));
    let results = &results::flight(&summary, None)["noisy_imu"];
    assert_eq!(results["imu"], 2);
    assert_eq!(results["gyro_noise_over_stated"], noisy.excess.gyro);
    assert_flew_well(&summary);
}

#[test]
fn a_failure_that_cannot_be_is_refused() {
    let with = |failure| {
        let mut config = with_imus(VehicleKind::Multirotor, 1, "refused_imu_failure");
        let brant_cli::config::FlightSource::Simulator { imu_failure, .. } = &mut config.source else {
            panic!("expected simulator source");
        };
        *imu_failure = vec![failure];
        fly::run(&config).unwrap_err().to_string()
    };
    let stops = failure(ImuFailureKind::Stops);
    let jumps = failure(ImuFailureKind::Jumps);
    let no_more = ImuFailureConfig {
        gyro_rad_s: [0.0; 3],
        ..jumps
    };
    for (failure, expected) in [
        (ImuFailureConfig { imu: 1, ..stops }, "there is no number 1"),
        (no_more, "how far off the IMU is"),
        (
            ImuFailureConfig {
                gyro_rad_s: [0.1; 3],
                ..stops
            },
            "only for an IMU that jumps or drifts",
        ),
        (ImuFailureConfig { begin_s: -1.0, ..stops }, "begin_s"),
        (
            ImuFailureConfig {
                duration_s: Some(0.0),
                ..stops
            },
            "duration_s",
        ),
        (
            ImuFailureConfig {
                accel_m_s2: [f64::NAN; 3],
                ..jumps
            },
            "accel_m_s2",
        ),
    ] {
        let message = with(failure);
        assert!(message.contains(expected), "no {expected} in: {message}");
        assert!(message.contains("`[[source.imu_failure]]` number 1"), "{message}");
    }
}

#[test]
fn more_than_three_imus_are_refused() {
    let error = fly::run(&with_imus(VehicleKind::Multirotor, 4, "four_imus")).unwrap_err();
    assert!(error.to_string().contains("imu"), "{error}");
}

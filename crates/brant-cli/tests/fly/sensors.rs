//! Sensor packages: in the config of a flight or in a file of their own, and what the estimator learns from them.

use std::fs;
use std::path::Path;

use brant_cli::config::{FlightConfig, ImuConfig, OdometryKind, OdometrySensorConfig, SensorsConfig, VehicleKind};
use brant_cli::fly;
use strapdown::{MeasurementKind, SensorSample, SourceId};
use strapdown_cli::log::LogItem;
use strapdown_physics::ImuModel;

use crate::common::{change_sensors, file, folder, one_line, read_log};

/// A package that has every kind of sensor, as a file of its own.
const PACKAGE: &str = r#"
[imu]
model = "icm42688p"
noise_scale = 3

[[odometry]]
kind = "wheels"

[[odometry]]
kind = "visual"
delay_s = 0.1

[gnss]
model = "zedf9p-rtk"
lever_arm_m = [0.2, 0, -0.3]

[baro]
model = "bmp388"

[mag]
model = "rm3100"

[airspeed]

[range]
limit_m = 30
"#;

/// The flight of [`file`] with these sensors, and with these keys of the estimator beside its kind.
fn flight(sensors: &str, estimator: &str) -> String {
    let toml = file(VehicleKind::Multirotor, "out".as_ref());
    let (before, others) = toml.split_once("[sensors.imu]").unwrap();
    let (_, after) = others.split_once("[vehicle]").unwrap();
    let after = after.replace("baro = true\nmag = true\n", estimator);
    format!("{before}{sensors}\n[vehicle]{after}")
}

/// The package as `[sensors]` of a flight.
fn inside() -> String {
    PACKAGE
        .replace("[[", "[[sensors.")
        .replace("\n[", "\n[sensors.")
        .replace("[sensors.[sensors.", "[[sensors.")
}

#[test]
fn a_package_is_the_same_in_a_file_of_its_own() {
    let folder = folder("package_file");
    let (package, path) = (folder.join("x500.toml"), folder.join("flight.toml"));
    fs::write(&package, PACKAGE).unwrap();
    let by_name = format!("[sensors]\nfile = '{}'\n", package.display());
    fs::write(&path, flight(&by_name, "")).unwrap();
    let config = FlightConfig::read(&path).unwrap();
    assert_eq!(config, toml::from_str(&flight(&inside(), "")).unwrap());
    assert_eq!(config.sensors, Some(SensorsConfig::read(&package).unwrap()));
}

#[test]
fn a_mistake_in_the_file_of_a_package_names_that_file() {
    let folder = folder("package_mistakes");
    let (package, path) = (folder.join("x500.toml"), folder.join("flight.toml"));
    let by_name = format!("[sensors]\nfile = '{}'\n", package.display());
    let message = |sensors: &str| {
        fs::write(&path, flight(sensors, "")).unwrap();
        FlightConfig::read(&path).unwrap_err().to_string()
    };
    let missing = message(&by_name);
    assert!(missing.contains("x500.toml"), "{missing}");
    fs::write(&package, "[gnss]\ncolour = 1\n").unwrap();
    let unknown = message(&by_name);
    for part in ["x500.toml", "line 2", "unknown field `colour`"] {
        assert!(unknown.contains(part), "no {part} in: {unknown}");
    }
    let both = message(&format!("{by_name}[sensors.mag]\n"));
    assert!(
        both.contains("flight.toml") && both.contains("nothing can stand beside it"),
        "{both}"
    );
    let error = toml::from_str::<FlightConfig>(&flight(&by_name, "")).unwrap_err();
    assert!(error.to_string().contains("only `FlightConfig::read` reads"), "{error}");
}

#[test]
fn the_estimator_learns_what_it_does_not_say_from_the_sensors() {
    let read = |sensors: &str, estimator: &str| {
        let config: FlightConfig = toml::from_str(&flight(sensors, estimator)).unwrap();
        config.estimator
    };
    let told = read(&inside(), "");
    assert_eq!(
        (told.imu, told.imu_noise_scale),
        (Some(ImuModel::Icm42688p.into()), Some(3.0))
    );
    assert_eq!(told.gnss_lever_arm_m, [0.2, 0.0, -0.3]);
    assert!(told.baro && told.mag);
    let walks = (
        told.accel_bias_walk_m_s2_per_sqrt_s,
        told.gyro_bias_walk_rad_s_per_sqrt_s,
    );
    assert_eq!(walks, (Some(1e-4), Some(1e-6)));
    assert_eq!(told.baro_bias_walk_m_per_sqrt_h, Some(12.0));

    let noise = "[sensors.imu]\naccel_noise_m_s2_per_sqrt_hz = 0.01\ngyro_noise_rad_s_per_sqrt_hz = 0.002";
    let told = read(noise, "");
    assert_eq!(told.accel_noise_m_s2_per_sqrt_hz, Some(0.01));
    assert_eq!(told.gyro_noise_rad_s_per_sqrt_hz, Some(0.002));
    assert!(!told.baro && !told.mag);
    assert_eq!(told.baro_bias_walk_m_per_sqrt_h, None);

    // A filter that is wrong about its sensors, on purpose.
    let own = "imu = 'bmi088'\ngnss_lever_arm_m = [0, 0, 0]\nbaro = false\nmag = false\n\
               accel_bias_walk_m_s2_per_sqrt_s = 1e-3\n";
    let wrong = read(&inside(), own);
    assert_eq!(
        (wrong.imu, wrong.imu_noise_scale),
        (Some(ImuModel::Bmi088.into()), Some(3.0))
    );
    assert_eq!(wrong.gnss_lever_arm_m, [0.0; 3]);
    assert!(!wrong.baro && !wrong.mag);
    assert_eq!(wrong.accel_bias_walk_m_s2_per_sqrt_s, Some(1e-3));

    // Without `[sensors]`, nothing changes.
    let without = read("", "");
    assert_eq!((without.imu, without.baro), (None, false));
}

/// Until the estimator of a flight can use odometry, it is measured and logged, and changes nothing.
#[test]
fn odometry_is_logged_and_left_unused() {
    let folder = folder("odometry");
    let mut config = one_line(VehicleKind::Multirotor, 3.0, &folder.join("without"));
    fly::run(&config).unwrap();
    let solutions = |config: &FlightConfig| {
        let items = read_log(&config.output.folder.join("flight.mcap"));
        let is_solution = |item: &LogItem| matches!(item, LogItem::Solution { .. });
        let solutions: Vec<_> = items.iter().filter(|item| is_solution(item)).cloned().collect();
        (solutions, items)
    };
    let (without, _) = solutions(&config);
    assert_ne!(without.len(), 0);

    change_sensors(&mut config, |sensors| {
        sensors.odometry = [OdometryKind::Wheels, OdometryKind::Visual]
            .map(OdometrySensorConfig::new)
            .to_vec();
    });
    config.output.folder = folder.join("with");
    let summary = fly::run(&config).unwrap();
    let (with, items) = solutions(&config);
    assert_eq!(without, with);
    for source in [1, 2].map(SourceId) {
        let is_from_it = |item: &&LogItem| {
            matches!(item, LogItem::Event(event)
                if matches!(event.sample, SensorSample::Odometry(sample) if sample.source == source))
        };
        assert!(items.iter().filter(is_from_it).count() > 50);
        let kind = MeasurementKind::Odometry(source);
        let counts = summary
            .measurements
            .iter()
            .find(|summary| summary.kind == kind)
            .unwrap()
            .counts;
        assert_eq!(counts.unused, counts.total());
    }
}

/// The filter knows how good its IMU is, so it states the right uncertainty with another one, too.
#[test]
fn a_flight_with_a_tactical_imu_is_consistent() {
    let sensors = "[sensors.imu]\nmodel = 'adis16495'\n[sensors.gnss]\n[sensors.baro]\n[sensors.mag]";
    let folder = folder("tactical");
    let mut config: FlightConfig = toml::from_str(&flight(sensors, "")).unwrap();
    config.output.folder = folder;
    assert_eq!(
        config.sensors.as_ref().unwrap().imu[0],
        ImuConfig {
            model: ImuModel::Adis16495.into(),
            ..ImuConfig::default()
        }
    );
    let summary = fly::run(&config).unwrap();
    assert!(summary.failures.is_empty(), "{summary}");
    for in_standard_deviations in [
        summary.position_error.standard_deviations,
        summary.velocity_error.standard_deviations,
    ] {
        assert!((0.5..2.0).contains(&in_standard_deviations), "{summary}");
    }
}

/// The package in `examples/`, in the flight there.
#[test]
fn the_example_of_a_package_flies() {
    let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    let mut config = FlightConfig::read(&examples.join("multirotor.toml")).unwrap();
    let sensors = SensorsConfig::read(&examples.join("sensors.toml")).unwrap();
    assert!(sensors.imu.len() == 1 && sensors.range.is_some());
    config.sensors = Some(sensors);
    config.output.folder = folder("package_example");
    let summary = fly::run(&config).unwrap();
    assert!(summary.failures.is_empty(), "{summary}");
}

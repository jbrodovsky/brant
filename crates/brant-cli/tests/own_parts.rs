//! Sensors of one's own from a file of parts, and what the estimator of each IMU is told.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use brant_cli::config::{
    BaroModel, ConfigError, DriveFile, EstimatorConfig, FlightConfig, GnssModel, MagModel, SailConfig, SensorsConfig,
};
use brant_cli::fly;
use strapdown_cli::parts::{ImuPart, Parts};

const PARTS: &str = "\
[[imu]]
name = 'my-imu'
source = 'data sheet rev. B, table 2'
accel = { range_g = 16, noise_ug_per_sqrt_hz = 60, bias_walk_ug_per_sqrt_s = 3 }
gyro = { range_deg_s = 500, angular_random_walk_deg_per_sqrt_h = 0.2 }

[[gnss]]
name = 'my-gnss'
source = 'measured on the roof'
rate_hz = 5
horizontal_cep_m = 0.8
vertical_median_m = 1.2
velocity_median_m_s = 0.05

[[baro]]
name = 'my-baro'
source = 'data sheet'
rate_hz = 50
noise_pa = 1.5

[[mag]]
name = 'my-mag'
source = 'data sheet'
rate_hz = 20
noise_nt = 100
";

/// The sensors of a flight that has all of them.
const SENSORS: &str = "\
[sensors.imu]
model = 'my-imu'

[sensors.gnss]
model = 'my-gnss'

[sensors.baro]
model = 'my-baro'

[sensors.mag]
model = 'my-mag'
";

/// An empty folder for the files of a test, with the parts in it.
fn folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("own_parts").join(name);
    if folder.exists() {
        fs::remove_dir_all(&folder).unwrap();
    }
    fs::create_dir_all(&folder).unwrap();
    fs::write(folder.join("parts.toml"), PARTS).unwrap();
    folder
}

/// Writes a short flight with these `sensors` into the folder, and returns its path. It names the parts there.
fn write_flight(folder: &Path, sensors: &str, estimator: &str) -> PathBuf {
    let text = format!(
        "parts = '{}'

[source]
kind = 'simulator'
seed = 7
date = 2026-06-21

[source.start]
latitude_deg = 47.0
longitude_deg = 8.0
height_m = 260.0
course_deg = 0.0

[vehicle]
kind = 'multirotor'

[estimator]
kind = 'ekf'
{estimator}

{sensors}

[guidance]
kind = 'line-of-sight'

[controller]
kind = 'geometric'

[[leg]]
kind = 'line'
north_m = 40.0
east_m = 0.0
height_m = 260.0
speed_m_s = 5.0

[output]
folder = '{}'
",
        folder.join("parts.toml").display(),
        folder.join("out").display(),
    );
    let path = folder.join("flight.toml");
    fs::write(&path, text).unwrap();
    path
}

fn my_imu(folder: &Path) -> ImuPart {
    Parts::read(&folder.join("parts.toml")).unwrap().imu[0].part().unwrap()
}

#[test]
fn a_flight_names_its_own_sensors_as_those_of_the_catalogue() {
    let folder = folder("flight");
    let config = FlightConfig::read(&write_flight(&folder, SENSORS, "imu = 'my-imu'")).unwrap();
    let parts = Parts::read(&folder.join("parts.toml")).unwrap();
    let sensors = config.sensors.clone().unwrap();
    assert_eq!(sensors.imu[0].model, my_imu(&folder));
    assert_eq!(config.estimator.imu, Some(my_imu(&folder)));
    let gnss = sensors.gnss.unwrap().model;
    assert_eq!(gnss, Some(GnssModel::Own(parts.gnss[0].part().unwrap())));
    let baro = sensors.baro.unwrap().model;
    assert_eq!(baro, Some(BaroModel::Own(parts.baro[0].part().unwrap())));
    assert_eq!(
        sensors.mag.unwrap().model,
        Some(MagModel::Own(parts.mag[0].part().unwrap()))
    );
    fly::run(&config).unwrap();
}

#[test]
fn the_estimator_is_told_of_ones_own_imu() {
    let folder = folder("told");
    let told = FlightConfig::read(&write_flight(&folder, SENSORS, ""))
        .unwrap()
        .estimator;
    assert_eq!(told.imu, Some(my_imu(&folder)));
    // The file states how fast one of the biases wanders, and the other is as that of any IMU here.
    let walk = told.accel_bias_walk_m_s2_per_sqrt_s.unwrap();
    assert!((walk / (3e-6 * 9.806_65) - 1.0).abs() < 1e-9, "{walk}");
    assert_eq!(told.gyro_bias_walk_rad_s_per_sqrt_s, Some(1e-6));
}

#[test]
fn a_drive_and_a_trip_name_them_too() {
    let folder = folder("drive_and_sail");
    let parts = folder.join("parts.toml");
    for (example, name) in [
        (include_str!("../../../examples/drive.toml"), "drive.toml"),
        (include_str!("../../../examples/sail.toml"), "sail.toml"),
    ] {
        let mut file: toml::Table = toml::from_str(example).unwrap();
        file.insert("parts".to_owned(), parts.display().to_string().into());
        let imu: toml::Table = toml::from_str("[imu]\nmodel = 'my-imu'").unwrap();
        file.insert("sensors".to_owned(), imu.into());
        fs::write(folder.join(name), toml::to_string(&file).unwrap()).unwrap();
    }
    let drive = DriveFile::read(&folder.join("drive.toml")).unwrap();
    assert_eq!(drive.sensors.unwrap().imu[0].model, my_imu(&folder));
    let sail = SailConfig::read(&folder.join("sail.toml")).unwrap();
    assert_eq!(sail.sensors.unwrap().imu[0].model, my_imu(&folder));
}

#[test]
fn the_file_of_a_package_names_a_file_of_parts_itself() {
    let folder = folder("package");
    let package = folder.join("sensors.toml");
    let parts = format!("parts = '{}'\n", folder.join("parts.toml").display());
    fs::write(&package, parts + &SENSORS.replace("sensors.", "")).unwrap();
    let sensors = SensorsConfig::read(&package).unwrap();
    assert_eq!(sensors.imu[0].model, my_imu(&folder));
    let by_file = format!("[sensors]\nfile = '{}'\n", package.display());
    let flight = FlightConfig::read(&write_flight(&folder, &by_file, "")).unwrap();
    assert_eq!(flight.sensors, Some(sensors));
}

#[test]
fn a_part_without_a_number_that_is_needed_is_refused_with_its_name() {
    let folder = folder("lacks");
    for (line, key, sensor) in [
        ("noise_ug_per_sqrt_hz = 60, ", "accel.noise_ug_per_sqrt_hz", "imu"),
        ("horizontal_cep_m = 0.8\n", "horizontal_cep_m", "gnss"),
        ("noise_pa = 1.5\n", "noise_pa", "baro"),
        ("noise_nt = 100\n", "noise_nt", "mag"),
    ] {
        fs::write(folder.join("parts.toml"), PARTS.replace(line, "")).unwrap();
        let error = FlightConfig::read(&write_flight(&folder, SENSORS, ""))
            .unwrap_err()
            .to_string();
        assert!(
            error.contains(key) && error.contains("flight.toml"),
            "{sensor}: {error}"
        );
    }
}

#[test]
fn a_name_that_nobody_knows_and_a_file_that_is_not_there_are_refused() {
    let folder = folder("unknown");
    let read = |sensors: &str, estimator: &str| FlightConfig::read(&write_flight(&folder, sensors, estimator));
    for (sensors, estimator) in [
        ("[sensors.imu]\nmodel = 'mine'", ""),
        ("[sensors.imu]\n[sensors.gnss]\nmodel = 'mine'", ""),
        ("[sensors.imu]\n[sensors.imu.estimator]\nimu = 'mine'", ""),
        ("", "imu = 'mine'"),
    ] {
        let error = read(sensors, estimator).unwrap_err().to_string();
        assert!(
            error.contains("`mine`") && error.contains("the file that `parts` names"),
            "{error}"
        );
    }
    fs::remove_file(folder.join("parts.toml")).unwrap();
    let error = read("", "").unwrap_err();
    assert!(
        matches!(error, ConfigError::Parts(_)) && error.to_string().contains("parts.toml"),
        "{error}"
    );
}

#[test]
fn a_config_that_is_read_without_its_files_says_so() {
    let folder = folder("inline");
    let text = fs::read_to_string(write_flight(&folder, "", "")).unwrap();
    let error = toml::from_str::<FlightConfig>(&text).unwrap_err().to_string();
    assert!(error.contains("only `FlightConfig::read` reads"), "{error}");
}

/// Two IMUs, of which the filter of the second takes it for the better one.
#[test]
fn each_imu_has_its_own_numbers_that_its_estimator_is_told() {
    let folder = folder("each");
    let sensors = "\
[[sensors.imu]]
model = 'my-imu'

[sensors.imu.estimator]
imu_noise_scale = 2.0

[[sensors.imu]]
model = 'consumer'

[sensors.imu.estimator]
imu = 'my-imu'
gyro_bias_walk_rad_s_per_sqrt_s = 5e-6
";
    let config = FlightConfig::read(&write_flight(&folder, sensors, "imu_noise_scale = 7.0")).unwrap();
    let told: Vec<EstimatorConfig> = config.estimators();
    let [first, second] = &told[..] else {
        panic!("{} estimators", told.len());
    };
    assert_eq!((first.imu, second.imu), (Some(my_imu(&folder)), Some(my_imu(&folder))));
    // What the section of an IMU says wins over `[estimator]`, which holds where it says nothing.
    assert_eq!((first.imu_noise_scale, second.imu_noise_scale), (Some(2.0), Some(7.0)));
    assert_eq!(second.gyro_bias_walk_rad_s_per_sqrt_s, Some(5e-6));
    assert_ne!(first.gyro_bias_walk_rad_s_per_sqrt_s, Some(5e-6));
    fly::run(&config).unwrap();
}

#[test]
fn a_drive_can_not_tell_its_navigation_something_else() {
    let error = toml::from_str::<DriveFile>(
        &(include_str!("../../../examples/drive.toml").to_owned() + "\n[[sensors.imu]]\n[sensors.imu.estimator]\n"),
    );
    let error = error.unwrap_err().to_string();
    assert!(error.contains("[sensors.imu.estimator]"), "{error}");
}

/// Runs `brant` with a report that would replace `target`, and checks that it doesn't.
fn refuses_to_replace(arguments: &[&str], config: &Path, target: &Path, victim: &Path) {
    let before = fs::read(victim).unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_brant"))
        .args(arguments)
        .arg(config)
        .arg("--json")
        .arg(target)
        .output()
        .unwrap();
    let error = String::from_utf8(output.stderr).unwrap();
    assert!(!output.status.success() && error.contains("separate path"), "{error}");
    assert_eq!(fs::read(victim).unwrap(), before);
}

#[test]
fn no_report_replaces_the_files_that_a_config_names() {
    let folder = folder("protected");
    let parts = folder.join("parts.toml");
    let package = folder.join("package.toml");
    let of_the_package = folder.join("more_parts.toml");
    fs::copy(&parts, &of_the_package).unwrap();
    let text = format!("parts = '{}'\n[imu]\nmodel = 'my-imu'\n", of_the_package.display());
    fs::write(&package, text).unwrap();
    let config = write_flight(&folder, &format!("[sensors]\nfile = '{}'", package.display()), "");
    for file in [&parts, &package, &of_the_package] {
        refuses_to_replace(&["fly"], &config, file, file);
        refuses_to_replace(&["doctor", "budget"], &config, file, file);
        refuses_to_replace(&["doctor", "states"], &config, file, file);
        refuses_to_replace(&["doctor", "timing"], &config, file, file);
    }
    // The same file by another name.
    let around = folder.join("out").join("..").join("parts.toml");
    fs::create_dir_all(folder.join("out")).unwrap();
    refuses_to_replace(&["fly"], &config, &around, &parts);
    #[cfg(unix)]
    {
        let link = folder.join("link.json");
        std::os::unix::fs::symlink(&parts, &link).unwrap();
        refuses_to_replace(&["fly"], &config, &link, &parts);
    }
}

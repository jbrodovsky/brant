//! What the tests share: folders, config files and logs.

use std::fs;
use std::path::{Path, PathBuf};

use brant_cli::config::{
    AirspeedConfig, ArmingConfig, BaroConfig, ControllerConfig, Date, EstimatorConfig, EstimatorKind, FailsafeConfig,
    FlightConfig, FlightSource, FlightVehicleConfig, GnssConfig, GuidanceConfig, ImuConfig, LateMeasurements,
    LegConfig, MagConfig, OrbitDirection, Output, SensorsConfig, StartConfig, VehicleKind, WindConfig,
};
use brant_cli::fly::FlightSummary;
use strapdown::MeasurementKind;
use strapdown_cli::log::{LogItem, LogReader};
use strapdown_physics::ImuModel;

/// A new empty folder for the output of one test. Each test needs its own name.
pub(crate) fn folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("fly").join(name);
    if folder.exists() {
        fs::remove_dir_all(&folder).unwrap();
    }
    fs::create_dir_all(&folder).unwrap();
    folder
}

/// The names of the files in `folder`, sorted.
pub(crate) fn names(folder: &Path) -> Vec<String> {
    let mut names: Vec<_> = fs::read_dir(folder)
        .unwrap()
        .map(|entry| entry.unwrap().file_name().into_string().unwrap())
        .collect();
    names.sort_unstable();
    names
}

pub(crate) fn read_log(path: &Path) -> Vec<LogItem> {
    LogReader::open(path)
        .unwrap()
        .map(|record| record.unwrap().item)
        .collect()
}

/// The config file of a flight with one leg of each kind, which writes to `output`. It states every key that has no
/// default, and a few others.
pub(crate) fn file(vehicle: VehicleKind, output: &Path) -> String {
    let (kind, speed, radius, north) = match vehicle {
        VehicleKind::Multirotor => ("multirotor", 5.0, 20.0, 30.0),
        VehicleKind::FixedWing => ("fixed-wing", 25.0, 120.0, 200.0),
    };
    let airspeed = match vehicle {
        VehicleKind::Multirotor => "",
        VehicleKind::FixedWing => "[sensors.airspeed]\n",
    };
    format!(
        r#"
[source]
kind = "simulator"
seed = 7
date = 2026-06-21

[source.start]
latitude_deg = 45
longitude_deg = 10
height_m = 250
course_deg = 10.5

[source.wind]
kind = "gusts"
to_north_m_s = 1.5
to_east_m_s = -2
speed_at_20_feet_m_s = 2
height_above_ground_m = 50
airspeed_m_s = {speed}

[sensors.imu]
noise_scale = 4
[sensors.gnss]
interval_s = 0.5
[sensors.baro]
[sensors.mag]
{airspeed}

[vehicle]
kind = "{kind}"

[estimator]
kind = "ukf"
baro = true
mag = true

[guidance]
kind = "vector-field"
approach_angle_deg = 50

[controller]
kind = "pid"

[[leg]]
kind = "line"
north_m = {north}
east_m = 5
height_m = 252
speed_m_s = {speed}

[[leg]]
kind = "orbit"
north_m = {north}
east_m = {radius}
height_m = 252
radius_m = {radius}
direction = "right"
turns = 0.1
speed_m_s = {speed}

[output]
folder = '{}'
"#,
        output.display()
    )
}

/// The config that [`file`] is about, made in code.
pub(crate) fn in_code(vehicle: VehicleKind, output: &Path) -> FlightConfig {
    let (speed_m_s, radius_m, north_m) = match vehicle {
        VehicleKind::Multirotor => (5.0, 20.0, 30.0),
        VehicleKind::FixedWing => (25.0, 120.0, 200.0),
    };
    FlightConfig {
        route: None,
        signals: None,
        source: FlightSource::Simulator {
            seed: 7,
            date: Some(Date {
                year: 2026,
                month: 6,
                day: 21,
            }),
            start: Some(StartConfig {
                latitude_deg: 45.0,
                longitude_deg: 10.0,
                height_m: 250.0,
                course_deg: 10.5,
                speed_m_s: None,
            }),
            surroundings: None,
            wind: WindConfig::Gusts {
                to_north_m_s: 1.5,
                to_east_m_s: -2.0,
                speed_at_20_feet_m_s: 2.0,
                height_above_ground_m: 50.0,
                airspeed_m_s: speed_m_s,
            },
            gnss_outage: None,
            mag_outage: None,
            imu_failure: Vec::new(),
            gnss_drift: None,
        },
        sensors: Some(SensorsConfig {
            imu: vec![ImuConfig {
                noise_scale: 4.0,
                ..ImuConfig::default()
            }],
            gnss: Some(GnssConfig {
                interval_s: Some(0.5),
                ..GnssConfig::default()
            }),
            baro: Some(BaroConfig::default()),
            mag: Some(MagConfig::default()),
            airspeed: (vehicle == VehicleKind::FixedWing).then(AirspeedConfig::default),
            ..SensorsConfig::default()
        }),
        vehicle: FlightVehicleConfig::of(vehicle),
        estimator: EstimatorConfig {
            baro: true,
            mag: true,
            // The file leaves the others to the sensors.
            imu: Some(ImuModel::Bmi088.into()),
            imu_noise_scale: Some(4.0),
            accel_bias_walk_m_s2_per_sqrt_s: Some(1e-4),
            gyro_bias_walk_rad_s_per_sqrt_s: Some(1e-6),
            gnss_lasting_error_ned_m: Some([0.0; 3]),
            gnss_lever_arm_m: [0.0, 0.0, -0.1],
            baro_bias_walk_m_per_sqrt_h: Some(12.0),
            late_measurements: LateMeasurements::Rollback,
            ..EstimatorConfig::new(EstimatorKind::Ukf)
        },
        for_every_imu: Vec::new(),
        guidance: GuidanceConfig::VectorField {
            approach_angle_deg: Some(50.0),
            gain_per_m: None,
        },
        controller: ControllerConfig::PID,
        leg: vec![
            LegConfig::Line {
                north_m,
                east_m: 5.0,
                height_m: 252.0,
                speed_m_s,
            },
            LegConfig::Orbit {
                north_m,
                east_m: radius_m,
                height_m: 252.0,
                speed_m_s,
                radius_m,
                direction: OrbitDirection::Right,
                turns: 0.1,
            },
        ],
        mission: None,
        mavlink: None,
        arming: ArmingConfig::default(),
        failsafe: FailsafeConfig::default(),
        start_uncertainty: brant_cli::config::StartUncertaintyConfig::default(),
        local_frame: None,
        output: Output::new(output.to_owned()),
    }
}

/// Checks that the estimator of `config` fused at least one measurement of each kind that the vehicle has a sensor for
/// and that the estimator uses.
pub(crate) fn assert_all_kinds_accepted(config: &FlightConfig, summary: &FlightSummary) {
    let (sensors, estimator) = (config.sensors_on_board(), &config.estimator);
    for (kind, is_used) in [
        (MeasurementKind::GnssPosition, sensors.gnss.is_some()),
        (MeasurementKind::GnssVelocity, sensors.gnss.is_some()),
        (MeasurementKind::BaroHeight, sensors.baro.is_some() && estimator.baro),
        (MeasurementKind::MagHeading, sensors.mag.is_some() && estimator.mag),
    ] {
        let mut of_this_kind = summary.measurements.iter().filter(|summary| summary.kind == kind);
        let accepted = of_this_kind.next().map_or(0, |summary| summary.counts.accepted);
        assert_eq!(accepted > 0, is_used, "{kind:?}: {summary}");
    }
}

/// Changes the sensors that the vehicle carries. If the config doesn't name any, it starts from the standard ones.
pub(crate) fn change_sensors(config: &mut FlightConfig, change: impl FnOnce(&mut SensorsConfig)) {
    let mut sensors = config.sensors_on_board();
    change(&mut sensors);
    config.sensors = Some(sensors);
}

/// Changes the GNSS receiver that the vehicle carries.
pub(crate) fn change_receiver(config: &mut FlightConfig, change: impl FnOnce(&mut GnssConfig)) {
    change_sensors(config, |sensors| change(sensors.gnss.as_mut().unwrap()));
}

/// A flight of the default parts along one level line to the north, which takes so many seconds or a little more.
pub(crate) fn one_line(vehicle: VehicleKind, seconds: f64, output: &Path) -> FlightConfig {
    let speed_m_s = match vehicle {
        VehicleKind::Multirotor => 5.0,
        VehicleKind::FixedWing => 25.0,
    };
    let mut config = in_code(vehicle, output);
    let FlightSource::Simulator { start, wind, .. } = &mut config.source else {
        panic!("expected simulator source");
    };
    start.as_mut().unwrap().course_deg = 0.0;
    *wind = WindConfig::None {};
    config.sensors = None;
    config.estimator = EstimatorConfig {
        baro: true,
        mag: true,
        ..EstimatorConfig::new(EstimatorKind::Ekf)
    };
    config.guidance = GuidanceConfig::LineOfSight { lookahead_m: None };
    config.controller = ControllerConfig::GEOMETRIC;
    config.leg = vec![LegConfig::Line {
        north_m: speed_m_s * seconds,
        east_m: 0.0,
        height_m: 250.0,
        speed_m_s,
    }];
    config
}

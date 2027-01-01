//! `brant setup`: the templates have every option with its true default, and the questions lead to flights that work.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fmt::Debug;
use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, Output, Stdio};

use brant_cli::config::{
    AirspeedConfig, ArmingConfig, BaroConfig, BiasBlock, BlocksConfig, BoatConfig, CameraSensorConfig,
    ControllerConfig, CoverConfig, CurrentConfig, DockConfig, DriveFile, DriveRouteConfig, DriveSource,
    EstimatorConfig, FailsafeConfig, FenceConfig, FixedWingResponseConfig, FlightConfig, FlightSource,
    FlightVehicleConfig, GnssConfig, GoalConfig, GroundConfig, GuidanceConfig, HeightsConfig, HillConfig,
    ImuChipConfig, ImuConfig, ImuFailureConfig, ImuFailureKind, ItemConfig, KnownStartConfig, LaneConfig, LegConfig,
    LidarSensorConfig, LocalFrameConfig, LocalizationConfig, MagConfig, ManoeuvresConfig, MapConfig, MappingConfig,
    MavlinkConfig, MissionConfig, MissionSource, MountingConfig, MultirotorResponseConfig, NavigationConfig,
    NavigationStartConfig, OdometryConfig, OdometryKind, OdometryMountingConfig, OdometrySensorConfig,
    OdometryStartConfig, OriginConfig, OutageConfig, PlaceConfig, PoseConfig, PoseSensorConfig, RangeConfig,
    ReceiverConfig, RecordConfig, RobotConfig, RouteConfig, RouteStartConfig, SailConfig, SailSource, SensorsConfig,
    SignalsConfig, StartConfig, SteeringConfig, TagConfig, TagUncertaintyConfig, TagsConfig, ToldImuConfig,
    VehicleConfig, WavesConfig, WindConfig, ZoneConfig,
};
use brant_cli::drive::{self, DriveConfig};
use brant_cli::fly;
use brant_cli::plan::plan_mission;
use brant_cli::sail;
use brant_cli::setup::{FileKind, SetupError, guide, guide_mission, guide_route};
use brant_flight::otter;
use serde::de::DeserializeOwned;
use strapdown::uom::si::length::meter;

/// The lines of a template with the name of their section, such as `source.wind`. Before the first one, it is empty.
fn with_sections(template: &str) -> Vec<(String, &str)> {
    let mut section = String::new();
    let mut lines = Vec::new();
    for line in template.lines() {
        if let Some(head) = line.trim_start_matches('#').strip_prefix('[') {
            section = head.trim_matches(['[', ']']).to_owned();
        }
        lines.push((section.clone(), line));
    }
    lines
}

/// The key of a line that sets an option, also of one that is commented out.
fn key_of(line: &str) -> Option<&str> {
    let (key, _) = line.strip_prefix('#').unwrap_or(line).split_once(" = ")?;
    (!key.contains(' ')).then_some(key)
}

/// The names that the error for `text` says are possible.
fn possible<C: DeserializeOwned>(text: &str) -> Vec<String> {
    let Err(error) = toml::from_str::<C>(text) else {
        panic!("{text} should be wrong");
    };
    let message = error.to_string();
    assert!(message.contains("no_such"), "{message}");
    let Some((_, names)) = message.split_once("expected ") else {
        assert!(message.contains("there are no"), "{message}");
        return Vec::new();
    };
    let names = names.lines().next().unwrap();
    // An IMU can also be a part of one's own, and then the message names the key `parts`. That is no name of an IMU.
    let names = names.split(", or a part from").next().unwrap();
    names.split('`').skip(1).step_by(2).map(str::to_owned).collect()
}

/// The keys of a section that has no kinds.
fn keys<C: DeserializeOwned>() -> Vec<String> {
    possible::<C>("no_such_key = 1")
}

/// The kinds of a section, with the keys that each one has beside its `kind`.
fn kinds<C: DeserializeOwned>() -> Vec<(String, Vec<String>)> {
    let kinds = possible::<C>("kind = 'no_such_kind'");
    kinds
        .into_iter()
        .map(|kind| {
            let keys = possible::<C>(&format!("kind = '{kind}'\nno_such_key = 1"));
            (kind, keys)
        })
        .collect()
}

/// Fails unless the section of the template has all these keys, or sections of their own for them.
fn assert_has_keys(template: &str, section: &str, keys: &[String]) {
    assert!(!keys.is_empty(), "no keys of [{section}] were found");
    let lines = with_sections(template);
    for key in keys {
        let path = if section.is_empty() {
            key.clone()
        } else {
            format!("{section}.{key}")
        };
        let is_there = lines
            .iter()
            .any(|(name, line)| *name == path || (name == section && key_of(line).is_some_and(|name| name == key)));
        assert!(is_there, "the template lacks `{key}` in [{section}]");
    }
}

/// Fails unless the template names all kinds of the section, in quotes, and has all their keys.
fn assert_has_kinds(template: &str, section: &str, kinds: &[(String, Vec<String>)]) {
    assert!(!kinds.is_empty(), "no kinds of [{section}] were found");
    for (kind, keys) in kinds {
        assert!(
            template.contains(&format!("\"{kind}\"")),
            "the template lacks the {section} \"{kind}\""
        );
        if !keys.is_empty() {
            assert_has_keys(template, section, keys);
        }
    }
}

/// The keys of the estimator of a recording: without `scheme`, whose other choices need several GNSS receivers.
fn estimator_of_a_recording() -> Vec<String> {
    let mut keys = keys::<EstimatorConfig>();
    keys.retain(|key| key != "scheme");
    keys
}

/// The sensors of a flight or a trip, both of which refuse a lidar.
fn sensors_without_a_lidar() -> Vec<String> {
    let mut sensors = keys::<SensorsConfig>();
    sensors.retain(|key| key != "lidar");
    sensors
}

/// The limits without those that mean nothing on wheels.
fn of_a_robot(mut limits: Vec<String>) -> Vec<String> {
    limits.retain(|key| !["height_m", "tilt_deg", "most_imu_noise"].contains(&key.as_str()));
    limits
}

/// The keys of an IMU without what its estimator is told, which a drive can't change.
fn imu_of_a_drive() -> Vec<String> {
    let mut keys = keys::<ImuConfig>();
    keys.retain(|key| key != "estimator");
    keys
}

/// The same without the camera, which sees no water yet.
fn sensors_of_a_boat() -> Vec<String> {
    let mut sensors = sensors_without_a_lidar();
    sensors.retain(|key| key != "camera");
    sensors
}

/// The keys of `[navigation]` that a flight or a trip has a use for: a drive alone has an origin.
fn navigation_of_a_mission() -> Vec<String> {
    let mut keys = keys::<NavigationConfig>();
    keys.retain(|key| key != "origin");
    keys
}

/// Those that a drive has a use for.
fn navigation_of_a_drive() -> Vec<String> {
    let mut keys = keys::<NavigationConfig>();
    keys.retain(|key| !key.contains("pose") && key != "height_outage");
    keys
}

/// The keys of an estimator, but for those that only a vehicle on wheels has a use for.
fn keys_of_an_estimator() -> Vec<String> {
    let (on_wheels, keys): (Vec<_>, Vec<_>) = keys::<EstimatorConfig>()
        .into_iter()
        .partition(|key| key.starts_with("standstill"));
    assert_eq!(on_wheels.len(), 3);
    keys
}

#[test]
fn the_template_of_a_flight_has_every_key_and_every_choice() {
    let template = FileKind::Flight.template();
    for (section, keys) in [
        ("", keys::<FlightConfig>()),
        ("source.start", keys::<StartConfig>()),
        ("sensors", sensors_without_a_lidar()),
        ("source.imu_failure", keys::<ImuFailureConfig>()),
        ("navigation", navigation_of_a_mission()),
        ("navigation.start", keys::<NavigationStartConfig>()),
        ("navigation.pose", keys::<PoseConfig>()),
        ("sensors.imu", keys::<ImuConfig>()),
        ("sensors.imu.estimator", keys::<ToldImuConfig>()),
        ("sensors.odometry", keys::<OdometrySensorConfig>()),
        ("sensors.gnss", keys::<GnssConfig>()),
        ("sensors.baro", keys::<BaroConfig>()),
        ("sensors.mag", keys::<MagConfig>()),
        ("sensors.airspeed", keys::<AirspeedConfig>()),
        ("sensors.range", keys::<RangeConfig>()),
        ("vehicle.response", keys::<MultirotorResponseConfig>()),
        ("vehicle.response", keys::<FixedWingResponseConfig>()),
        ("sensors.camera", keys::<CameraSensorConfig>()),
        ("estimator", keys_of_an_estimator()),
        ("estimator.blocks", keys::<BlocksConfig>()),
        ("arming", keys::<ArmingConfig>()),
        ("failsafe", keys::<FailsafeConfig>()),
        ("mission", keys::<MissionSource>()),
        ("mavlink", keys::<MavlinkConfig>()),
        ("signals", keys::<SignalsConfig>()),
        ("mavlink.odometry", keys::<OdometryConfig>()),
        ("mavlink.odometry.start", keys::<OdometryStartConfig>()),
        ("mavlink.odometry.sensor", keys::<OdometryMountingConfig>()),
        ("output", keys::<brant_cli::config::Output>()),
    ] {
        assert_has_keys(template, section, &keys);
    }
    assert_has_kinds(template, "source", &kinds::<FlightSource>());
    assert_has_kinds(template, "source.wind", &kinds::<WindConfig>());
    assert_has_kinds(template, "guidance", &kinds::<GuidanceConfig>());
    assert_has_kinds(template, "vehicle", &kinds::<FlightVehicleConfig>());
    assert_has_kinds(template, "controller", &kinds::<ControllerConfig>());
    assert_has_kinds(template, "leg", &kinds::<LegConfig>());
    for kinds in [
        possible::<EstimatorConfig>("kind = 'no_such_kind'"),
        possible::<EstimatorConfig>("kind = 'ekf'\nimu = 'no_such_imu'"),
        possible::<EstimatorConfig>("kind = 'ekf'\nlate_measurements = 'no_such_way'"),
        possible::<ImuConfig>("model = 'no_such_model'"),
        possible::<OdometrySensorConfig>("kind = 'no_such_kind'"),
        possible::<ImuFailureConfig>("kind = 'no_such_kind'"),
        possible::<NavigationConfig>("frame = 'no_such_frame'"),
        possible::<PoseConfig>("kind = 'no_such_kind'"),
        possible::<LegConfig>(
            "kind = 'orbit'\nnorth_m = 0\neast_m = 0\nheight_m = 0\nspeed_m_s = 1\nradius_m = 1\nturns = 1\n\
             direction = 'no_such_direction'",
        ),
    ] {
        assert!(kinds.len() > 1);
        for kind in kinds {
            assert!(
                template.contains(&format!("\"{kind}\"")),
                "the template lacks \"{kind}\""
            );
        }
    }
    for model in [
        possible::<GnssConfig>("model = 'no_such_model'"),
        possible::<BaroConfig>("model = 'no_such_model'"),
        possible::<MagConfig>("model = 'no_such_model'"),
    ]
    .concat()
    {
        assert!(
            template.contains(&format!("model = \"{model}\"")),
            "the template lacks \"{model}\""
        );
    }
    let outage = template
        .lines()
        .find(|line| key_of(line) == Some("gnss_outage"))
        .unwrap();
    for key in keys::<OutageConfig>() {
        assert!(outage.contains(&format!("{key} = ")), "{outage}");
    }
}

#[test]
fn the_templates_of_a_route_and_a_mission_have_every_key_and_every_choice() {
    let route = FileKind::Route.template();
    for (section, keys) in [
        ("", keys::<RouteConfig>()),
        ("vehicle", keys::<VehicleConfig>()),
        ("start", keys::<RouteStartConfig>()),
        ("goal", keys::<GoalConfig>()),
        ("ground", keys::<GroundConfig>()),
        ("hill", keys::<HillConfig>()),
        ("fence", keys::<FenceConfig>()),
    ] {
        assert_has_keys(route, section, &keys);
    }
    let mission = FileKind::Mission.template();
    assert_has_keys(mission, "", &keys::<MissionConfig>());
    assert_has_keys(mission, "fence", &keys::<FenceConfig>());
    assert_has_keys(mission, "heights", &keys::<HeightsConfig>());
    assert_has_kinds(mission, "item", &kinds::<ItemConfig>());
    for template in [route, mission] {
        for kind in possible::<FenceConfig>("kind = 'no_such_kind'") {
            assert!(template.contains(&format!("\"{kind}\"")), "{kind}");
        }
    }
}

#[test]
fn the_template_of_a_drive_has_every_key_and_every_choice() {
    let template = FileKind::Drive.template();
    for (section, keys) in [
        ("", keys::<DriveFile>()),
        ("sensors.imu", imu_of_a_drive()),
        ("sensors.odometry", keys::<OdometrySensorConfig>()),
        ("sensors.gnss", keys::<GnssConfig>()),
        ("sensors.lidar", keys::<LidarSensorConfig>()),
        ("vehicle", keys::<RobotConfig>()),
        ("navigation", navigation_of_a_drive()),
        ("navigation.origin", keys::<OriginConfig>()),
        ("map", keys::<MapConfig>()),
        ("route", keys::<DriveRouteConfig>()),
        ("mapping", keys::<MappingConfig>()),
        ("localization", keys::<LocalizationConfig>()),
        ("manoeuvres", keys::<ManoeuvresConfig>()),
        ("arming", of_a_robot(keys::<ArmingConfig>())),
        ("failsafe", of_a_robot(keys::<FailsafeConfig>())),
        ("goal", keys::<PlaceConfig>()),
        ("zone", keys::<ZoneConfig>()),
        ("lane", keys::<LaneConfig>()),
        ("cover", keys::<CoverConfig>()),
        ("dock", keys::<DockConfig>()),
        ("mavlink", keys::<MavlinkConfig>()),
        ("signals", keys::<SignalsConfig>()),
        ("output", keys::<brant_cli::config::Output>()),
    ] {
        assert_has_keys(template, section, &keys);
    }
    assert_has_kinds(template, "source", &kinds::<DriveSource>());
    let lidars = possible::<LidarSensorConfig>("model = 'no_such_lidar'");
    let robots = possible::<RobotConfig>("kind = 'no_such_robot'");
    for kind in lidars.iter().chain(&robots) {
        assert!(template.contains(&format!("\"{kind}\"")), "{kind}");
    }
    let sections = with_sections(template);
    let with = |is_meant: &dyn Fn(&str, &str) -> bool| {
        read::<DriveFile>(&with_options(template, |number| {
            let (section, line) = &sections[number];
            let is_section = line.starts_with("#[");
            let key = key_of(line)
                .or_else(|| is_section.then_some(""))
                .filter(|_| line.starts_with('#'));
            key.is_some_and(|key| is_meant(section, key))
        }))
    };
    let config = DriveConfig::try_from(&read::<DriveFile>(template)).unwrap();
    // With `[map]`, the robot has its start from there.
    let options = with(&|section, key| {
        ![
            "sensors",
            "sensors.imu",
            "sensors.gnss",
            "sensors.mag",
            "navigation.start",
            "source.gnss",
            "source.imu",
            "source.start",
            "source.mocap",
        ]
        .contains(&section)
            && !section.starts_with("sensors.tags")
            && !["parts", "rooms", "surroundings", "path"].contains(&key)
    });
    assert!(
        with(&|section, _| section == "navigation.start")
            .navigation
            .start
            .is_some()
    );
    let options = DriveConfig::try_from(&options).unwrap();
    assert_eq!((options.motion, options.lidar), (config.motion, config.lidar));
    assert_eq!(options.output, config.output);
    assert_eq!((options.zones.len(), config.zones.len()), (1, 0));
    let outdoors = DriveConfig::try_from(&with(&|section, _| section == "sensors.gnss")).unwrap();
    assert!(config.motion.gnss.is_none() && outdoors.motion.gnss.is_some());
    assert!(
        with(&|section, _| section == "sensors.mag")
            .sensors
            .unwrap()
            .mag
            .is_some()
    );
    // The noise is that of the IMU's model to two digits.
    let imu = with(&|section, key| section == "sensors.imu" && !key.contains("_noise_"));
    let default = ImuConfig::default();
    let stated = ImuConfig {
        accel_bias_walk_m_s2_per_sqrt_s: Some(default.accel_bias_walk()),
        gyro_bias_walk_rad_s_per_sqrt_s: Some(default.gyro_bias_walk()),
        ..default
    };
    assert_eq!(imu.sensors.unwrap().imu, vec![stated]);
}

#[test]
fn the_template_of_a_trip_has_every_key_and_the_true_defaults() {
    let template = FileKind::Sail.template();
    for (section, keys) in [
        ("", keys::<SailConfig>()),
        ("source.start", keys::<StartConfig>()),
        ("source.current", keys::<CurrentConfig>()),
        ("source.waves", keys::<WavesConfig>()),
        ("navigation", navigation_of_a_mission()),
        ("navigation.start", keys::<NavigationStartConfig>()),
        ("navigation.pose", keys::<PoseConfig>()),
        ("sensors", sensors_of_a_boat()),
        ("sensors.imu", keys::<ImuConfig>()),
        ("sensors.imu.estimator", keys::<ToldImuConfig>()),
        ("sensors.odometry", keys::<OdometrySensorConfig>()),
        ("sensors.gnss", keys::<GnssConfig>()),
        ("sensors.baro", keys::<BaroConfig>()),
        ("sensors.mag", keys::<MagConfig>()),
        ("sensors.airspeed", keys::<AirspeedConfig>()),
        ("sensors.range", keys::<RangeConfig>()),
        ("vehicle", keys::<BoatConfig>()),
        ("vehicle.steering", keys::<SteeringConfig>()),
        ("estimator", keys_of_an_estimator()),
        ("estimator.blocks", keys::<BlocksConfig>()),
        ("arming", keys::<ArmingConfig>()),
        ("failsafe", keys::<FailsafeConfig>()),
        ("mission", keys::<MissionSource>()),
        ("mavlink", keys::<MavlinkConfig>()),
        ("signals", keys::<SignalsConfig>()),
        ("output", keys::<brant_cli::config::Output>()),
    ] {
        assert_has_keys(template, section, &keys);
    }
    assert_has_kinds(template, "source", &kinds::<SailSource>());
    assert_has_kinds(template, "guidance", &kinds::<GuidanceConfig>());
    // The estimator and the sensors are those of a flight, where they are checked, down to their numbers.
    let of = |template, part: &str| {
        let lines = with_sections(template).into_iter();
        // A boat can't have a camera yet.
        let lines =
            lines.filter(|(name, line)| name.starts_with(part) && name != "sensors.camera" && key_of(line).is_some());
        lines.map(|(name, line)| (name, line.to_owned())).collect::<Vec<_>>()
    };
    for part in ["estimator", "sensors"] {
        assert_eq!(of(template, part), of(FileKind::Flight.template(), part));
    }
    // The numbers of the path laws are those that a trip has without them.
    let law = |kind: &str| {
        let mut kinds = kinds::<GuidanceConfig>().into_iter();
        let (kind, keys) = kinds.find(|(name, _)| name == kind).unwrap();
        read::<GuidanceConfig>(&section_with(template, "guidance", Some((&kind, &keys))))
    };
    let laws = otter::path_laws(otter::manoeuvres().line_speed).unwrap();
    let is_in = |law: &str, name: &str, number: Option<f64>| {
        let (_, text) = law.split_once(&format!("{name}: ")).unwrap();
        let of_the_law: f64 = text.split([',', ' ']).next().unwrap().parse().unwrap();
        assert!((of_the_law - number.unwrap()).abs() < 1e-3, "{name} in {law}");
    };
    let GuidanceConfig::IntegralLineOfSight {
        lookahead_m,
        integral_gain_m_s,
    } = law("integral-line-of-sight")
    else {
        panic!("another law");
    };
    let integral = format!("{:?}", laws.integral_line_of_sight);
    is_in(&integral, "lookahead", lookahead_m);
    is_in(&integral, "integral_gain", integral_gain_m_s);
    let GuidanceConfig::VectorField { gain_per_m, .. } = law("vector-field") else {
        panic!("another law");
    };
    is_in(&format!("{:?}", laws.vector_field), "gain", gain_per_m);
    is_in(&format!("{:?}", laws.pure_pursuit), "lookahead", Some(14.4));
    let config: SailConfig = read(template);
    let SailSource::Simulator { current, waves, .. } = config.source else {
        panic!("expected simulator source");
    };
    assert_eq!((current, waves), (None, None));
    read::<CurrentConfig>(&section_with(template, "source.current", None));
    read::<WavesConfig>(&section_with(template, "source.waves", None));
}

#[test]
fn the_template_of_a_trip_sails() {
    let folder = folder("sail");
    let mission = folder.join("mission.toml");
    fs::write(
        &mission,
        "[[item]]\nkind = 'take-off'\nheight_m = 10\n[[item]]\nkind = 'waypoint'\nnorth_m = 20\neast_m = 0\nheight_m = 10\n\
         [[item]]\nkind = 'land'\n",
    )
    .unwrap();
    let mut config: SailConfig = read(FileKind::Sail.template());
    config.mission.as_mut().unwrap().file = mission;
    config.output.folder = folder.join("out");
    let summary = sail::run(&config).unwrap();
    assert!(summary.failures.is_empty(), "{summary}");
}

#[test]
fn the_template_of_a_recording_has_every_key_and_the_true_defaults() {
    let template = FileKind::Record.template();
    for (section, keys) in [
        ("", keys::<RecordConfig>()),
        ("gnss", keys::<ReceiverConfig>()),
        ("imu", keys::<ImuChipConfig>()),
        ("start", keys::<KnownStartConfig>()),
        ("mocap", keys::<brant_cli::config::MocapConfig>()),
        ("estimator", estimator_of_a_recording()),
        ("estimator.blocks", keys::<BlocksConfig>()),
    ] {
        // No recording has these sensors.
        let of_another = |key: &String| {
            ["baro", "mag", "airspeed", "wind", "sideslip", "odometer", "water"]
                .iter()
                .any(|word| key.contains(word))
        };
        let keys: Vec<_> = keys.into_iter().filter(|key| !of_another(key)).collect();
        assert_has_keys(template, section, &keys);
    }
    for kind in [
        possible::<ImuChipConfig>("bus = ''\nx_axis = 'no_such_axis'"),
        possible::<EstimatorConfig>("kind = 'no_such_kind'"),
        possible::<EstimatorConfig>("kind = 'ekf'\nimu = 'no_such_imu'"),
        possible::<EstimatorConfig>("kind = 'ekf'\nlate_measurements = 'no_such_way'"),
    ]
    .concat()
    {
        assert!(
            template.contains(&format!("\"{kind}\"")),
            "the template lacks \"{kind}\""
        );
    }
    let config: RecordConfig = read(template);
    let sections = with_sections(template);
    let everything: RecordConfig = read(&with_options(template, |number| {
        let (section, line) = &sections[number];
        // The noise is that of the chip to two digits, and the rate is only for a serial port.
        let is_default =
            |key: &str| !key.ends_with("noise_m_s2_per_sqrt_hz") && !key.ends_with("noise_rad_s_per_sqrt_hz");
        // These have no default, and an example in the template.
        let has_none = |key: &str| ["gnss_lasting_error_ned_m", "unaided_acceleration_m_s2"].contains(&key);
        let is_default = |key: &str| is_default(key) && !has_none(key);
        let is_default = |key: &str| is_default(key) && !key.starts_with("standstill_") && key != "baud_rate";
        // A filter with chosen blocks is another kind of filter.
        let is_meant = section != "mocap" && section != "estimator.blocks";
        is_meant && (*line == "#[start]" || line.starts_with('#') && key_of(line).is_some_and(is_default))
    }));
    assert_eq!((&everything.gnss, &everything.imu), (&config.gnss, &config.imu));
    assert!(everything.start.is_some() && config.start.is_none());
    assert!(everything.mocap.is_none());
    let with_mocap: RecordConfig = read(&with_options(template, |number| {
        let (section, line) = &sections[number];
        section == "mocap" && (*line == "#[mocap]" || key_of(line).is_some())
    }));
    assert!(with_mocap.mocap.is_some());
    let with_blocks: RecordConfig = read(&with_options(template, |number| {
        sections[number].0 == "estimator.blocks" && key_of(sections[number].1).is_some()
            || sections[number].1 == "#[estimator.blocks]"
    }));
    assert_eq!(with_blocks.estimator.blocks.accel_bias, Some(BiasBlock::default()));
    let settings = |config: &RecordConfig| format!("{:?}", config.estimator.ins_config().unwrap());
    assert_eq!(settings(&everything), settings(&config));
    assert_eq!(
        everything.estimator.late_measurements,
        config.estimator.late_measurements
    );
}

#[test]
fn the_template_of_tags_has_every_key_and_the_true_defaults() {
    let template = FileKind::Tags.template();
    for (section, keys) in [
        ("", keys::<TagsConfig>()),
        ("mounting", keys::<MountingConfig>()),
        ("uncertainty", keys::<TagUncertaintyConfig>()),
        ("tags", keys::<TagConfig>()),
    ] {
        assert_has_keys(template, section, &keys);
    }
    let config: TagsConfig = read(template);
    let everything: TagsConfig = read(&with_options(template, |number| {
        let line = template.lines().nth(number).unwrap();
        line.starts_with('#') && key_of(line).is_some()
    }));
    assert_eq!(everything, config);
    assert_eq!((config.mounting, config.uncertainty), Default::default());
}

/// The template with the options of these lines taken in, counted from 0.
fn with_options(template: &str, are_meant: impl Fn(usize) -> bool) -> String {
    let lines = template.lines().enumerate();
    let lines = lines.map(|(number, line)| {
        if are_meant(number) {
            line.strip_prefix('#').unwrap()
        } else {
            line
        }
    });
    lines.collect::<Vec<_>>().join("\n")
}

fn possible_for_a_multirotor(key: &str) -> bool {
    keys::<MultirotorResponseConfig>().iter().any(|known| known == key)
}

/// The keys that only some kinds have, so that they can't be taken in by themselves.
fn is_of_another_kind(section: &str, key: &str) -> bool {
    // Its file is nowhere, too.
    (section.is_empty() && key == "parts")
        || section == "source.wind"
        || (section == "source" && ["path", "align"].contains(&key))
        || (section == "guidance" && key != "lookahead_m")
        || (section == "controller" && key.starts_with("integral"))
        || (section == "vehicle.response" && !possible_for_a_multirotor(key))
}

#[test]
fn each_option_that_is_commented_out_has_its_default() {
    let template = FileKind::Flight.template();
    let config: FlightConfig = toml::from_str(template).unwrap();
    let mut count = 0;
    for (number, (section, line)) in with_sections(template).into_iter().enumerate() {
        let Some(key) = key_of(line).filter(|_| line.starts_with('#')) else {
            continue;
        };
        // Their heads are commented out, too.
        let is_another_part = [
            "mission",
            "signals",
            "mavlink",
            "mavlink.odometry",
            "mavlink.odometry.start",
            "mavlink.odometry.sensor",
            "sensors",
            "sensors.odometry",
            "sensors.camera",
            "sensors.imu.estimator",
            "source.imu_failure",
            "navigation.start",
            "navigation.pose",
            "estimator.blocks",
        ];
        let is_in_a_room = section == "navigation" && key.ends_with("_outage");
        if is_in_a_room
            || is_another_part.contains(&section.as_str())
            || is_of_another_kind(&section, key)
            || ["route", "sensors.tags", "source.gnss", "source.imu", "source.mocap"]
                .iter()
                .any(|prefix| section.starts_with(prefix))
        {
            continue;
        }
        let mut changed: FlightConfig = toml::from_str(&with_options(template, |line| line == number)).unwrap();
        // A default that is stated holds for spare IMUs too, and the template has none.
        changed.for_every_imu.clone_from(&config.for_every_imu);
        // The default of some depends on others, and is `None` until then.
        if changed != config {
            let text = format!("{config:?}");
            assert!(
                text.contains(&format!("{key}: None")),
                "[{section}] {line} is not the default"
            );
        }
        count += 1;
    }
    assert!(count > 20, "only {count}");
}

/// Whoever takes in the biases gets what the filter has anyway.
#[test]
fn the_biases_of_the_filter_have_their_defaults() {
    for kind in [FileKind::Flight, FileKind::Sail] {
        let sections = with_sections(kind.template());
        let text = with_options(kind.template(), |number| {
            let (section, line) = &sections[number];
            let is_bias = key_of(line).is_some_and(|key| key.ends_with("_bias"));
            section == "estimator.blocks" && (is_bias || *line == "#[estimator.blocks]")
        });
        let blocks = match kind {
            FileKind::Flight => read::<FlightConfig>(&text).estimator.blocks,
            _ => read::<SailConfig>(&text).estimator.blocks,
        };
        let default = Some(BiasBlock::default());
        let biases = [blocks.accel_bias, blocks.gyro_bias, blocks.baro_bias, blocks.mag_bias];
        assert_eq!(biases, [default; 4], "{kind:?}");
    }
}

/// Whoever takes these lines in tells the estimator what it knew anyway.
#[test]
fn what_the_template_tells_the_estimator_of_an_imu_is_the_truth() {
    for (kind, name) in [(FileKind::Flight, "flight"), (FileKind::Sail, "sail")] {
        let told: ToldImuConfig = read(&section_with(kind.template(), "sensors.imu.estimator", None));
        let of_template = ImuConfig::default();
        let model = of_template.model.errors().with_vibration(of_template.noise_scale);
        assert_eq!(told.imu, Some(of_template.model), "{name}");
        assert_eq!(told.imu_noise_scale, Some(of_template.noise_scale), "{name}");
        let told_and_true = [
            (told.accel_noise_m_s2_per_sqrt_hz, model.accel_noise.si()),
            (told.gyro_noise_rad_s_per_sqrt_hz, model.gyro_noise.si()),
            (told.accel_bias_walk_m_s2_per_sqrt_s, of_template.accel_bias_walk()),
            (told.gyro_bias_walk_rad_s_per_sqrt_s, of_template.gyro_bias_walk()),
        ];
        for (told, is) in told_and_true {
            assert!((told.unwrap() / is - 1.0).abs() < 0.01, "{name}: {told:?} is {is}");
        }
    }
}

/// Whoever takes the lines of the camera in gets one with its true numbers, and nothing else changes.
#[test]
fn the_defaults_of_the_camera_are_true() {
    let template = FileKind::Flight.template();
    let sections = with_sections(template);
    let text = with_options(template, |number| {
        let (section, line) = &sections[number];
        section == "sensors.camera" && (key_of(line).is_some() || line.starts_with("#["))
    });
    let mut expected: FlightConfig = read(template);
    expected.sensors.as_mut().unwrap().camera = Some(CameraSensorConfig::default());
    assert_eq!(read::<FlightConfig>(&text), expected);
}

/// Whoever takes the lines of a local frame in gets motion capture with its true numbers, and nothing of the start changes.
#[test]
fn the_defaults_of_a_local_frame_are_true() {
    for kind in [FileKind::Flight, FileKind::Sail] {
        let template = kind.template().replace("#frame = \"geodetic\"", "frame = \"local\"");
        let sections = with_sections(&template);
        let text = with_options(&template, |number| {
            let (section, line) = &sections[number];
            let is_option = key_of(line).is_some() || line.starts_with("#[");
            ["navigation.start", "navigation.pose"].contains(&section.as_str()) && line.starts_with('#') && is_option
        });
        let frame = match kind {
            FileKind::Flight => read::<FlightConfig>(&text).local_frame,
            _ => read::<SailConfig>(&text).local_frame,
        };
        let expected = LocalFrameConfig {
            is_assigned: true,
            ..LocalFrameConfig::seen_by(PoseSensorConfig::motion_capture())
        };
        assert_eq!(frame, Some(expected));
    }
}

#[test]
fn the_defaults_of_the_estimator_that_it_works_out_are_true() {
    let template = FileKind::Flight.template();
    let sections = with_sections(template);
    let with_all: FlightConfig = toml::from_str(&with_options(template, |number| {
        let (section, line) = &sections[number];
        // The noise is that of the IMU's model to two digits.
        let is_rounded = |key: &str| key.contains("_noise_") && key.contains("_per_sqrt_hz");
        // These need an airspeed sensor, and are tested below.
        let is_of_the_air = |key: &str| {
            ["least_airspeed", "wind_walk", "sideslip"]
                .iter()
                .any(|start| key.starts_with(start))
        };
        // It has no default, and an example in the template.
        let is_wanted = |key: &str| !is_rounded(key) && !is_of_the_air(key) && key != "unaided_acceleration_m_s2";
        section == "estimator" && line.starts_with('#') && key_of(line).is_some_and(is_wanted)
    }))
    .unwrap();
    let config: FlightConfig = toml::from_str(template).unwrap();
    assert_ne!(with_all.estimator, config.estimator);
    assert_eq!(with_all.estimator.name(), config.estimator.name());
    let settings = |config: &FlightConfig| format!("{:?}", config.estimator.ins_config().unwrap());
    assert_eq!(settings(&with_all), settings(&config));

    let with_airspeed = |options: &[&str]| -> FlightConfig {
        let text = with_options(template, |number| {
            let (section, line) = &sections[number];
            section == "estimator" && key_of(line).is_some_and(|key| options.contains(&key))
        });
        toml::from_str(&text.replace("airspeed = false", "airspeed = true")).unwrap()
    };
    let of_the_air = ["airspeed", "least_airspeed_m_s", "wind_walk_m_s_per_sqrt_s"];
    let least = with_airspeed(&of_the_air[..1]);
    assert!(least.estimator.airspeed);
    assert_eq!(settings(&with_airspeed(&of_the_air)), settings(&least));
}

/// Takes in the commented options of one section, but only these keys if some are given.
fn section_with(template: &str, section: &str, kind: Option<(&str, &[String])>) -> String {
    let mut text = String::new();
    for (name, line) in with_sections(template) {
        let option = line.strip_prefix('#').unwrap_or(line);
        let Some(key) = key_of(line).filter(|_| name == section) else {
            continue;
        };
        match kind {
            Some((kind, _)) if key == "kind" => {
                text.extend(["kind = '", kind, "'\n"]);
            }
            Some((_, keys)) if !keys.iter().any(|wanted| wanted == key) => {}
            _ => text.extend([option, "\n"]),
        }
    }
    text
}

fn read<C: DeserializeOwned + Debug>(text: &str) -> C {
    toml::from_str(text).unwrap_or_else(|error| panic!("{error}in:\n{text}"))
}

#[test]
fn what_belongs_to_another_choice_can_be_used_as_it_is() {
    let template = FileKind::Flight.template();
    for (kind, keys) in kinds::<WindConfig>() {
        read::<WindConfig>(&section_with(template, "source.wind", Some((&kind, &keys))));
    }
    for (kind, keys) in kinds::<GuidanceConfig>() {
        read::<GuidanceConfig>(&section_with(template, "guidance", Some((&kind, &keys))));
    }
    for template in [template, FileKind::Sail.template(), FileKind::Drive.template()] {
        let mavlink: MavlinkConfig = read(&section_with(template, "mavlink", None));
        assert!(mavlink.fences.is_some());
        let without_fences = MavlinkConfig {
            fences: None,
            ..mavlink
        };
        assert_eq!(without_fences, MavlinkConfig::default());
        read::<OdometryConfig>(&section_with(template, "mavlink.odometry", None));
        read::<OdometryStartConfig>(&section_with(template, "mavlink.odometry.start", None));
        let sensor: OdometryMountingConfig = read(&section_with(template, "mavlink.odometry.sensor", None));
        assert_eq!(sensor, OdometryMountingConfig::default());
    }
    read::<MissionSource>(&section_with(template, "mission", None));
    let visual: OdometrySensorConfig = read(&section_with(template, "sensors.odometry", None));
    assert_eq!(visual.kind, OdometryKind::Visual);
    let failure: ImuFailureConfig = read(&section_with(template, "source.imu_failure", None));
    assert_eq!(failure.kind, ImuFailureKind::Drifts);
    let route = FileKind::Route.template();
    read::<HillConfig>(&section_with(route, "hill", None));
    for template in [route, FileKind::Mission.template()] {
        read::<FenceConfig>(&section_with(template, "fence", None));
    }
    read::<HeightsConfig>(&section_with(FileKind::Mission.template(), "heights", None));
}

/// All options of a template, also those that are commented out.
fn with_everything(template: &str) -> String {
    with_options(template, |number| {
        let line = template.lines().nth(number).unwrap();
        line.starts_with("#[") || (line.starts_with('#') && key_of(line).is_some())
    })
}

#[test]
fn a_route_can_be_planned_with_and_without_its_options() {
    let template = FileKind::Route.template();
    let straight = plan_mission(&read::<RouteConfig>(template)).unwrap();
    let around = plan_mission(&read::<RouteConfig>(&with_everything(template))).unwrap();
    assert!(around.item.len() > straight.item.len());
    assert_eq!((straight.fence.len(), around.fence.len()), (0, 1));
}

#[test]
fn the_template_of_a_drive_drives() {
    let mut config: DriveFile = read(FileKind::Drive.template());
    config.output.folder = folder("drive");
    let summary = drive::run(&DriveConfig::try_from(&config).unwrap()).unwrap();
    assert!(summary.is_success(), "{summary}");
}

/// A new empty folder for the files of one test.
fn folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("setup").join(name);
    if folder.exists() {
        fs::remove_dir_all(&folder).unwrap();
    }
    fs::create_dir_all(&folder).unwrap();
    folder
}

/// Answers the questions about a flight, and reads what comes of it.
fn answered(path: &Path, answers: &[&str]) -> FlightConfig {
    let made = guide(
        (answers.join("\n") + "\n").as_bytes(),
        Vec::new(),
        Some(path.to_owned()),
    )
    .unwrap();
    assert_eq!(made.path, path);
    FlightConfig::read(path).unwrap()
}

/// Flies the legs of `config`. The vehicle must stay within `limit` metres RMS of each, as in the examples.
fn assert_flies(mut config: FlightConfig, output: PathBuf, limit: f64) {
    config.output.folder = output;
    let summary = fly::run(&config).unwrap();
    assert_eq!(summary.legs.len(), config.leg.len());
    for leg in &summary.legs {
        assert!(leg.distance.rms.get::<meter>() < limit, "{summary}");
        assert!(leg.height.rms.get::<meter>() < 2.0, "{summary}");
    }
    assert!(summary.failures.is_empty(), "{summary}");
}

/// Enter, to each question about a flight with legs in still air.
const DEFAULTS: [&str; 12] = [""; 12];

#[test]
fn the_defaults_of_the_questions_are_the_template() {
    let config = answered(&folder("defaults").join("flight.toml"), &DEFAULTS);
    assert_eq!(config, read(FileKind::Flight.template()));
}

#[test]
fn the_template_flies() {
    assert_flies(read(FileKind::Flight.template()), folder("template"), 2.0);
}

#[test]
fn the_fixed_wing_flies_as_answered() {
    let folder = folder("fixed-wing");
    let mut answers = DEFAULTS;
    answers[0] = "fixed-wing";
    let config = answered(&folder.join("flight.toml"), &answers);
    assert_flies(config, folder, 3.0);
}

#[test]
fn both_vehicles_fly_in_gusts_with_every_part() {
    for (vehicle, limit) in [("1", 3.0), ("2", 6.0)] {
        for (number, (estimator, guidance, controller)) in
            [("1", "1", "1"), ("2", "2", "2"), ("1", "3", "1"), ("2", "4", "2")]
                .into_iter()
                .enumerate()
        {
            let folder = folder(&format!("gusts-{vehicle}-{number}"));
            let path = folder.join("flight.toml");
            let start = ["47.4", "8.5", "488", "120"];
            let wind = ["gusts", "4", "300"];
            let outage = ["yes", "40", "10"];
            let answers = [
                &[vehicle, "legs"][..],
                &start,
                &wind,
                &outage,
                &[estimator, guidance, controller, "flown"],
            ];
            let config = answered(&path, &answers.concat());
            assert_eq!(config.output.folder, Path::new("flown"));
            assert_flies(config, folder, limit);
        }
    }
}

#[test]
fn the_wind_blows_away_from_where_it_comes() {
    let path = folder("wind").join("flight.toml");
    let config = answered(
        &path,
        &["", "", "", "", "", "", "steady", "5", "270", "", "", "", "", ""],
    );
    let west_wind = WindConfig::Steady {
        to_north_m_s: 0.0,
        to_east_m_s: 5.0,
    };
    let FlightSource::Simulator { wind, .. } = config.source else {
        panic!("expected simulator source");
    };
    assert_eq!(wind, west_wind);
    assert!(!fs::read_to_string(path).unwrap().contains("-0.0\n"));
}

#[test]
fn an_outage_of_no_time_is_asked_for_again() {
    let path = folder("no-outage").join("flight.toml");
    let config = answered(
        &path,
        &["", "", "", "", "", "", "", "Yes", "30", "0", "5", "", "", "", ""],
    );
    let FlightSource::Simulator { gnss_outage, .. } = config.source else {
        panic!("expected simulator source");
    };
    assert_eq!(gnss_outage.unwrap().duration_s.to_bits(), 5.0_f64.to_bits());
    fly::check(&config).unwrap();
}

#[test]
fn the_check_finds_what_a_flight_would_refuse() {
    let good: FlightConfig = read(FileKind::Flight.template());
    fly::check(&good).unwrap();
    let mut on_the_ground = good.clone();
    on_the_ground.leg.clear();
    on_the_ground.mavlink = Some(MavlinkConfig::default());
    fly::check(&on_the_ground).unwrap();
    for config in [good, on_the_ground] {
        let mut without_time = config.clone();
        let FlightSource::Simulator { gnss_outage, .. } = &mut without_time.source else {
            panic!("expected simulator source");
        };
        *gnss_outage = Some(OutageConfig {
            begin_s: 30.0,
            duration_s: 0.0,
        });
        let mut without_baro = config;
        without_baro.sensors.as_mut().unwrap().baro = None;
        without_baro.estimator.baro = true;
        for (config, what) in [(without_time, "duration_s"), (without_baro, "baro")] {
            let message = fly::check(&config).unwrap_err().to_string();
            assert!(message.contains(what), "{message}");
        }
    }
}

#[test]
fn a_height_with_decimals_stays_short() {
    let path = folder("decimals").join("flight.toml");
    let config = answered(&path, &["", "", "", "", "150.1", "", "", "", "", "", "", ""]);
    fly::check(&config).unwrap();
    let text = fs::read_to_string(path).unwrap();
    assert_eq!(text.matches("height_m = 160.1\n").count(), 2, "{text}");
}

#[test]
fn both_vehicles_fly_the_mission_of_the_template() {
    let folder = folder("mission");
    let mission = folder.join("mission.toml");
    fs::write(&mission, with_everything(FileKind::Mission.template())).unwrap();
    for vehicle in ["multirotor", "fixed-wing"] {
        let path = folder.join(format!("{vehicle}.toml"));
        let what = [vehicle, "mission", mission.to_str().unwrap()];
        let answers = [&what[..], &[""; 10]].concat();
        let mut config = answered(&path, &answers);
        assert_eq!(config.leg, []);
        config.output.folder = folder.join(vehicle);
        let summary = fly::run(&config).unwrap();
        assert!(summary.failures.is_empty(), "{summary}");
    }
}

#[test]
fn a_ground_station_can_plan_the_mission() {
    let path = folder("ground-station").join("flight.toml");
    let mut answers = DEFAULTS;
    answers[1] = "ground-station";
    let config = answered(&path, &answers);
    assert_eq!((config.leg.len(), &config.mission), (0, &None));
    assert_eq!(config.mavlink, Some(MavlinkConfig::default()));
    fly::check(&config).unwrap();
}

#[test]
fn the_guided_file_keeps_every_option() {
    let path = folder("options").join("flight.toml");
    let mut answers = DEFAULTS;
    answers[..2].copy_from_slice(&["fixed-wing", "ground-station"]);
    answered(&path, &answers);
    let options = |text: &str| {
        let options = text.lines().filter_map(key_of).map(str::to_owned);
        options.collect::<Vec<_>>()
    };
    let text = fs::read_to_string(path).unwrap();
    assert_eq!(options(&text), options(FileKind::Flight.template()));
}

#[test]
fn it_writes_nothing_if_the_answers_end_too_early() {
    let path = folder("early").join("flight.toml");
    for count in 0..DEFAULTS.len() {
        let answers = "\n".repeat(count);
        let error = guide(answers.as_bytes(), Vec::new(), Some(path.clone())).unwrap_err();
        assert!(matches!(error, SetupError::Ended), "{count}: {error}");
        assert!(!path.exists());
    }
}

#[test]
fn it_asks_for_another_name_instead_of_losing_the_answers() {
    let folder = folder("names");
    let (taken, new) = (folder.join("taken.toml"), folder.join("new.toml"));
    fs::write(&taken, "mine").unwrap();
    let nowhere = folder.join("nowhere/flight.toml");
    let answers = format!(
        "{}{}\n{}\n",
        "\n".repeat(DEFAULTS.len()),
        taken.display(),
        new.display()
    );
    let mut said = Vec::new();
    let made = guide(answers.as_bytes(), &mut said, Some(nowhere)).unwrap();
    assert_eq!(made.path, new);
    assert_eq!(fs::read_to_string(&taken).unwrap(), "mine");
    let said = String::from_utf8(said).unwrap();
    assert!(
        said.contains("can't write") && said.contains("is there already"),
        "{said}"
    );
}

/// Runs `brant` with these arguments in `folder`, and types the `answers`.
fn brant(folder: &Path, arguments: &[&str], answers: &str) -> Output {
    let mut running = Command::new(env!("CARGO_BIN_EXE_brant"))
        .args(arguments)
        .current_dir(folder)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    // It may end without reading them.
    running.stdin.take().unwrap().write_all(answers.as_bytes()).ok();
    running.wait_with_output().unwrap()
}

fn text(bytes: Vec<u8>) -> String {
    String::from_utf8(bytes).unwrap()
}

#[test]
fn the_command_prints_a_template_or_writes_a_new_file() {
    let folder = folder("command");
    for (arguments, kind) in [
        (&["setup"][..], FileKind::Flight),
        (&["setup", "flight"], FileKind::Flight),
        (&["setup", "mission"], FileKind::Mission),
        (&["setup", "drive"], FileKind::Drive),
        (&["setup", "sail"], FileKind::Sail),
    ] {
        let done = brant(&folder, arguments, "");
        assert!(done.status.success());
        assert_eq!(text(done.stdout), kind.template());
        assert_eq!(text(done.stderr), "");
    }
    let write = ["setup", "flight", "-o", "flight.toml"];
    let done = brant(&folder, &write, "");
    assert!(done.status.success());
    assert_eq!(
        text(done.stdout),
        "flight.toml is ready. Fly it with: brant fly flight.toml\n"
    );
    assert_eq!(
        fs::read_to_string(folder.join("flight.toml")).unwrap(),
        FileKind::Flight.template()
    );
    for kind in ["route", "record", "tags"] {
        assert_eq!(brant(&folder, &["setup", kind], "").status.code(), Some(2));
    }
    let again = brant(&folder, &write, "");
    assert_eq!(again.status.code(), Some(1));
    assert!(text(again.stderr).starts_with("error: flight.toml is there already"));
}

#[test]
fn hardware_sources_use_the_recorder_in_each_vehicle_command() {
    let folder = folder("hardware-source");
    fs::write(
        folder.join("hardware.toml"),
        r#"
[source]
kind = "hardware"
[source.gnss]
port = "no-gnss"
[source.imu]
bus = "no-spi"
x_axis = "forward"
y_axis = "left"
[output]
folder = "out"
"#,
    )
    .unwrap();
    for command in ["fly", "drive", "sail"] {
        let done = brant(&folder, &[command, "hardware.toml"], "");
        let error = text(done.stderr);
        assert_eq!(done.status.code(), Some(1), "{command}: {error}");
        if cfg!(target_os = "linux") {
            assert!(error.contains("[imu]: no-spi"), "{command}: {error}");
        } else {
            assert!(error.contains("only a Linux computer can record"), "{command}: {error}");
        }
        for file in ["flight.mcap", "drive.mcap", "sail.mcap"] {
            assert!(!folder.join("out").join(file).exists());
        }
    }
}

#[test]
fn the_guided_command_says_what_to_do_next() {
    let folder = folder("guided-command");
    let guided = |file: &str, answers: &str| {
        let done = brant(&folder, &["setup", "--guided", "-o", file], answers);
        (done.status.success(), text(done.stdout) + &text(done.stderr))
    };
    let enter = |count| "\n".repeat(count);
    let (is_done, said) = guided("a.toml", &enter(12));
    assert!(
        is_done && said.ends_with("a.toml is ready. Fly it with: brant fly a.toml\n"),
        "{said}"
    );
    let (is_done, said) = guided("b.toml", &format!("\nmission\n{}", enter(22)));
    assert!(
        is_done && said.contains("There is no mission.toml yet. Make it now?") && said.contains("Fly it with"),
        "{said}"
    );
    let mission = MissionConfig::read(&folder.join("mission.toml")).unwrap();
    assert_eq!(mission.item.len(), 4);
    let (is_done, said) = guided("b2.toml", &format!("\nmission\nother.toml\nno\n{}", enter(10)));
    let next = "there is no other.toml yet. Make one with: brant setup mission -o other.toml\n";
    assert!(is_done && said.contains(next), "{said}");
    // A mission in more wind than the vehicle can stand.
    for vehicle in ["multirotor", "fixed-wing"] {
        let file = format!("windy-{vehicle}.toml");
        let answers = format!("{vehicle}\nground-station\n{}steady\n40\n{}", enter(4), enter(6));
        let (is_done, said) = guided(&file, &answers);
        assert!(
            is_done && said.contains("isn't ready to fly") && said.contains("[source.wind]"),
            "{said}"
        );
    }
    // Legs in more wind than the multirotor can stand.
    let (is_done, said) = guided("c.toml", &format!("{}steady\n40\n{}", enter(6), enter(6)));
    assert!(is_done && said.contains("it isn't ready to fly"), "{said}");
    let (is_done, said) = guided("a.toml", &enter(20));
    assert!(
        !is_done && !said.contains("Which vehicle?") && said.contains("is there already"),
        "{said}"
    );
    let (is_done, said) = guided("d.toml", &enter(3));
    assert!(!is_done && said.contains("no file was written"), "{said}");
    assert!(!folder.join("d.toml").exists());
    let drive = brant(&folder, &["setup", "drive", "--guided"], "");
    assert_eq!(drive.status.code(), Some(1));
    assert!(text(drive.stderr).contains("no --guided for a drive"));
}

/// Enter, to each question about a route without hills and fences, and about a mission with one waypoint and no fence.
const ROUTE_DEFAULTS: [&str; 13] = [""; 13];
const MISSION_DEFAULTS: [&str; 8] = [""; 8];

type Questions = fn(&[u8], &mut Vec<u8>, Option<PathBuf>) -> Result<PathBuf, SetupError>;

/// Answers the questions of a route or a mission. Returns what was said.
fn answer(questions: Questions, path: &Path, answers: &[&str]) -> String {
    let mut said = Vec::new();
    let made = questions((answers.join("\n") + "\n").as_bytes(), &mut said, Some(path.to_owned())).unwrap();
    assert_eq!(made, path);
    text(said)
}

const ROUTE: Questions = |input, output, file| guide_route(input, output, file);
const MISSION: Questions = |input, output, file| guide_mission(input, output, file);

#[test]
fn both_vehicles_can_plan_the_route_of_the_defaults() {
    let folder = folder("route-defaults");
    for vehicle in ["multirotor", "fixed-wing"] {
        let path = folder.join(format!("{vehicle}.toml"));
        let mut answers = ROUTE_DEFAULTS;
        answers[0] = vehicle;
        answer(ROUTE, &path, &answers);
        let config = RouteConfig::read(&path).unwrap();
        assert_eq!((config.hill.len(), config.fence.len()), (0, 0));
        plan_mission(&config).unwrap();
    }
}

#[test]
fn a_route_goes_around_what_was_answered() {
    let path = folder("route-around").join("route.toml");
    let hills = ["yes", "2200", "-900", "150", "1200", "y", "", "", "80", "300", "no"];
    let fences = [
        "yes", "keep-out", "1400", "2000", "-300", "900", "yes", "keep-in", "", "5500", "", "2500", "",
    ];
    let answers = [&ROUTE_DEFAULTS[..11], &hills, &fences].concat();
    answer(ROUTE, &path, &answers);
    let config = RouteConfig::read(&path).unwrap();
    let hills: Vec<_> = config
        .hill
        .iter()
        .map(|hill| [hill.north_m, hill.east_m, hill.height_m, hill.width_m].map(f64::to_bits))
        .collect();
    let expected = [[2200.0, -900.0, 150.0, 1200.0], [1750.0, 250.0, 80.0, 300.0]];
    assert_eq!(hills, expected.map(|hill| hill.map(f64::to_bits)));
    let [out, within] = config.fence.as_slice() else {
        panic!("{:?}", config.fence);
    };
    assert_eq!(
        out.corners_m,
        [[1400.0, -300.0], [2000.0, -300.0], [2000.0, 900.0], [1400.0, 900.0]]
    );
    assert_eq!(within.corners_m[0], [-1500.0, -1500.0]);
    let planned = plan_mission(&config).unwrap();
    assert!(planned.item.len() > 5 && planned.fence.len() == 2, "{planned}");
    // The explanations are still there.
    let file = fs::read_to_string(path).unwrap();
    assert_eq!(file.matches("# Round hills, one section for each").count(), 1, "{file}");
}

#[test]
fn a_mission_has_what_was_answered() {
    let folder = folder("mission-answers");
    let mission = folder.join("mission.toml");
    let answers = [
        "50", // the take-off
        "0", "0", "80", // right above the start
        "700", "200", "90", "20", "150", "yes", // stays there
        "", "", "", "", "no", // the suggested place
        "return", "yes", "keep-in", "-2000", "2500", "-2000", "2500", "",
    ];
    let said = answer(MISSION, &mission, &answers);
    assert!(said.contains("It can't fly there: "), "{said}");
    let config = MissionConfig::read(&mission).unwrap();
    let expected = vec![
        ItemConfig::TakeOff { height_m: 50.0 },
        waypoint(700.0, 200.0, 90.0),
        ItemConfig::Loiter {
            seconds: 20.0,
            radius_m: 150.0,
        },
        waypoint(700.0, 700.0, 90.0),
        ItemConfig::Return {},
        ItemConfig::Land {},
    ];
    assert_eq!(config.item, expected);
    assert_eq!(config.geofences().unwrap().len(), 1);
}

/// The fence is 200 m wide, and the suggested waypoint is far outside.
#[test]
fn a_mission_that_leads_across_a_fence_is_not_written() {
    let folder = folder("mission-fence");
    let keep_in = ["yes", "keep-in", "-100", "100", "-100", "100", "no"];
    let defaults = [""; 7];
    let conflict = "It can't fly like that: item 2 of the mission leads across fence 1.";
    for (name, change, place, fences) in [
        (
            "place",
            &["waypoint", "300", "50", "", "waypoint", "50", "60", ""][..],
            [50.0, 60.0],
            1,
        ),
        (
            "fence",
            &["fences", "yes", "keep-in", "-100", "900", "-100", "900", "no"],
            [800.0, 300.0],
            1,
        ),
        // Enter alone gets out of it too.
        ("enter", &["", ""], [800.0, 300.0], 0),
    ] {
        let path = folder.join(format!("{name}.toml"));
        let said = answer(MISSION, &path, &[&defaults, &keep_in, change].concat());
        assert!(said.contains(conflict), "{said}");
        let config = MissionConfig::read(&path).unwrap();
        assert_eq!(config.item[1], waypoint(place[0], place[1], 100.0));
        assert_eq!(config.fence.len(), fences);
    }
}

const fn waypoint(north_m: f64, east_m: f64, height_m: f64) -> ItemConfig {
    ItemConfig::Waypoint {
        north_m,
        east_m,
        height_m,
    }
}

#[test]
fn a_flight_can_make_its_mission_and_both_vehicles_fly_it() {
    let folder = folder("flight-and-mission");
    for vehicle in ["multirotor", "fixed-wing"] {
        let path = folder.join(format!("{vehicle}.toml"));
        let mission = folder.join(format!("{vehicle}-mission.toml"));
        let answers = [
            &[vehicle, "mission", mission.to_str().unwrap(), "yes"][..],
            // The mission: 20 s at its only waypoint. Then the rest of the flight.
            &["", "", "", "", "20", "", "", "", ""],
            &[""; 10],
        ];
        let mut config = answered(&path, &answers.concat());
        assert!(mission.exists());
        config.output.folder = folder.join(vehicle);
        let summary = fly::run(&config).unwrap();
        assert!(summary.failures.is_empty(), "{summary}");
    }
}

#[test]
fn a_mission_stops_asking_when_it_is_full() {
    let path = folder("full").join("mission.toml");
    let mut answers = vec![""];
    for _ in 0..40 {
        answers.extend(["", "", "", "5", "", "yes"]);
    }
    // The answers that are left over don't fit the other questions, which are asked again.
    guide_mission((answers.join("\n") + "\n").as_bytes(), Vec::new(), Some(path.clone())).unwrap();
    let mission = MissionConfig::read(&path).unwrap();
    assert_eq!(mission.item.len(), 31);
    mission.mission().unwrap();
}

#[test]
fn a_route_and_a_mission_write_nothing_if_the_answers_end_too_early() {
    let folder = folder("too-early");
    let whole: [(Questions, usize); 2] = [(ROUTE, ROUTE_DEFAULTS.len()), (MISSION, MISSION_DEFAULTS.len())];
    for (questions, count) in whole {
        for given in 0..count {
            let path = folder.join("early.toml");
            let error = questions("\n".repeat(given).as_bytes(), &mut Vec::new(), Some(path.clone())).unwrap_err();
            assert!(matches!(error, SetupError::Ended), "{given}: {error}");
            assert!(!path.exists());
        }
        let path = folder.join(format!("{count}.toml"));
        answer(questions, &path, &vec![""; count]);
        let error = questions(b"", &mut Vec::new(), Some(path)).unwrap_err();
        assert!(matches!(error, SetupError::Exists { .. }), "{error}");
    }
}

#[test]
fn the_guided_mission_says_what_to_do_next() {
    let folder = folder("guided-mission-command");
    let done = brant(
        &folder,
        &["setup", "mission", "--guided", "-o", "m.toml"],
        &"\n".repeat(8),
    );
    let said = text(done.stdout);
    assert!(
        said.ends_with("m.toml is ready. Name it under [mission] in the config of a flight.\n"),
        "{said}"
    );
}

//! Flights and trips without GNSS, in a frame that is nowhere on the Earth. The command line can't ask for these yet, only code can.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs;
use std::path::{Path, PathBuf};

use brant_cli::config::{
    ArmingConfig, BaroConfig, BiasBlock, BlockRole, ControllerConfig, CurrentConfig, Date, EstimatorConfig,
    EstimatorKind, FailsafeConfig, FlightConfig, FlightSource, FlightVehicleConfig, GnssConfig, GuidanceConfig,
    LegConfig, LocalFrameConfig, LocalStartConfig, MissionSource, OdometryKind, OdometrySensorConfig, OutageConfig,
    Output, PoseSensorConfig, RangeConfig, SailConfig, SailSource, SensorsConfig, StartConfig, VehicleKind,
    WavesConfig, WindConfig,
};
use brant_cli::fly::{FlightError, FlightSummary};
use brant_cli::{fly, sail};
use brant_flight::{Failsafe, Mode};
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;
use strapdown_cli::log::{FlightTruth, LogItem, LogReader};

/// Up to 1.5 m, 3 m to the north and 2 m to the east, a wait there, and back.
const ROOM: &str = r#"
[[item]]
kind = "take-off"
height_m = 1.5
[[item]]
kind = "waypoint"
north_m = 3.0
east_m = 0.0
height_m = 1.5
[[item]]
kind = "waypoint"
north_m = 3.0
east_m = 2.0
height_m = 1.0
[[item]]
kind = "loiter"
seconds = 5.0
radius_m = 1.0
[[item]]
kind = "return"
[[item]]
kind = "land"
"#;

/// 30 m to the north, a wait there, and back.
const HARBOUR: &str = r#"
[[item]]
kind = "take-off"
height_m = 1.0
[[item]]
kind = "waypoint"
north_m = 30.0
east_m = 0.0
height_m = 1.0
[[item]]
kind = "loiter"
seconds = 20.0
radius_m = 5.0
[[item]]
kind = "return"
[[item]]
kind = "land"
"#;

/// The floor is 2 m below the origin.
const IN_THE_ROOM: LocalStartConfig = LocalStartConfig {
    north_m: 4.0,
    east_m: -1.5,
    ground_m: -2.0,
    heading_deg: 70.0,
};

/// A new empty folder for the files of one test.
fn folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("local_frame").join(name);
    if folder.exists() {
        fs::remove_dir_all(&folder).unwrap();
    }
    fs::create_dir_all(&folder).unwrap();
    folder
}

/// A flight of [`ROOM`], with its results in `out` of the folder. Where it would be on the Earth is no place at all.
fn in_a_room(name: &str, frame: LocalFrameConfig) -> FlightConfig {
    let folder = folder(name);
    let mission = folder.join("mission.toml");
    fs::write(&mission, ROOM).unwrap();
    FlightConfig {
        source: FlightSource::Simulator {
            seed: 1,
            date: Some(Date {
                year: 2026,
                month: 6,
                day: 21,
            }),
            start: Some(StartConfig {
                latitude_deg: f64::NAN,
                longitude_deg: f64::NAN,
                height_m: f64::NAN,
                course_deg: f64::NAN,
                speed_m_s: None,
            }),
            surroundings: None,
            wind: WindConfig::None {},
            gnss_outage: None,
            mag_outage: None,
            imu_failure: Vec::new(),
            gnss_drift: None,
        },
        sensors: None,
        vehicle: FlightVehicleConfig::of(VehicleKind::Multirotor),
        estimator: EstimatorConfig::new(EstimatorKind::Ekf),
        for_every_imu: Vec::new(),
        guidance: GuidanceConfig::LineOfSight { lookahead_m: None },
        controller: ControllerConfig::GEOMETRIC,
        leg: Vec::new(),
        mission: Some(MissionSource { file: mission }),
        mavlink: None,
        route: None,
        arming: ArmingConfig::default(),
        failsafe: FailsafeConfig::default(),
        start_uncertainty: brant_cli::config::StartUncertaintyConfig::default(),
        local_frame: Some(frame),
        signals: None,
        output: Output::new(folder.join("out")),
    }
}

/// A trip of [`HARBOUR`].
fn in_a_harbour(name: &str, frame: LocalFrameConfig) -> SailConfig {
    let folder = folder(name);
    let mission = folder.join("mission.toml");
    fs::write(&mission, HARBOUR).unwrap();
    let mut config = SailConfig::new(mission, folder.join("out"));
    if let SailSource::Simulator { start: Some(start), .. } = &mut config.source {
        start.latitude_deg = f64::NAN;
    }
    config.local_frame = Some(frame);
    config
}

/// The truth in a log, after it has made sure that the log says that it is nowhere on the Earth.
fn truth(log: &Path) -> Vec<FlightTruth> {
    let reader = LogReader::open(log).unwrap();
    assert!(reader.is_local());
    let items = reader.map(|record| record.unwrap().item);
    items
        .filter_map(|item| match item {
            LogItem::Truth(truth) => Some(truth),
            _ => None,
        })
        .collect()
}

/// North, east and up of the origin, in metres.
fn place(truth: &FlightTruth) -> [f64; 3] {
    let [north, east, down] = truth.state.position.get::<meter>().into();
    [north, east, -down]
}

fn distance(one: [f64; 3], other: [f64; 3]) -> f64 {
    one.iter()
        .zip(other)
        .map(|(one, other)| (one - other).powi(2))
        .sum::<f64>()
        .sqrt()
}

/// Fails unless the vehicle did all of its mission, and nothing else.
fn assert_went_well(summary: &FlightSummary) {
    let mission = summary.mission.as_ref().unwrap();
    assert!(mission.failsafes.is_empty() && summary.failures.is_empty(), "{summary}");
    let modes = [Mode::TakeOff, Mode::Mission, Mode::Return, Mode::Land];
    for mode in modes {
        assert!(
            mission.stages.iter().any(|stage| stage.stage.mode == mode),
            "{mode:?} in {summary}"
        );
    }
}

/// When a failsafe began, and why, and when the last part of the mission was over, in seconds.
fn failsafe(summary: &FlightSummary) -> (f64, Failsafe, f64) {
    let mission = summary.mission.as_ref().unwrap();
    let [(began, failsafe)] = mission.failsafes[..] else {
        panic!("{summary}");
    };
    (
        began.as_seconds(),
        failsafe,
        mission.stages.last().unwrap().end.as_seconds(),
    )
}

/// With each of the three kinds of sources, a multirotor arms, flies its mission and lands where it started.
#[test]
fn a_multirotor_flies_a_mission_in_a_room() {
    let sources = [
        ("motion_capture", PoseSensorConfig::motion_capture(), false),
        ("tags", PoseSensorConfig::tags(), false),
        ("lidar", PoseSensorConfig::flat_lidar(), false),
        ("assigned", PoseSensorConfig::flat_lidar(), true),
    ];
    for (name, pose, is_assigned) in sources {
        let config = in_a_room(
            name,
            LocalFrameConfig {
                start: IN_THE_ROOM,
                is_assigned,
                ..LocalFrameConfig::seen_by(pose)
            },
        );
        fly::check(&config).unwrap();
        assert_eq!(fly::warning(&config).unwrap(), None);
        let summary = fly::run(&config).unwrap();
        assert_went_well(&summary);
        let largest = summary.position_error.size.largest;
        assert!(largest < Length::new::<meter>(0.25), "{name}: {summary}");
        assert!(summary.position_error.standard_deviations < 2.0, "{name}: {summary}");

        let truth = truth(&config.output.folder.join("flight.mcap"));
        let (first, last) = (place(&truth[0]), place(truth.last().unwrap()));
        // Its centre of mass is 22 cm above the floor.
        assert!(distance(first, [4.0, -1.5, -1.78]) < 0.01, "{first:?}");
        assert!(distance(last, first) < 0.25, "{name}: from {first:?} to {last:?}");
        for corner in [[7.0, -1.5, -0.28], [7.0, 0.5, -0.78]] {
            let nearest = truth.iter().map(|truth| distance(place(truth), corner));
            assert!(nearest.fold(f64::INFINITY, f64::min) < 0.3, "{name}: {corner:?}");
        }
        for plot in ["track.svg", "height-airspeed.svg"] {
            assert!(config.output.folder.join(plot).exists(), "{plot}");
        }
        let heights = fs::read_to_string(config.output.folder.join("height-airspeed.svg")).unwrap();
        assert!(heights.contains("Height above the origin"));
    }
}

/// The barometer of the simulator wanders with the weather, so the vehicle needs its range finder. If both are silent, it comes down.
#[test]
fn a_multirotor_comes_down_when_it_loses_a_sensor() {
    let outage = Some(OutageConfig {
        begin_s: 25.0,
        duration_s: 1000.0,
    });
    let seen = LocalFrameConfig::seen_by(PoseSensorConfig::flat_lidar());
    let blind = LocalFrameConfig {
        pose_outage: outage,
        ..seen
    };
    let without_height = LocalFrameConfig {
        height_outage: outage,
        ..seen
    };
    let without_all = LocalFrameConfig {
        height_outage: outage,
        ..blind
    };
    for (name, frame, down_within) in [
        ("blind", blind, 9.0),
        ("without_height", without_height, 18.0),
        ("without_all", without_all, 9.0),
    ] {
        let config = in_a_room(name, frame);
        let summary = fly::run(&config).unwrap();
        let (began, reason, ended) = failsafe(&summary);
        assert!(matches!(reason, Failsafe::NavigationLost(_)), "{name}: {reason}");
        assert!((27.0..36.0).contains(&began), "{name}: {summary}");
        assert!(ended - 25.0 < down_within, "{name}: {summary}");
        let mission = summary.mission.as_ref().unwrap();
        assert_eq!(
            mission.stages.last().unwrap().stage.mode,
            Mode::Descend,
            "{name}: {summary}"
        );
    }
}

/// The fence is measured from the origin of the frame, and not from the start, which is 4 m further to the north.
#[test]
fn a_fence_stays_where_the_frame_has_it() {
    let fence = |farthest: f64| {
        format!(
            "{ROOM}\n[[fence]]\nkind = \"keep-in\"\ncorners_m = [[-10.0, -10.0], [{farthest}, -10.0], [{farthest}, 10.0], \
             [-10.0, 10.0]]\n"
        )
    };
    let frame = LocalFrameConfig {
        start: IN_THE_ROOM,
        ..LocalFrameConfig::seen_by(PoseSensorConfig::motion_capture())
    };
    let config = in_a_room("fence", frame);
    let mission = &config.mission.as_ref().unwrap().file;
    fs::write(mission, fence(8.0)).unwrap();
    assert_went_well(&fly::run(&config).unwrap());
    fs::write(mission, fence(6.0)).unwrap();
    let refused = fly::run(&config).unwrap_err().to_string();
    assert!(refused.contains("fence"), "{refused}");
}

/// The vehicle flies 1.5 m above a floor that is 2 m below the origin.
#[test]
fn a_ceiling_is_measured_from_the_origin_of_the_frame() {
    let ceiling = |height: f64| format!("{ROOM}\n[heights]\nceiling_m = {height}\n");
    let frame = LocalFrameConfig {
        start: IN_THE_ROOM,
        ..LocalFrameConfig::seen_by(PoseSensorConfig::motion_capture())
    };
    let config = in_a_room("ceiling", frame);
    let mission = &config.mission.as_ref().unwrap().file;
    fs::write(mission, ceiling(0.5)).unwrap();
    assert_went_well(&fly::run(&config).unwrap());
    fs::write(mission, ceiling(-0.8)).unwrap();
    let refused = fly::run(&config).unwrap_err().to_string();
    assert!(refused.contains("ceiling"), "{refused}");
}

/// It has been told where it starts. From then on, only the camera shows how it moves, and the range finder how high it is.
#[test]
fn a_camera_on_board_brings_it_through_a_room_that_shows_no_positions() {
    let camera = OdometrySensorConfig::new(OdometryKind::Visual);
    let flown = |name, odometry| {
        let mut config = in_a_room(name, LocalFrameConfig::assigned(IN_THE_ROOM));
        config.sensors = Some(SensorsConfig {
            odometry,
            baro: Some(BaroConfig::default()),
            range: Some(RangeConfig::default()),
            ..SensorsConfig::only_imu()
        });
        fly::run(&config).unwrap()
    };
    let with = flown("camera", vec![camera]);
    assert_went_well(&with);
    let largest = with.position_error.size.largest;
    assert!(largest < Length::new::<meter>(0.5), "{with}");
    let without = flown("no_camera", Vec::new());
    assert!(!without.mission.as_ref().unwrap().failsafes.is_empty(), "{without}");
}

#[test]
fn a_boat_sails_a_mission_in_a_harbour() {
    let start = LocalStartConfig {
        north_m: -12.0,
        east_m: 5.0,
        ground_m: 1.0,
        heading_deg: 20.0,
    };
    let log = OdometrySensorConfig {
        right_m_s: Some(0.02),
        forward_m_s: Some(0.02),
        turn_rate_rad_s: Some(0.005),
        turn_scale: Some(0.0),
        ..OdometrySensorConfig::new(OdometryKind::Visual)
    };
    let by_log = SensorsConfig {
        odometry: vec![log],
        ..SensorsConfig::only_imu()
    };
    let seen = LocalFrameConfig {
        start,
        ..LocalFrameConfig::seen_by(PoseSensorConfig::motion_capture())
    };
    for (name, frame, sensors, limit) in [
        ("cameras", seen, None, 0.5),
        ("log", LocalFrameConfig::assigned(start), Some(by_log), 2.0),
    ] {
        let mut config = in_a_harbour(name, frame);
        config.sensors = sensors;
        let SailSource::Simulator { current, waves, .. } = &mut config.source else {
            panic!("expected simulator source");
        };
        *current = Some(CurrentConfig {
            to_north_m_s: 0.1,
            to_east_m_s: -0.2,
        });
        *waves = Some(WavesConfig {
            height_m: 0.1,
            period_s: 2.5,
            towards_deg: 90.0,
        });
        sail::check(&config).unwrap();
        assert_eq!(sail::warning(&config).unwrap().is_some(), name == "log");
        let summary = sail::run(&config).unwrap();
        assert_went_well(&summary);
        assert!(
            summary.position_error.size.largest < Length::new::<meter>(limit),
            "{name}: {summary}"
        );
        assert!(
            summary.position_error.standard_deviations.is_finite(),
            "{name}: {summary}"
        );

        let truth = truth(&config.output.folder.join("sail.mcap"));
        let far = truth.iter().map(|truth| {
            let [north, east, _] = place(truth);
            distance([north, east, 0.0], [18.0, 5.0, 0.0])
        });
        assert!(far.fold(f64::INFINITY, f64::min) < 2.0, "{name}");
        let [north, east, _] = place(truth.last().unwrap());
        assert!(
            distance([north, east, 0.0], [-12.0, 5.0, 0.0]) < 3.5,
            "{name}: {north} {east}"
        );
        for plot in ["track.svg", "speed-heading.svg"] {
            assert!(config.output.folder.join(plot).exists(), "{plot}");
        }
    }
}

/// The boat has only its IMU then, and stops its propellers within seconds. It stays armed for two minutes, in case the cameras see
/// it again.
#[test]
fn a_boat_stops_when_the_cameras_lose_it() {
    let frame = LocalFrameConfig {
        pose_outage: Some(OutageConfig {
            begin_s: 15.0,
            duration_s: 1000.0,
        }),
        ..LocalFrameConfig::seen_by(PoseSensorConfig::motion_capture())
    };
    let config = in_a_harbour("boat_blind", frame);
    let summary = sail::run(&config).unwrap();
    let (began, reason, ended) = failsafe(&summary);
    assert!(matches!(reason, Failsafe::NavigationLost(_)), "{reason}");
    assert!((16.0..20.0).contains(&began), "{summary}");
    assert!((115.0..125.0).contains(&(ended - began)), "{summary}");
    let mission = summary.mission.as_ref().unwrap();
    assert_eq!(mission.stages.last().unwrap().stage.mode, Mode::Descend, "{summary}");
}

fn refusal(result: Result<(), FlightError>) -> String {
    match result.unwrap_err() {
        FlightError::Setting { section, problem } => format!("{section}: {problem}"),
        error => panic!("{error}"),
    }
}

type Change = fn(&mut FlightConfig);

/// Each would wait for ever, or do something else than the config says.
#[test]
fn what_a_flight_in_a_room_cant_use_is_refused() {
    let seen = LocalFrameConfig::seen_by(PoseSensorConfig::flat_lidar());
    let good = in_a_room("refused", seen);
    fly::check(&good).unwrap();
    let cases: [(&str, Change); 14] = [
        ("[navigation.start]: north_m", |config| {
            config.local_frame.as_mut().unwrap().start.north_m = 6e6;
        }),
        ("[navigation.pose]: position_m", |config| {
            config.local_frame.as_mut().unwrap().pose.as_mut().unwrap().position_m = 0.0;
        }),
        ("[vehicle]: kind", |config| {
            config.vehicle = FlightVehicleConfig::of(VehicleKind::FixedWing);
        }),
        ("[mission]", |config| config.mission = None),
        ("[start_uncertainty]: mag_bias_ut", |config| {
            config.start_uncertainty.mag_bias_ut = Some(1.0);
        }),
        ("[[leg]]", |config| {
            config.leg.push(LegConfig::Line {
                north_m: 1.0,
                east_m: 0.0,
                height_m: 1.0,
                speed_m_s: 1.0,
            });
        }),
        ("[sensors]: gnss", |config| {
            config.sensors = Some(SensorsConfig {
                gnss: Some(GnssConfig::default()),
                ..SensorsConfig::indoors()
            });
        }),
        ("[sensors]: imu", |config| {
            let mut sensors = SensorsConfig::indoors();
            sensors.imu.push(sensors.imu[0]);
            config.sensors = Some(sensors);
        }),
        ("[source]: gnss_outage", |config| {
            let FlightSource::Simulator { gnss_outage, .. } = &mut config.source else {
                panic!("expected simulator source");
            };
            *gnss_outage = Some(OutageConfig {
                begin_s: 1.0,
                duration_s: 1.0,
            });
        }),
        ("[arming]: most_imu_noise", |config| {
            config.arming.most_imu_noise = Some(10.0);
        }),
        ("[estimator]: kind", |config| {
            config.estimator = EstimatorConfig::new(EstimatorKind::Ukf);
        }),
        ("[estimator]: name", |config| {
            config.estimator.name = Some("truth".to_owned());
        }),
        ("[estimator]: blocks", |config| {
            config.estimator.blocks.gyro_bias = Some(BiasBlock {
                role: BlockRole::Considered,
            });
        }),
        ("[source.wind]", |config| {
            let FlightSource::Simulator { wind, .. } = &mut config.source else {
                panic!("expected simulator source");
            };
            *wind = WindConfig::Steady {
                to_north_m_s: 40.0,
                to_east_m_s: 0.0,
            };
        }),
    ];
    for (expected, change) in cases {
        let mut config = good.clone();
        change(&mut config);
        let refused = refusal(fly::check(&config));
        assert!(refused.starts_with(expected), "{expected}: {refused}");
    }
    // One with its own height is good without the other sensors, and a barometer is one.
    let mut config = good.clone();
    config.local_frame = Some(LocalFrameConfig::seen_by(PoseSensorConfig::tags()));
    config.sensors = Some(SensorsConfig::only_imu());
    fly::check(&config).unwrap();
    config = good;
    config.sensors = Some(SensorsConfig {
        baro: Some(BaroConfig::default()),
        ..SensorsConfig::only_imu()
    });
    fly::check(&config).unwrap();
}

/// Its navigation is lost after a while, and then it stops its propellers.
#[test]
fn a_boat_with_only_an_imu_is_warned_and_sets_out() {
    let config = in_a_harbour("only_imu", LocalFrameConfig::assigned(LocalStartConfig::default()));
    let warning = sail::warning(&config).unwrap().unwrap();
    assert!(warning.contains("[navigation.pose]"), "{warning}");
    let summary = sail::run(&config).unwrap();
    assert_ne!(summary.mission.unwrap().failsafes, []);
}

#[test]
fn a_boat_in_a_harbour_doesnt_measure_the_noise_of_its_imu_either() {
    let mut config = in_a_harbour("noise", LocalFrameConfig::seen_by(PoseSensorConfig::motion_capture()));
    config.arming.most_imu_noise = Some(1.0);
    let refused = refusal(sail::check(&config));
    assert!(refused.starts_with("[arming]: most_imu_noise"), "{refused}");
}

/// It moves in the plane, and its navigation has no bias of an accelerometer or a barometer.
#[test]
fn a_boat_in_a_harbour_isnt_told_of_biases_that_it_doesnt_estimate() {
    let mut config = in_a_harbour("biases", LocalFrameConfig::seen_by(PoseSensorConfig::motion_capture()));
    config.start_uncertainty.baro_bias_m = Some(1.0);
    let refused = refusal(sail::check(&config));
    assert!(refused.starts_with("[start_uncertainty]: baro_bias_m"), "{refused}");
}

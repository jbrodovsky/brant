//! The demo: one mission file, flown by both vehicles from the ground to the ground, within the limits of the design.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs;
use std::panic::{self, AssertUnwindSafe};
use std::path::{Path, PathBuf};
use std::thread;

use brant_cli::config::{
    ArmingConfig, ControllerConfig, Date, EstimatorConfig, EstimatorKind, FailsafeConfig, FlightConfig, FlightSource,
    FlightVehicleConfig, GuidanceConfig, ImuKey, LateMeasurements, MissionSource, OutageConfig, Output, RouteConfig,
    Scheme, SensorsConfig, StartConfig, VehicleKind, WindConfig,
};
use brant_cli::fly::{self, BadEnd, FlightError, FlightPart, FlightSummary, StageSummary};
use brant_cli::imu_noise;
use brant_cli::plan::plan_mission;
use brant_flight::{ControlFault, Manoeuvre, Mode, Place};
use strapdown::uom::si::f64::{Length, Velocity};
use strapdown::uom::si::{angle, length, velocity};
use strapdown::{Geodetic, Micros, SensorSample, TangentPlane};
use strapdown_cli::config::{ReplayConfig, Source};
use strapdown_cli::log::{LogItem, LogReader};
use strapdown_cli::replay;

const VEHICLES: [VehicleKind; 2] = [VehicleKind::Multirotor, VehicleKind::FixedWing];

/// A new empty folder for the output of one test.
fn folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("demo").join(name);
    if folder.exists() {
        fs::remove_dir_all(&folder).unwrap();
    }
    fs::create_dir_all(&folder).unwrap();
    folder
}

fn demo_folder() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/demo")
}

/// The demo of the vehicle, but into a folder of the test. Tests run in the folder of the crate, so the path of the
/// mission is another one too.
fn demo(vehicle: VehicleKind, output: &Path) -> FlightConfig {
    let name = match vehicle {
        VehicleKind::Multirotor => "multirotor.toml",
        VehicleKind::FixedWing => "fixed-wing.toml",
    };
    let mut config = FlightConfig::read(&demo_folder().join(name)).unwrap();
    let mission = config.mission.as_mut().unwrap();
    assert_eq!(mission.file, Path::new("examples/demo/mission.toml"));
    mission.file = demo_folder().join("mission.toml");
    config.output.folder = output.to_owned();
    config
}

fn read_log(path: &Path) -> Vec<LogItem> {
    LogReader::open(path)
        .unwrap()
        .map(|record| record.unwrap().item)
        .collect()
}

/// The limits of the design for the mission.
struct Limits {
    /// In metres RMS.
    cross_track: f64,
    /// From the place or the circle, in metres.
    loiter: f64,
    /// In metres.
    along: f64,
    across: f64,
    /// In m/s.
    sink_rate: f64,
}

const fn limits(vehicle: VehicleKind) -> Limits {
    match vehicle {
        VehicleKind::Multirotor => Limits {
            cross_track: 2.0,
            loiter: 3.0,
            along: 3.0,
            across: 3.0,
            sink_rate: 1.0,
        },
        VehicleKind::FixedWing => Limits {
            cross_track: 3.0,
            loiter: 5.0,
            along: 60.0,
            across: 10.0,
            sink_rate: 1.5,
        },
    }
}

fn meters(number: f64) -> Length {
    Length::new::<length::meter>(number)
}

/// Checks everything that the design asks of the mission.
fn check(vehicle: VehicleKind, summary: &FlightSummary) {
    let limits = limits(vehicle);
    let mission = summary.mission.as_ref().unwrap();
    assert!(mission.failsafes.is_empty(), "{summary}");
    assert!(summary.failures.is_empty(), "{summary}");

    let items: Vec<_> = mission
        .stages
        .iter()
        .map(|part| (part.stage.mode, part.stage.item))
        .collect();
    let expected = [
        (Mode::TakeOff, 1), // It waits,
        (Mode::TakeOff, 1), // and takes off.
        (Mode::Mission, 2),
        (Mode::Mission, 3),
        (Mode::Return, 2),
        (Mode::Land, 1),
    ];
    assert_eq!(items, expected, "{summary}");

    for StageSummary { stage, distance, .. } in &mission.stages {
        // The aircraft reaches the waypoint 2 s after its outage, and until then it is on its way back to the line.
        if vehicle == VehicleKind::FixedWing && (stage.mode, stage.item) == (Mode::Mission, 2) {
            continue;
        }
        match (stage.manoeuvre, distance) {
            (Manoeuvre::Line { .. }, Some(distance)) => {
                assert!(distance.rms < meters(limits.cross_track), "{summary}");
            }
            (Manoeuvre::Loiter { .. }, distance) => {
                assert!(distance.unwrap().largest < meters(limits.loiter), "{summary}");
            }
            _ => {}
        }
    }
    let [.., there, loiter, back, _] = &mission.stages[..] else {
        panic!("{summary}");
    };
    assert!(back.distance.is_some(), "{summary}");
    assert!(loiter.end.since(there.end).unwrap() >= Micros(60_000_000), "{summary}");

    let touchdown = mission.touchdown.unwrap();
    assert!(touchdown.along.unwrap().abs() < meters(limits.along), "{summary}");
    assert!(touchdown.across.unwrap().abs() < meters(limits.across), "{summary}");
    let most = Velocity::new::<velocity::meter_per_second>(limits.sink_rate);
    assert!(touchdown.sink_rate < most, "{summary}");
    if vehicle == VehicleKind::FixedWing {
        assert!(touchdown.bank.get::<angle::degree>().abs() < 10.0, "{summary}");
    }
}

/// The outage must be over before the vehicle is at the waypoint, and begin when it is on its way.
fn check_outage(summary: &FlightSummary) {
    let outage = summary.outage.unwrap();
    let stages = &summary.mission.as_ref().unwrap().stages;
    let [_, take_off, way_there, ..] = stages.as_slice() else {
        panic!("{summary}");
    };
    assert!(outage.begin > take_off.end, "{summary}");
    assert!(outage.end < way_there.end, "{summary}");
    assert_eq!(outage.end.since(outage.begin), Some(Micros(30_000_000)));
    assert!(outage.standard_deviations < 3.0, "{summary}");
    // Without fixes the position gets worse, or nothing was withheld.
    assert!(outage.position_error > meters(5.0), "{summary}");
}

#[test]
fn both_vehicles_fly_the_demo_within_the_limits() {
    for vehicle in VEHICLES {
        let folder = folder(&format!("{vehicle:?}"));
        let config = demo(vehicle, &folder);
        assert_eq!(fly::warning(&config).unwrap(), None);
        let summary = fly::run(&config).unwrap();
        println!("{summary}\n");
        check(vehicle, &summary);
        check_outage(&summary);

        for plot in ["track.svg", "height-airspeed.svg"] {
            assert!(fs::read_to_string(folder.join(plot)).unwrap().starts_with("<svg"));
        }
        let outage = summary.outage.unwrap();
        let mut fixes = 0;
        for item in read_log(&folder.join("flight.mcap")) {
            if let LogItem::Event(event) = item
                && matches!(event.sample, SensorSample::Gnss(_))
            {
                fixes += 1;
                assert!(!(outage.begin..outage.end).contains(&event.measured_at));
            }
        }
        assert!(fixes > 100);
    }
}

/// The same kind of mission as the demo's, with a forbidden area between the start and the waypoint, and a way round it from
/// the planner. The waypoint of the demo is too close for that: an aircraft needs about a kilometre of room to land.
#[test]
fn both_vehicles_fly_a_planned_mission_round_a_forbidden_area() {
    for vehicle in VEHICLES {
        let folder = folder(&format!("planned_{vehicle:?}"));
        let mut config = demo(vehicle, &folder);
        let mut route = RouteConfig::read(&demo_folder().join("../route.toml")).unwrap();
        route.vehicle.kind = vehicle;
        let FlightSource::Simulator { start, .. } = &config.source else {
            panic!("expected simulator source");
        };
        assert_eq!(route.start.height_above_ellipsoid_m, start.unwrap().height_m);
        let planned = plan_mission(&route).unwrap();
        let path = folder.join("mission.toml");
        fs::write(&path, planned.to_string()).unwrap();
        config.mission = Some(MissionSource { file: path });

        let summary = fly::run(&config).unwrap();
        println!("{summary}\n");
        let mission = summary.mission.as_ref().unwrap();
        assert!(mission.failsafes.is_empty() && mission.touchdown.is_some(), "{summary}");
        let forbidden = planned.geofences().unwrap()[0];
        let track = true_track(&folder.join("flight.mcap"));
        assert!(track.len() > 1_000);
        assert!(track.iter().all(|place| forbidden.allows(*place)));
    }
}

/// Where the vehicle truly was at each moment, from where it stood.
fn true_track(log: &Path) -> Vec<Place> {
    let truths = read_log(log).into_iter().filter_map(|item| match item {
        LogItem::Truth(truth) => Some(truth.state.position),
        _ => None,
    });
    let positions: Vec<_> = truths.collect();
    let plane = TangentPlane::new(Geodetic::from_ecef(&positions[0]).unwrap());
    let place = |position| {
        let local = plane.to_local(position).get::<length::meter>();
        Place {
            north: meters(local.x),
            east: meters(local.y),
        }
    };
    positions.iter().map(place).collect()
}

/// In the demo, the aircraft has no GNSS for nearly the whole way to the waypoint. So this shows that it follows the line.
#[test]
fn the_aircraft_reaches_its_line_on_the_way_there_too() {
    let mut config = demo(VehicleKind::FixedWing, &folder("no_outage"));
    let FlightSource::Simulator { gnss_outage, .. } = &mut config.source else {
        panic!("expected simulator source");
    };
    *gnss_outage = None;
    let summary = fly::run(&config).unwrap();
    check(VehicleKind::FixedWing, &summary);
    assert_eq!(summary.outage, None);
    assert!(
        summary.mission.as_ref().unwrap().stages[2].distance.is_some(),
        "{summary}"
    );
}

type Parts = (VehicleKind, EstimatorKind, GuidanceConfig, ControllerConfig);

fn combinations() -> Vec<Parts> {
    let laws = [
        GuidanceConfig::VectorField {
            approach_angle_deg: None,
            gain_per_m: None,
        },
        GuidanceConfig::LineOfSight { lookahead_m: None },
        GuidanceConfig::IntegralLineOfSight {
            lookahead_m: None,
            integral_gain_m_s: None,
        },
        GuidanceConfig::PurePursuit { lookahead_m: None },
    ];
    let mut combinations = Vec::new();
    for vehicle in VEHICLES {
        for estimator in [EstimatorKind::Ekf, EstimatorKind::Ukf] {
            for law in laws {
                for controller in [ControllerConfig::GEOMETRIC, ControllerConfig::PID] {
                    combinations.push((vehicle, estimator, law, controller));
                }
            }
        }
    }
    combinations
}

/// Flies `parts`, and says what is wrong with the flight.
fn fly_combination(parts: &Parts, folder: &Path) -> Option<String> {
    let (vehicle, estimator, guidance, controller) = *parts;
    let mut config = demo(vehicle, folder);
    config.estimator.kind = estimator;
    config.guidance = guidance;
    config.controller = controller;
    config.output.solution_interval_s = 10.0;
    let flight = panic::catch_unwind(AssertUnwindSafe(|| {
        let summary = fly::run(&config).unwrap();
        check(vehicle, &summary);
        check_outage(&summary);
    }));
    fs::remove_dir_all(folder).unwrap();
    flight.err().map(|_| format!("{parts:?}"))
}

/// What is wrong with the flights of all `parts`, each into a folder of its own whose name begins with `name`. Four at most fly
/// at once.
fn problems_of<P: Sync>(parts: &[P], name: &str, fly: impl Fn(&P, &Path) -> Option<String> + Sync) -> Vec<String> {
    let threads = thread::available_parallelism().map_or(1, |threads| threads.get().min(4));
    let fly = &fly;
    thread::scope(|scope| {
        // Every worker is started before the first is waited for.
        let mut workers = Vec::new();
        for first in 0..threads {
            let mine = parts.iter().enumerate().skip(first).step_by(threads);
            let fly = move |(number, parts)| fly(parts, &folder(&format!("{name}_{number}")));
            workers.push(scope.spawn(move || mine.filter_map(fly).collect::<Vec<_>>()));
        }
        workers.into_iter().flat_map(|worker| worker.join().unwrap()).collect()
    })
}

#[test]
fn all_32_combinations_fly_the_demo_within_the_limits() {
    let combinations = combinations();
    assert_eq!(combinations.len(), 32);
    let failed = problems_of(&combinations, "combination", fly_combination);
    assert!(failed.is_empty(), "{failed:#?}");
}

type Architecture = (VehicleKind, EstimatorKind, Scheme, u8);

/// Flies the demo with this estimator and so many GNSS receivers, and says what is wrong with the flight.
fn fly_architecture(architecture: Architecture, folder: &Path) -> Option<String> {
    let (vehicle, kind, scheme, receivers) = architecture;
    let mut config = demo(vehicle, folder);
    config.estimator.kind = kind;
    config.estimator.scheme = scheme;
    if scheme == Scheme::Cascaded {
        config.estimator.late_measurements = LateMeasurements::Unused;
    }
    let mut sensors = config.sensors_on_board();
    sensors.gnss.as_mut().unwrap().receivers = receivers;
    config.sensors = Some(sensors);
    config.output.solution_interval_s = 10.0;
    let flight = panic::catch_unwind(AssertUnwindSafe(|| {
        let summary = fly::run(&config).unwrap();
        check(vehicle, &summary);
        check_outage(&summary);
    }));
    fs::remove_dir_all(folder).unwrap();
    flight.err().map(|_| format!("{architecture:?}"))
}

/// Those that the flights above don't have.
#[test]
fn each_architecture_flies_the_demo_within_the_limits() {
    let mut architectures = Vec::new();
    for vehicle in VEHICLES {
        architectures.extend([
            (vehicle, EstimatorKind::FullStateEkf, Scheme::Single, 1),
            (vehicle, EstimatorKind::Ekf, Scheme::Single, 3),
            (vehicle, EstimatorKind::Ekf, Scheme::Federated, 3),
            (vehicle, EstimatorKind::Ukf, Scheme::Federated, 3),
            (vehicle, EstimatorKind::FullStateEkf, Scheme::Federated, 3),
            (vehicle, EstimatorKind::Ekf, Scheme::Cascaded, 2),
            (vehicle, EstimatorKind::Ekf, Scheme::Cascaded, 3),
        ]);
    }
    let failed = problems_of(&architectures, "architecture", |architecture, folder| {
        fly_architecture(*architecture, folder)
    });
    assert!(failed.is_empty(), "{failed:#?}");
}

/// The demo of the multirotor, made in code.
fn in_code(output: &Path) -> FlightConfig {
    FlightConfig {
        route: None,
        source: FlightSource::Simulator {
            seed: 1,
            date: Some(Date {
                year: 2026,
                month: 6,
                day: 21,
            }),
            start: Some(StartConfig {
                latitude_deg: 45.0,
                longitude_deg: 10.0,
                height_m: 250.0,
                course_deg: 0.0,
                speed_m_s: None,
            }),
            surroundings: None,
            wind: WindConfig::Steady {
                to_north_m_s: -5.0,
                to_east_m_s: 3.75,
            },
            mag_outage: None,
            imu_failure: Vec::new(),
            gnss_drift: None,
            gnss_outage: Some(OutageConfig {
                begin_s: 100.0,
                duration_s: 30.0,
            }),
        },
        sensors: None,
        vehicle: FlightVehicleConfig::of(VehicleKind::Multirotor),
        estimator: EstimatorConfig {
            accel_noise_m_s2_per_sqrt_hz: Some(8.6e-3),
            gyro_noise_rad_s_per_sqrt_hz: Some(1.2e-3),
            accel_bias_walk_m_s2_per_sqrt_s: Some(1e-4),
            gyro_bias_walk_rad_s_per_sqrt_s: Some(1e-6),
            gnss_lasting_error_ned_m: Some([0.0; 3]),
            gnss_lever_arm_m: [0.0, 0.0, -0.1],
            baro: true,
            baro_bias_walk_m_per_sqrt_h: Some(12.0),
            mag: true,
            late_measurements: LateMeasurements::Rollback,
            ..EstimatorConfig::new(EstimatorKind::Ekf)
        },
        for_every_imu: vec![
            ImuKey::AccelNoise,
            ImuKey::GyroNoise,
            ImuKey::AccelBiasWalk,
            ImuKey::GyroBiasWalk,
        ],
        guidance: GuidanceConfig::VectorField {
            approach_angle_deg: None,
            gain_per_m: None,
        },
        controller: ControllerConfig::GEOMETRIC,
        leg: Vec::new(),
        mission: Some(MissionSource {
            file: demo_folder().join("mission.toml"),
        }),
        mavlink: None,
        arming: ArmingConfig::default(),
        failsafe: FailsafeConfig::default(),
        start_uncertainty: brant_cli::config::StartUncertaintyConfig::default(),
        local_frame: None,
        signals: None,
        output: Output::new(output.to_owned()),
    }
}

/// Also, a replay of the flight's log with the same estimator gives the same solutions and reports.
#[test]
fn code_and_file_give_the_same_bytes_and_so_does_a_replay() {
    let folder = folder("same");
    let (from_file, from_code) = (folder.join("file"), folder.join("code"));
    let config = demo(VehicleKind::Multirotor, &from_file);
    assert_eq!(config, in_code(&from_file));
    let summary = fly::run(&config).unwrap();
    assert_eq!(fly::run(&in_code(&from_code)).unwrap(), summary);
    for name in ["flight.mcap", "track.svg", "height-airspeed.svg"] {
        // Not with `assert_eq!`, which would print megabytes.
        let same = fs::read(from_file.join(name)).unwrap() == fs::read(from_code.join(name)).unwrap();
        assert!(same, "{name} differs");
    }

    assert_replays_alike(&config, config.estimator.clone());
}

/// A replay of the log of the flight of this `config` with the `estimator` gives the same solutions and reports.
fn assert_replays_alike(config: &FlightConfig, estimator: EstimatorConfig) {
    let folder = &config.output.folder;
    let flown = folder.join("flight.mcap");
    let FlightSource::Simulator { date, .. } = config.source else {
        panic!("expected simulator source");
    };
    replay::run(&ReplayConfig {
        parts: None,
        withhold: None,
        corrupt: None,
        source: Source::Recording {
            path: flown.clone(),
            date,
            align: false,
        },
        estimator: vec![estimator],
        output: Output::new(folder.join("replay")),
    })
    .unwrap();
    let navigation = |log: &Path| {
        let mut items = read_log(log);
        items.retain(|item| matches!(item, LogItem::Solution { .. } | LogItem::Report { .. }));
        // At the end of a flight, the reports that the estimator held back come before its last solution, and in a replay
        // after that. So each kind is compared by itself.
        items.sort_by_key(|item| matches!(item, LogItem::Report { .. }));
        items
    };
    let (flown, replayed) = (navigation(&flown), navigation(&folder.join("replay/replay.mcap")));
    assert!(flown.len() > 1_000);
    assert_eq!(flown.len(), replayed.len());
    for (one, other) in flown.iter().zip(&replayed) {
        // `Debug` prints every bit of an `f64`.
        assert_eq!(format!("{one:?}"), format!("{other:?}"));
    }
}

fn refused(change: impl FnOnce(&mut FlightConfig), parts: &[&str]) {
    let folder = folder("refused").join("out");
    let mut config = demo(VehicleKind::Multirotor, &folder);
    change(&mut config);
    let message = fly::run(&config).unwrap_err().to_string();
    println!("{message}\n");
    for part in parts {
        assert!(message.contains(part), "no {part} in: {message}");
    }
    assert!(!folder.exists());
}

/// A bad receiver is off by several metres for minutes on end. An estimator that says so keeps the vehicle on the ground,
/// unless the config allows for it.
#[test]
fn an_estimator_that_states_a_lasting_error_takes_off_if_the_config_allows_for_it() {
    let mut config = demo(VehicleKind::Multirotor, &folder("lasting_error"));
    let FlightSource::Simulator { gnss_outage, .. } = &mut config.source else {
        panic!("expected simulator source");
    };
    *gnss_outage = None;
    config.estimator.gnss_lasting_error_ned_m = Some([3.5, 3.5, 5.25]);
    let message = fly::run(&config).unwrap_err().to_string();
    for part in ["gave up its take-off", "position", "height", "[arming]"] {
        assert!(message.contains(part), "no {part} in: {message}");
    }
    config.arming = ArmingConfig {
        position_m: Some(6.0),
        height_m: Some(7.0),
        ..ArmingConfig::default()
    };
    let summary = fly::run(&config).unwrap();
    assert!(summary.mission.unwrap().touchdown.is_some());
}

#[test]
fn what_cannot_be_flown_is_refused_before_anything_is_written() {
    refused(
        |config| {
            config.leg.push(brant_cli::config::LegConfig::Line {
                north_m: 10.0,
                east_m: 0.0,
                height_m: 250.0,
                speed_m_s: 1.0,
            });
        },
        &["[mission]", "[[leg]]"],
    );
    let nowhere = |config: &mut FlightConfig| config.mission.as_mut().unwrap().file = PathBuf::from("no.toml");
    refused(nowhere, &["no.toml"]);
    refused(|config| config.arming.height_m = Some(0.0), &["[arming]", "height_m"]);
    refused(
        |config| config.arming.most_imu_noise = Some(0.5),
        &["[arming]", "most_imu_noise"],
    );
    refused(
        |config| config.arming.most_imu_noise = Some(f64::NAN),
        &["[arming]", "most_imu_noise"],
    );
    let legs = |config: &mut FlightConfig| {
        config.mission = None;
        config.arming.height_m = Some(7.0);
    };
    refused(legs, &["[arming]", "legs"]);
    refused(
        |config| {
            let FlightSource::Simulator { start, .. } = &mut config.source else {
                panic!("expected simulator source");
            };
            start.as_mut().unwrap().speed_m_s = Some(5.0);
        },
        &["speed_m_s", "at rest"],
    );
    let outage = |begin_s, duration_s| {
        move |config: &mut FlightConfig| {
            let FlightSource::Simulator { gnss_outage, .. } = &mut config.source else {
                panic!("expected simulator source");
            };
            *gnss_outage = Some(OutageConfig { begin_s, duration_s });
        }
    };
    refused(outage(-1.0, 30.0), &["[source]", "gnss_outage.begin_s"]);
    refused(outage(1.0, 0.0), &["[source]", "gnss_outage.duration_s"]);
    refused(outage(1.0, f64::NAN), &["[source]", "gnss_outage.duration_s"]);
    let without_mag = |config: &mut FlightConfig| {
        let FlightSource::Simulator { mag_outage, .. } = &mut config.source else {
            panic!("expected simulator source");
        };
        *mag_outage = Some(OutageConfig {
            begin_s: 1.0,
            duration_s: 0.0,
        });
    };
    refused(without_mag, &["[source]", "mag_outage.duration_s"]);
}

#[test]
fn an_item_or_a_fence_that_cannot_be_is_named() {
    let folder = folder("bad_mission");
    let good = fs::read_to_string(demo_folder().join("mission.toml")).unwrap();
    for (from, to, parts) in [
        ("height_m = 60", "height_m = -60", ["mission.toml", "item 1"]),
        ("[[-1500, -1500], ", "[", ["mission.toml", "[[fence]]"]),
        (
            "[[fence]]",
            "[heights]\nfloor_m = 90\nceiling_m = 80\n[[fence]]",
            ["mission.toml", "[heights]"],
        ),
    ] {
        let path = folder.join("mission.toml");
        let bad = good.replacen(from, to, 1);
        assert_ne!(good, bad);
        // Two corners are no area.
        fs::write(&path, bad.replace("[2500, 1500], ", "")).unwrap();
        let mut config = demo(VehicleKind::Multirotor, &folder.join("out"));
        config.mission = Some(MissionSource { file: path });
        let message = fly::run(&config).unwrap_err().to_string();
        for part in parts {
            assert!(message.contains(part), "no {part} in: {message}");
        }
    }
}

/// How a flight ends that never gets off the ground.
#[test]
fn a_vehicle_that_never_gets_ready_says_why() {
    let folder = folder("not_ready");
    let mut config = demo(VehicleKind::FixedWing, &folder);
    let FlightSource::Simulator { gnss_outage, .. } = &mut config.source else {
        panic!("expected simulator source");
    };
    *gnss_outage = Some(OutageConfig {
        begin_s: 0.0,
        duration_s: 1e4,
    });
    let error = fly::run(&config).unwrap_err();
    let message = error.to_string();
    for part in ["on the ground", "GNSS", "failed-flight.mcap"] {
        assert!(message.contains(part), "no {part} in: {message}");
    }
    let FlightError::EndedBadly {
        part: FlightPart::OnTheGround,
        cause: BadEnd::NotReady { reasons: Some(_) },
        summary,
        ..
    } = error
    else {
        panic!("{message}");
    };
    assert_eq!(summary.duration, Micros(0));
    assert_eq!(summary.mission.unwrap().stages, []);
}

/// The demo with an IMU that has `times` the noise that `[estimator]` states.
fn with_noisy_imu(times: f64, name: &str) -> FlightConfig {
    let mut config = demo(VehicleKind::Multirotor, &folder(name));
    let mut sensors = config.sensors_on_board();
    sensors.imu[0].noise_scale *= times;
    config.sensors = Some(sensors);
    config
}

#[test]
fn a_vehicle_with_an_imu_that_is_noisier_than_stated_flies_with_a_warning() {
    let summary = fly::run(&with_noisy_imu(4.0, "noisy_imu")).unwrap();
    let excess = summary.noisy_imu.unwrap().excess;
    for times in [excess.accel, excess.gyro] {
        assert!((times / 4.0 - 1.0).abs() < 0.15, "{summary}");
    }
    let mission = summary.mission.as_ref().unwrap();
    assert!(mission.touchdown.is_some(), "{summary}");
    // The estimator knows how wrong it is, which it can't with the stated noise.
    assert!(summary.attitude_error.standard_deviations < 1.5, "{summary}");
    let text = summary.to_string();
    assert!(text.contains("Warning: IMU 0 is noisier than stated"), "{text}");
}

/// The log has the noise that the estimator was told, and the estimator of a replay is told the same.
#[test]
fn a_flight_with_a_noisier_imu_replays_alike() {
    let config = with_noisy_imu(4.0, "noisy_imu_again");
    fly::run(&config).unwrap();
    let log = config.output.folder.join("flight.mcap");
    let stated = config.estimator.ins_config().unwrap().noise;

    let logged = imu_noise::in_log(&log).unwrap().imus;
    let [noise] = logged.as_slice() else {
        panic!("{logged:?}");
    };
    assert!(noise.is_measured);
    let times = noise.gyro_noise_rad_s_per_sqrt_hz / stated.gyro.si();
    assert!((times / 4.0 - 1.0).abs() < 0.15, "{times}");

    let mut filters = [config.estimator.clone()];
    assert_eq!(imu_noise::told(&log, &mut filters).unwrap(), Some(*noise));
    let [told] = filters;
    assert_ne!(told, config.estimator);
    assert_replays_alike(&config, told);
}

#[test]
fn an_imu_that_is_noisier_than_allowed_stays_on_the_ground_and_is_named_as_the_reason() {
    let much_too_noisy = with_noisy_imu(8.0, "much_too_noisy_imu");
    let mut strict = with_noisy_imu(4.0, "strict_about_noise");
    strict.arming.most_imu_noise = Some(1.0);
    for config in [much_too_noisy, strict] {
        let message = fly::run(&config).unwrap_err().to_string();
        for part in [
            "the IMU is too noisy",
            "`accel_noise_m_s2_per_sqrt_hz`",
            "`most_imu_noise`",
        ] {
            assert!(message.contains(part), "no {part} in: {message}");
        }
    }
}

/// By chance, about half of all good IMUs seem to be a little noisier than they are.
#[test]
fn an_imu_that_is_as_good_as_stated_takes_off_however_strict_the_limit_is() {
    for seed in 0..3 {
        let mut config = with_noisy_imu(1.0, "as_good_as_stated");
        config.arming.most_imu_noise = Some(1.0);
        let FlightSource::Simulator { seed: config_seed, .. } = &mut config.source else {
            panic!("expected simulator source");
        };
        *config_seed = seed;
        let summary = fly::run(&config).unwrap();
        assert_eq!(summary.noisy_imu, None);
        assert!(summary.mission.unwrap().touchdown.is_some());
    }
}

/// On its launcher, an aircraft doesn't believe its airspeed, and in still air it feels the launch before it is fast enough
/// for that. This is no failure. A sensor that gives nothing in the air, either, has failed since the vehicle was armed.
#[test]
fn only_an_airspeed_that_stays_bad_in_the_air_is_a_failure() {
    let mut config = demo(VehicleKind::FixedWing, &folder("still-air"));
    let FlightSource::Simulator { wind, .. } = &mut config.source else {
        panic!("expected simulator source");
    };
    *wind = WindConfig::None {};
    let summary = fly::run(&config).unwrap();
    assert!(summary.failures.is_empty(), "{summary}");

    config.sensors = Some(SensorsConfig {
        airspeed: None,
        ..config.sensors_on_board()
    });
    let summary = fly::run(&config).unwrap();
    let [failure] = &summary.failures[..] else {
        panic!("{summary}");
    };
    assert_eq!((failure.part, failure.times), ("airspeed", 1));
    assert_eq!(failure.fault, ControlFault::AirspeedMissing);
    assert!(failure.first < Micros(15_000_000), "{summary}");
}

/// Nothing in the summary would show it otherwise, because the vehicle bounces and flies on.
#[test]
fn a_flight_into_the_ground_ends_there() {
    let folder = folder("into_the_ground");
    let mission = fs::read_to_string(demo_folder().join("mission.toml")).unwrap();
    let path = folder.join("mission.toml");
    let low = mission.replacen("height_m = 100", "height_m = 0.05", 1);
    assert_ne!(mission, low);
    fs::write(&path, low).unwrap();
    let mut config = demo(VehicleKind::Multirotor, &folder);
    config.mission = Some(MissionSource { file: path });
    let error = fly::run(&config).unwrap_err();
    assert!(error.to_string().contains("hit the ground at"), "{error}");
    let FlightError::EndedBadly { part, .. } = error else {
        panic!("{error}");
    };
    assert!(matches!(part, FlightPart::Item(2 | 3)), "{part:?}");
}

//! When a vehicle can be armed, and all that keeps it from that.

use brant_flight::orientate::vehicle::path::LineOfSight;
use brant_flight::{
    Commander, CommanderConfig, CommanderStatus, ControlFault, Fences, Geofence, LocalAlignment, LocalAlignmentConfig,
    LocalPose, LostLimits, Mission, MissionItem, NavigationFrame, Obstacle, OutsideLimits, PathFollower, Place,
    PositionSource, Refusal, Request, lost_limits,
};
use strapdown::nalgebra::Vector3;
use strapdown::uom::si::f64::Angle;
use strapdown::uom::si::{angle, length, velocity};
use strapdown::{
    Alignment, AlignmentConfig, Covariance, Doubt, Estimator, HeadingOrigin, HealthLimits, MeasurementReport, Micros,
    NavError, NavSolution, PositionFix, PositionOrigin, SensorEvent, SensorSample, SourceId, StartState, StatedHeading,
    StatedPosition, Vec3,
};

use crate::bench::{
    Belief, Bench, HEADING, MakeEstimator, NoTorque, after, alignment, armed, biases, config, demo_mission,
    demo_mission_with_radius, disarmed, ins_config, is_disarmed, meters, place, waypoint,
};
use crate::stand_in::{StandIn, Word};

const NO_FIX: &str = "nothing from GNSS in the last 5 s";
const NO_MISSION: &str = "there is no mission";
const TOO_TIGHT: &str = "item 3 of the mission can't be flown: path: the circle is too tight";
const TOO_STEEP: &str = "the way back from item 2 of the mission can't be flown: path: the line is too steep";

/// Up to a height at which the way back goes down too steeply.
fn high_mission() -> Mission {
    let items = [
        MissionItem::TakeOff { height: meters(60.0) },
        waypoint(800.0, 300.0, 200.0),
        MissionItem::Land,
    ];
    Mission::new(&items).unwrap()
}

#[test]
fn it_says_all_that_keeps_it_from_arming() {
    let tight = demo_mission_with_radius(50.0);
    let cases = [
        (true, Some(demo_mission()), vec![]),
        (false, Some(demo_mission()), vec![NO_FIX]),
        (true, None, vec![NO_MISSION]),
        (true, Some(tight), vec![TOO_TIGHT]),
        (true, Some(high_mission()), vec![TOO_STEEP]),
        (false, None, vec![NO_FIX, NO_MISSION]),
        (false, Some(tight), vec![NO_FIX, TOO_TIGHT]),
    ];
    for (has_gnss, mission, expected) in cases {
        let mut bench = Bench::new();
        if !has_gnss {
            bench.without_gnss = Micros(0)..Micros(u64::MAX);
        }
        if let Some(mission) = mission {
            bench.commander.load(mission).unwrap();
        }
        let ready = disarmed(&bench.go_on(20.0).status).ready;
        let reasons = ready.err().map_or(Vec::new(), |not_ready| {
            not_ready.reasons().map(|reason| reason.to_string()).collect()
        });
        assert_eq!(reasons, expected);

        // The answer to a request is the same.
        let answer = bench.commander.request(Request::Arm);
        assert_eq!(answer, ready.map_err(Refusal::NotReady));
        if let Err(refusal) = answer {
            let message = format!("the vehicle isn't ready: {}", expected.join("; "));
            assert_eq!(refusal.to_string(), message);
            disarmed(&bench.step().status);
        }
    }
}

#[test]
fn before_the_first_event_it_is_not_ready() {
    let mut bench = Bench::new();
    let refusal = bench.commander.request(Request::Arm).unwrap_err();
    assert!(refusal.to_string().ends_with(NO_MISSION), "{refusal}");
}

#[test]
fn on_the_ground_it_knows_where_it_would_start_from() {
    let mut bench = Bench::new();
    assert_eq!(bench.commander.start_state(), None);
    bench.go_on(20.0);
    let start = bench.commander.start_state().unwrap();
    assert!((start.position - place().to_ecef()).norm() < meters(0.01));

    // In the air, the estimator knows better.
    let mut bench = Bench::ready();
    assert!(bench.commander.start_state().is_some());
    bench.commander.request(Request::Arm).unwrap();
    bench.step();
    assert!(bench.commander.estimator().is_some());
    assert_eq!(bench.commander.start_state(), None);
}

#[test]
fn a_new_mission_replaces_the_old_one_also_if_it_cannot_be_flown() {
    let mut bench = Bench::ready();
    bench.commander.load(demo_mission_with_radius(50.0)).unwrap();
    assert!(disarmed(&bench.step().status).ready.is_err());
}

/// An event that the alignment refuses shows, and the vehicle can't be armed for a while.
#[test]
fn a_refused_event_shows_while_it_is_disarmed() {
    let mut bench = Bench::ready();
    bench.time = after(bench.time, Micros(1_000));
    let status = bench.step().status;
    let disarmed = disarmed(&status);
    assert!(
        matches!(disarmed.event, Some(NavError::TimeMismatch { .. })),
        "{disarmed:?}"
    );
    assert!(disarmed.ready.is_err());
}

#[test]
fn without_an_estimator_it_stays_disarmed() {
    let error = NavError::Invalid { what: "start" };
    let make_estimator: MakeEstimator = Box::new(move |_| Err(error));
    let follower = PathFollower::new(LineOfSight::new(20.0).unwrap());
    let vehicle = StandIn::default();
    let mut bench = Bench::new();
    bench.commander = Commander::new(alignment(), make_estimator, follower, NoTorque, vehicle, config()).unwrap();
    bench.commander.load(demo_mission()).unwrap();
    bench.get_ready();
    let refusal = bench.commander.request(Request::Arm).unwrap_err();
    assert_eq!(refusal, Refusal::Fault(error.into()));
    assert_eq!(
        refusal.to_string(),
        "the vehicle can't do that: navigation: invalid start"
    );
    assert_eq!(disarmed(&bench.step().status).ready, Ok(()));
}

#[test]
fn an_estimator_that_starts_nowhere_is_refused() {
    struct NanEstimator(NavSolution);
    impl Estimator for NanEstimator {
        fn handle(&mut self, _: &SensorEvent, _: &mut dyn FnMut(MeasurementReport)) -> Result<(), NavError> {
            Ok(())
        }
        fn solution(&self) -> NavSolution {
            self.0
        }
    }
    let make_estimator = |start: &StartState| {
        Ok(NanEstimator(NavSolution {
            time: start.time,
            position: Vec3::from_si(Vector3::repeat(f64::NAN)),
            velocity: start.velocity,
            attitude: start.attitude,
            accel_bias: Vec3::zeros(),
            gyro_bias: Vec3::zeros(),
            position_covariance: Covariance::from_standard_deviations::<length::meter>([0.1; 3]),
            velocity_covariance: Covariance::from_standard_deviations::<velocity::meter_per_second>([0.1; 3]),
            attitude_covariance: Covariance::from_standard_deviations::<angle::degree>([0.1; 3]),
        }))
    };
    let alignment = LocalAlignment::new(LocalAlignmentConfig::planar(LocalPose::default())).unwrap();
    let follower = PathFollower::new(LineOfSight::new(20.0).unwrap());
    let local = CommanderConfig {
        frame: NavigationFrame::Local,
        ..config()
    };
    let mut commander =
        Commander::new(alignment, make_estimator, follower, NoTorque, StandIn::default(), local).unwrap();
    commander.load(demo_mission()).unwrap();
    let refusal = commander.request(Request::Arm).unwrap_err();
    assert!(matches!(refusal, Refusal::Fault(ControlFault::Setting(_))), "{refusal}");
}

#[test]
fn settings_that_cannot_work_are_refused() {
    let cases = [
        (
            CommanderConfig {
                samples_per_command: 0,
                ..config()
            },
            ControlFault::Setting("samples_per_command is zero"),
        ),
        (
            CommanderConfig {
                return_height: meters(-1.0),
                ..config()
            },
            ControlFault::Setting("return_height isn't zero or more"),
        ),
        (
            CommanderConfig {
                return_height: meters(f64::NAN),
                ..config()
            },
            ControlFault::Setting("return_height isn't zero or more"),
        ),
        (
            CommanderConfig {
                health_limits: HealthLimits {
                    position: meters(0.0),
                    ..HealthLimits::default()
                },
                ..config()
            },
            ControlFault::Navigation(NavError::Invalid { what: "position limit" }),
        ),
        (
            CommanderConfig {
                lost_limits: LostLimits {
                    lasting: Micros(0),
                    ..lost_limits()
                },
                ..config()
            },
            ControlFault::Setting("lost_limits: lasting is zero"),
        ),
        (
            CommanderConfig {
                lost_limits: LostLimits::from(HealthLimits {
                    height: meters(0.0),
                    ..lost_limits().uncertainty
                }),
                ..config()
            },
            ControlFault::Navigation(NavError::Invalid { what: "height limit" }),
        ),
        (
            CommanderConfig {
                outside: OutsideLimits {
                    position: meters(0.0),
                    ..OutsideLimits::default()
                },
                ..config()
            },
            ControlFault::Setting("a limit of outside isn't a positive number"),
        ),
    ];
    for (config, fault) in cases {
        let make_estimator: MakeEstimator = Box::new(|_| Err(NavError::NearEarthCentre));
        let follower = PathFollower::new(LineOfSight::new(20.0).unwrap());
        let refused = Commander::new(
            alignment(),
            make_estimator,
            follower,
            NoTorque,
            StandIn::default(),
            config,
        );
        assert_eq!(refused.err(), Some(fault));
    }
}

/// The other way round than in `local_frame`: this vehicle is on the Earth, and its fences aren't.
#[test]
fn local_fences_keep_a_vehicle_on_the_earth_from_arming() {
    let mut bench = Bench::ready();
    let corners = [[5000.0, 0.0], [5100.0, 0.0], [5100.0, 100.0]].map(|[north, east]| Place {
        north: meters(north),
        east: meters(east),
    });
    let fence = Geofence::keep_out(&corners).unwrap();
    bench.commander.set_fences(Fences::local(&[fence]).unwrap()).unwrap();
    let not_ready = disarmed(&bench.step().status).ready.unwrap_err();
    assert_eq!(not_ready.reasons().collect::<Vec<_>>(), [Obstacle::FencesInOtherFrame]);
    assert_eq!(
        not_ready.to_string(),
        "the fences are in another navigation frame than the vehicle"
    );
    bench.commander.set_fences(Fences::default()).unwrap();
    assert_eq!(disarmed(&bench.step().status).ready, Ok(()));
}

/// A position from outside is fixed to the Earth for an [`Alignment`](strapdown::Alignment). In a local frame, its numbers would
/// put the vehicle thousands of kilometres from the origin.
#[test]
fn a_start_on_the_earth_is_none_in_a_local_frame() {
    let mut bench = Bench::on(StandIn::default(), Micros(500_000), alignment(), NavigationFrame::Local);
    bench.commander.load(demo_mission()).unwrap();
    let fix = PositionFix {
        source: SourceId(1),
        position: place().to_ecef(),
        covariance: Covariance::from_standard_deviations::<length::meter>([1.0; 3]),
        lever_arm: Vec3::zeros(),
        is_reference: false,
    };
    for _ in 0..40 {
        bench.late.push((SensorSample::Position(fix), Micros(0)));
        bench.go_on(0.5);
    }
    let start = bench.commander.start_state().unwrap();
    assert!((start.position - place().to_ecef()).norm() < meters(1.0));
    let not_ready = disarmed(&bench.step().status).ready.unwrap_err();
    assert_eq!(not_ready.reasons().collect::<Vec<_>>(), [Obstacle::StartInOtherFrame]);
    assert_eq!(bench.commander.request(Request::Arm), Err(Refusal::NotReady(not_ready)));
}

/// An assigned pose goes on from where the last flight ended, and this one ended nowhere.
#[test]
fn after_a_flight_that_ended_nowhere_it_is_not_ready() {
    let alignment = LocalAlignment::new(LocalAlignmentConfig::planar(LocalPose::default())).unwrap();
    let mut bench = Bench::on(StandIn::default(), Micros(500_000), alignment, NavigationFrame::Local);
    bench.commander.load(demo_mission()).unwrap();
    bench.get_ready();
    bench.belief.set(Belief {
        north: f64::NAN,
        up: 0.0,
        sigma: 0.1,
    });
    bench.commander.request(Request::Arm).unwrap();
    let output = bench.go_on_until(is_disarmed);
    let status = disarmed(&output.status);
    assert!(status.failed.is_some());
    let not_ready = status.ready.unwrap_err();
    assert_eq!(not_ready.reasons().collect::<Vec<_>>(), [Obstacle::StartUnknown]);
    assert_eq!(bench.commander.request(Request::Arm), Err(Refusal::NotReady(not_ready)));
}

/// Unlike a robot, a vehicle that could fall doesn't leave the ground before anything has seen it.
#[test]
fn a_flying_vehicle_at_an_assigned_pose_needs_measurements() {
    let alignment = LocalAlignment::new(LocalAlignmentConfig::planar(LocalPose::default())).unwrap();
    let mut bench = Bench::on(StandIn::default(), Micros(0), alignment, NavigationFrame::Local);
    bench.commander.load(demo_mission()).unwrap();
    bench.get_ready();
    bench.commander.request(Request::Arm).unwrap();
    let output = bench.go_on(1.0);
    let waits = armed(&output.status);
    assert!(waits.is_on_the_ground);
    let doubted = waits.doubts.iter().next().unwrap();
    assert!(matches!(doubted.doubt, Doubt::NotMeasured { .. }), "{doubted}");
    assert!(disarmed(&bench.go_on_until(is_disarmed).status).gave_up.is_some());
}

/// The law is a part of the flight, which is made when the vehicle is armed.
#[test]
fn another_course_law_is_taken_only_while_disarmed() {
    let mut bench = Bench::ready();
    let law = LineOfSight::new(35.0).unwrap();
    assert_eq!(bench.commander.set_course_law(law), Ok(()));
    bench.commander.request(Request::Arm).unwrap();
    assert_eq!(bench.commander.set_course_law(law), Err(Refusal::Armed));
}

/// Nothing but an IMU, for a vehicle that was told where it is and where it points.
fn told(position_sigma: f64, heading_sigma: f64) -> Alignment {
    let ins = ins_config();
    let config = AlignmentConfig {
        position_from: PositionOrigin::Stated(StatedPosition {
            place: place(),
            sigma: meters(position_sigma),
        }),
        heading_from: HeadingOrigin::Stated(StatedHeading {
            heading: Angle::new::<angle::degree>(HEADING),
            sigma: Angle::new::<angle::degree>(heading_sigma),
        }),
        needs_barometer: false,
        ..AlignmentConfig::new(&ins.noise, biases())
    };
    Alignment::new(ins, config).unwrap()
}

fn allowing_a_heading_of(degrees: f64) -> CommanderConfig<Word> {
    CommanderConfig {
        health_limits: HealthLimits {
            heading: Angle::new::<angle::degree>(degrees),
            ..HealthLimits::default()
        },
        ..config()
    }
}

#[test]
fn a_vehicle_with_nothing_but_an_imu_flies_from_where_it_was_told_to_be() {
    // With GNSS at the start, it would be doubted after so long without a fix.
    let silence = Micros(1_500_000);
    let config = CommanderConfig {
        health_limits: HealthLimits {
            silence,
            attitude_silence: silence,
            ..HealthLimits::default()
        },
        ..config()
    };
    let mut bench = Bench::by(StandIn::default(), Micros(0), told(1.0, 5.0), config);
    bench.without_gnss = Micros(0)..Micros(u64::MAX);
    bench.commander.load(demo_mission()).unwrap();
    bench.get_ready();
    assert_eq!(disarmed(&bench.step().status).starts_from, None);
    bench.commander.request(Request::Arm).unwrap();
    bench.step();
    let armed_at = bench.time;
    let mut has_flown = false;
    let end = loop {
        let status = bench.step().status;
        let CommanderStatus::Armed(armed) = status else {
            break status;
        };
        assert_eq!(armed.doubts.iter().next(), None);
        has_flown |= !armed.is_on_the_ground;
    };
    let end = disarmed(&end);
    assert_eq!((end.gave_up, end.failed, has_flown), (None, None, true));
    let flew = bench.time.since(armed_at).unwrap();
    assert!(flew > Micros(2 * silence.0), "{flew:?}");
}

#[test]
fn an_unknown_heading_keeps_it_on_the_ground_unless_the_limits_allow_it() {
    let refused = |allowed: f64| {
        let limits = allowing_a_heading_of(allowed);
        let mut bench = Bench::by(StandIn::default(), Micros(0), told(1.0, 104.0), limits);
        bench.without_gnss = Micros(0)..Micros(u64::MAX);
        bench.commander.load(demo_mission()).unwrap();
        bench.go_on(20.0);
        bench.commander.request(Request::Arm).err()
    };
    let refusal = refused(15.0).unwrap().to_string();
    let expected = "the vehicle isn't ready: the heading at the start is uncertain by 104 degrees, and 30 are allowed";
    assert_eq!(refusal, expected);
    assert_eq!(refused(110.0), None);
}

/// It was told a place, but GNSS knows better.
#[test]
fn a_source_that_is_heard_takes_the_place_of_what_was_told() {
    let mut bench = Bench::by(StandIn::default(), Micros(0), told(1.0, 5.0), config());
    bench.commander.load(demo_mission()).unwrap();
    bench.get_ready();
    assert_eq!(
        disarmed(&bench.go_on(8.0).status).starts_from,
        Some(PositionSource::Gnss)
    );
}

/// Between two checks it repeats the last one, but a request is always checked with what is known now.
#[test]
fn it_can_be_checked_less_often_than_it_steps() {
    let mut bench = Bench::ready();
    bench.commander.check_every(Micros(1_000_000));
    assert_eq!(disarmed(&bench.step().status).ready, Ok(()));
    // The next check is 249 steps after this one.
    bench.without_imu = true;
    let changes = (0..500)
        .map(|_| disarmed(&bench.step().status).ready.is_ok())
        .collect::<Vec<_>>();
    let last_ready = changes.iter().rposition(|is_ready| *is_ready).unwrap();
    assert_eq!(
        (last_ready + 2) % 250,
        0,
        "only a check changes the answer: {last_ready}"
    );
    assert!(changes.iter().skip(last_ready + 1).all(|is_ready| !is_ready));

    let mut bench = Bench::ready();
    bench.commander.check_every(Micros(60_000_000));
    bench.step();
    bench.without_imu = true;
    assert_eq!(disarmed(&bench.go_on(20.0).status).ready, Ok(()));
    assert!(matches!(
        bench.commander.request(Request::Arm),
        Err(Refusal::NotReady(_))
    ));

    // What it is told to do counts at once.
    bench.without_imu = false;
    bench.commander.load(demo_mission_with_radius(50.0)).unwrap();
    assert!(disarmed(&bench.step().status).ready.is_err());
}

#[test]
fn it_can_wait_until_its_heading_is_good_enough_for_the_take_off() {
    for (sigma, waits, is_ready) in [
        (20.0, false, true),
        (20.0, true, false),
        (14.0, true, false),
        (13.0, true, true),
    ] {
        let limits = allowing_a_heading_of(15.0);
        let mut bench = Bench::by(StandIn::default(), Micros(0), told(1.0, sigma), limits);
        bench.commander.load(demo_mission()).unwrap();
        bench.commander.wait_for_heading(waits);
        let ready = disarmed(&bench.go_on(20.0).status).ready;
        assert_eq!(ready.is_ok(), is_ready, "{sigma} degrees, {waits}: {ready:?}");
    }
}

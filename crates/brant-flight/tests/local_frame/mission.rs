//! From arming to disarming. Nothing in here knows of the Earth.

use brant_flight::{
    Aid, CommanderConfig, ControlFault, Doubted, Failsafe, Fences, Geofence, HeadingSpeed, LocalAlignmentConfig,
    LocalPose, LostLimits, MissionItem, Mode, NotReady, Obstacle, OutsideTrouble, Place, PositionSource, Refusal,
    Request,
};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::{Angle, AngularVelocity, Velocity};
use strapdown::uom::si::{angle, angular_velocity, length, velocity};
use strapdown::{Doubt, HealthLimits, Micros, NavError, NavQuantity, SensorSample, WheelRates};

use crate::rover::{CAPTURE, Robot, commander, config, degrees, meters, mission, motion_capture, pose};

/// A robot that is where it was told, with nothing but its wheels to go by.
fn on_wheels_alone(there: [f64; 3]) -> Robot {
    let alignment = LocalAlignmentConfig::planar(pose(there));
    Robot::new(there, None, commander(alignment, config()))
}

/// Three sides of a square. With the way back, that is about two minutes at 0.5 m/s, so longer than the 10 s and the 60 s after
/// which a [`HealthLimits`] doubts what nothing has measured.
const SQUARE: [[f64; 2]; 3] = [[9.0, 0.0], [9.0, 9.0], [0.0, 9.0]];

#[test]
fn a_robot_drives_a_mission_by_its_wheels_alone() {
    // At the origin of the frame, and at a place in it that somebody has assigned.
    for there in [[0.0, 0.0, 0.0], [3.0, -4.0, 120.0]] {
        let mut robot = on_wheels_alone(there);
        robot.arm(&mission(&SQUARE, &[MissionItem::Return, MissionItem::Land]));
        let end = robot.finish();
        assert_eq!((end.gave_up, end.failed), (None, None), "{there:?}");
        assert_eq!(robot.modes(), [Mode::TakeOff, Mode::Mission, Mode::Return, Mode::Land]);
        assert!(robot.last().time > 100.0, "{} s", robot.last().time);
        for moment in &robot.moments {
            assert_eq!(moment.armed.failsafe, None);
            // Nothing measures its place, and it knows by itself how uncertain that is.
            assert_eq!(moment.armed.doubts.iter().next(), None, "{} s", moment.time);
        }
        // The places count from where it was armed, along the axes of the frame. The wheels are off by 0.5 %.
        let [north, east, _] = there;
        for [x, y] in SQUARE {
            let nearest = robot.nearest_to([north + x, east + y]);
            assert!(nearest < 0.5, "{there:?}: {nearest} m from {x} {y}");
        }
        let off = (robot.last().place - Vector2::new(north, east)).norm();
        assert!(off < 1.0, "{there:?}: {off} m");
    }
}

#[test]
fn what_it_says_of_itself_is_from_the_start_and_above_the_origin() {
    let assigned = LocalPose {
        position: strapdown::Vec3::north_east_down::<length::meter>(3.0, -4.0, 0.0),
        ..LocalPose::default()
    };
    let mut robot = Robot::new(
        [3.0, -4.0, 0.0],
        None,
        commander(LocalAlignmentConfig::planar(assigned), config()),
    );
    robot.arm(&mission(&[[2.0, 0.0]], &[MissionItem::Land]));
    robot.until(|_| true);
    let state = robot.last().armed.state.unwrap();
    assert!(state.position.si().norm() < 1e-3, "{:?}", state.position);
    assert_eq!(state.height, meters(0.0));
}

/// Without a source, only the end of the last drive says where the robot is.
#[test]
fn the_next_mission_starts_where_the_last_one_ended() {
    let there = [3.0, -4.0, 0.0];
    let mut robot = on_wheels_alone(there);
    let ahead = mission(&[[5.0, 0.0], [5.0, 3.0]], &[MissionItem::Land]);
    robot.arm(&ahead);
    let end = robot.finish();
    assert_eq!(end.ready, Ok(()));
    let start = robot.commander.start_state().unwrap();
    let error = (start.position.si().xy() - robot.place()).norm();
    assert!(error < 0.2, "{error} m");
    // It knows its place less well than when it was told.
    let sigma = start.sigmas.position.get::<length::meter>();
    assert!((0.02..0.5).contains(&sigma), "{sigma} m");
    let heading = start.attitude.raw().euler_angles().2.to_degrees();
    assert!((heading - 90.0).abs() < 15.0, "{heading}");

    robot.arm(&ahead);
    robot.finish();
    let off = (robot.last().place - Vector2::new(3.0 + 10.0, -4.0 + 6.0)).norm();
    assert!(off < 0.6, "{off} m");
}

/// However a drive ends, the pose goes on from there, and not from the one that was assigned.
#[test]
fn a_robot_that_was_stopped_starts_from_where_it_stopped() {
    // Its encoders fail in the middle of a line.
    let mut robot = on_wheels_alone([3.0, -4.0, 0.0]);
    robot.arm(&mission(&[[5.0, 0.0]], &[MissionItem::Land]));
    robot.until(|now| now.place.x > 5.0);
    robot.is_lost = |event| matches!(event.sample, SensorSample::Odometry(_));
    let end = robot.finish();
    let fault = end.failed.unwrap().fault;
    assert!(
        matches!(fault, ControlFault::Navigation(NavError::NoMotion { .. })),
        "{fault:?}"
    );
    let start = robot.commander.start_state().unwrap();
    let error = (start.position.si().xy() - robot.place()).norm();
    // It rolled on for a moment that nothing has measured.
    assert!(start.position.si().x > 4.9 && error < 0.2, "{error} m");
}

/// The time without a measurement says nothing, but the stated deviation does.
#[test]
fn a_robot_that_knows_its_place_too_badly_gives_up() {
    let alignment = LocalAlignmentConfig::planar(LocalPose {
        position_sigma: meters(4.0),
        ..LocalPose::default()
    });
    let mut robot = Robot::new([0.0; 3], None, commander(alignment, config()));
    robot.arm(&mission(&SQUARE, &[MissionItem::Land]));
    let end = robot.finish();
    let doubts: Vec<_> = end.gave_up.unwrap().iter().copied().collect();
    let [Doubted { quantity, doubt, .. }] = doubts[..] else {
        panic!("{doubts:?}")
    };
    assert_eq!((quantity, doubt), (NavQuantity::Position, Doubt::TooUncertain));
    assert!(robot.place().norm() < 1e-6, "{}", robot.place());
}

#[test]
fn a_robot_that_loses_its_place_on_the_way_stops() {
    let config = CommanderConfig {
        lost_limits: LostLimits::from(HealthLimits {
            position: meters(0.15),
            ..config().lost_limits.uncertainty
        }),
        ..config()
    };
    let alignment = LocalAlignmentConfig::planar(LocalPose::default());
    let mut robot = Robot::new([0.0; 3], None, commander(alignment, config));
    robot.arm(&mission(&SQUARE, &[MissionItem::Land]));
    assert!(robot.until(|now| now.armed.failsafe.is_some()).is_none());
    let Some(Failsafe::NavigationLost(doubted)) = robot.last().armed.failsafe else {
        panic!("{:?}", robot.last().armed.failsafe)
    };
    assert_eq!(
        (doubted.quantity, doubted.doubt),
        (NavQuantity::Position, Doubt::TooUncertain)
    );
    assert!(robot.place().norm() > 3.0);
    let stopped = robot.last().time;
    robot.until(|now| now.time > stopped + 2.0);
    let place = robot.place();
    robot.finish();
    assert!((robot.place() - place).norm() < 1e-3);
}

/// No source has given the assigned pose, and none is named for it.
#[test]
fn motion_capture_takes_over_from_an_assigned_pose() {
    let capture = motion_capture(Micros(10_000_000));
    // The robot is 6 cm beside the place that it was told, and points 3 degrees off.
    let alignment = LocalAlignmentConfig::planar(LocalPose {
        position_sigma: meters(0.05),
        heading_sigma: degrees(3.0),
        ..pose([3.0, -4.0, 0.0])
    });
    let mut robot = Robot::new([3.0, -3.94, 3.0], Some(capture), commander(alignment, config()));
    assert_eq!(robot.wait(1).starts_from, None);
    robot.arm(&mission(&SQUARE, &[MissionItem::Land]));
    robot.until(|now| now.time > 9.0);
    let status = robot.last().armed.autopilot;
    assert_eq!((status.position_source, status.gnss), (None, None));
    assert_eq!(status.outside.iter().next(), None);
    robot.finish();
    let status = robot.last().armed.autopilot;
    assert_eq!(status.position_source, Some(PositionSource::Outside(CAPTURE)));
    let aid = status.outside.get(CAPTURE, Aid::Position).unwrap();
    assert_eq!((aid.trouble, aid.is_in_reserve), (None, false));
    assert!(robot.moments.iter().all(|now| now.armed.doubts.iter().next().is_none()));
    // From where it was told that it was, and as exactly as motion capture sees it.
    let off = (robot.last().place - Vector2::new(3.0, 5.0)).norm();
    assert!(off < 0.12, "{off} m");
}

/// The robot stands 1 m beside the place that it was told, and motion capture says so all the time.
#[test]
fn a_source_that_is_never_believed_leaves_a_doubt() {
    let capture = motion_capture(Micros(0));
    let alignment = LocalAlignmentConfig::planar(LocalPose::default());
    let mut robot = Robot::new([0.0, 1.0, 0.0], Some(capture), commander(alignment, config()));
    robot.arm(&mission(&SQUARE, &[MissionItem::Land]));
    robot.until(|now| now.time > 20.0);
    let trouble = robot
        .last()
        .armed
        .autopilot
        .outside
        .get(CAPTURE, Aid::Position)
        .unwrap()
        .trouble;
    assert_eq!(trouble, Some(OutsideTrouble::Rejected));
    let doubts: Vec<_> = robot.last().armed.doubts.iter().copied().collect();
    let position = doubts.iter().find(|doubted| doubted.quantity == NavQuantity::Position);
    let doubt = position.unwrap().doubt;
    assert!(matches!(doubt, Doubt::NotMeasured { .. }), "{doubt:?}");

    // Once it is silent, only the wheels say anything, as if it had never been there.
    robot.is_lost = |event| matches!(event.sample, SensorSample::Position(_) | SensorSample::Heading(_));
    let silent_from = robot.last().time;
    robot.until(|now| now.time > silent_from + 5.0);
    assert_eq!(robot.last().armed.doubts.iter().next(), None);
}

/// It sees something for a moment, long after the start, and has to find the rest of its way by its wheels.
#[test]
fn a_robot_that_passes_a_tag_goes_on_by_its_wheels() {
    let capture = motion_capture(Micros(0));
    let alignment = LocalAlignmentConfig::planar(LocalPose::default());
    let mut robot = Robot::new([0.0; 3], Some(capture), commander(alignment, config()));
    robot.is_lost = |event| matches!(event.sample, SensorSample::Position(_) | SensorSample::Heading(_));
    robot.arm(&mission(&SQUARE, &[MissionItem::Return, MissionItem::Land]));
    robot.until(|now| now.time > 50.0);
    robot.is_lost = |_| false;
    robot.until(|now| now.time > 51.0);
    let aid = *robot
        .last()
        .armed
        .autopilot
        .outside
        .get(CAPTURE, Aid::Position)
        .unwrap();
    assert!(aid.used_at.is_some(), "{aid}");
    robot.is_lost = |event| matches!(event.sample, SensorSample::Position(_) | SensorSample::Heading(_));
    let end = robot.finish();
    assert_eq!((end.gave_up, end.failed), (None, None));
    // Long after both of the times without a measurement.
    assert!(robot.last().time > 51.0 + 60.0, "{} s", robot.last().time);
    for moment in &robot.moments {
        let doubted = moment.armed.doubts.iter().next();
        assert_eq!(doubted, None, "{} s", moment.time);
    }
}

#[test]
fn a_robot_can_start_where_motion_capture_sees_it() {
    let alignment = LocalAlignmentConfig {
        position_from: Some(CAPTURE),
        heading_from: Some(CAPTURE),
        ..LocalAlignmentConfig::planar(LocalPose::default())
    };
    let there = [3.0, -4.0, 120.0];
    let mut robot = Robot::new(there, Some(motion_capture(Micros(0))), commander(alignment, config()));
    let waiting = robot.wait(1);
    let reasons = waiting.ready.unwrap_err();
    assert!(
        reasons.reasons().any(|reason| matches!(reason, Obstacle::Alignment(_))),
        "{reasons}"
    );
    assert_eq!(robot.wait(6).starts_from, Some(PositionSource::Outside(CAPTURE)));
    robot.arm(&mission(&[[2.0, 0.0]], &[MissionItem::Land]));
    robot.until(|_| true);
    let leader = robot.last().armed.autopilot.position_source;
    assert_eq!(leader, Some(PositionSource::Outside(CAPTURE)));
    robot.finish();
    let off = (robot.last().place - Vector2::new(5.0, -4.0)).norm();
    assert!(off < 0.12, "{off} m");
}

fn square(north: f64, east: f64) -> [Place; 4] {
    [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]].map(|[x, y]| Place {
        north: meters(north + x),
        east: meters(east + y),
    })
}

/// The corners count from the origin of the frame, and the places of the mission from where the robot is.
#[test]
fn fences_stand_in_the_frame_wherever_the_robot_starts() {
    let ahead = mission(&[[6.0, 0.0]], &[MissionItem::Land]);
    let fences = Fences::local(&[Geofence::keep_out(&square(7.0, 0.0)).unwrap()]).unwrap();
    for (there, expected) in [
        // The fence is from 6 to 8 m north, and from 1 m west to 1 m east.
        ([3.0, 0.0, 0.0], Err(Obstacle::CrossesFence { item: 2, fence: 1 })),
        ([3.0, 2.0, 0.0], Ok(())),
        ([-1.0, 0.0, 0.0], Ok(())),
        ([7.0, 0.5, 0.0], Err(Obstacle::CrossesFence { item: 1, fence: 1 })),
    ] {
        let mut robot = on_wheels_alone(there);
        robot.commander.load(ahead).unwrap();
        robot.commander.set_fences(fences).unwrap();
        let ready = robot.wait(1).ready;
        let reasons: Vec<_> = ready.err().iter().flat_map(NotReady::reasons).collect();
        assert_eq!(reasons, expected.err().into_iter().collect::<Vec<_>>(), "{there:?}");
        assert_eq!(robot.commander.request(Request::Arm).is_ok(), expected.is_ok());
    }
}

/// Motion capture shows that the robot was somewhere else than it was told, and there it is where it mustn't be.
#[test]
fn a_robot_that_gets_behind_a_fence_turns_back() {
    let alignment = LocalAlignmentConfig::planar(LocalPose {
        position_sigma: meters(1.0),
        ..LocalPose::default()
    });
    let capture = motion_capture(Micros(0));
    let mut robot = Robot::new([0.0, 1.5, 0.0], Some(capture), commander(alignment, config()));
    robot.is_lost = |event| matches!(event.sample, SensorSample::Position(_) | SensorSample::Heading(_));
    let fence = Geofence::keep_out(&square(3.0, 2.0)).unwrap();
    robot.commander.set_fences(Fences::local(&[fence]).unwrap()).unwrap();
    robot.arm(&mission(&[[6.0, 0.0]], &[MissionItem::Land]));
    robot.until(|now| now.place.x > 2.5);
    assert_eq!(robot.last().armed.failsafe, None);
    robot.is_lost = |_| false;
    assert!(robot.until(|now| now.armed.failsafe.is_some()).is_none());
    assert_eq!(robot.last().armed.failsafe, Some(Failsafe::OutsideFence { fence: 1 }));
    assert_eq!(robot.last().armed.stage.mode, Mode::Return);
    robot.finish();
    assert!(robot.place().norm() < 0.15, "{}", robot.place());
}

/// The heading that is assigned is that of the frame, whatever "north" is there.
#[test]
fn an_assigned_heading_is_where_the_robot_points() {
    let mut robot = on_wheels_alone([0.0, 0.0, 120.0]);
    robot.wait(1);
    let start = robot.commander.start_state().unwrap();
    let heading = start.sigmas.heading.get::<angle::degree>();
    assert!((heading - 1.0).abs() < 1e-9);
    assert!((start.attitude.raw().euler_angles().2.to_degrees() - 120.0).abs() < 1e-9);
}

/// Its first place was measured, so it can be too old, and nothing says that wheels are good enough.
#[test]
fn a_robot_that_started_from_a_source_misses_it() {
    let alignment = LocalAlignmentConfig {
        position_from: Some(CAPTURE),
        heading_from: Some(CAPTURE),
        ..LocalAlignmentConfig::planar(LocalPose::default())
    };
    let mut robot = Robot::new(
        [0.0; 3],
        Some(motion_capture(Micros(0))),
        commander(alignment, config()),
    );
    robot.wait(7);
    robot.arm(&mission(&SQUARE, &[MissionItem::Land]));
    robot.until(|now| now.time > 12.0);
    assert_eq!(robot.last().armed.doubts.iter().next(), None);
    robot.is_lost = |event| matches!(event.sample, SensorSample::Position(_) | SensorSample::Heading(_));
    robot.until(|now| now.time > 23.0);
    let doubted = robot.last().armed.doubts.iter().next().copied().unwrap();
    assert_eq!(doubted.quantity, NavQuantity::Position);
    assert!(matches!(doubted.doubt, Doubt::NotMeasured { .. }), "{}", doubted);
}

/// Straight on at 0.4 m/s, for as long as nothing else is said for 0.2 s.
fn steer(robot: &mut Robot, heading: Angle) -> Result<(), Refusal> {
    let ahead = HeadingSpeed {
        heading,
        rate: AngularVelocity::default(),
        speed: Velocity::new::<velocity::meter_per_second>(0.4),
    };
    let until = Micros(robot.time().0.saturating_add(200_000));
    robot.commander.steer(ahead, until)
}

/// A program on board, such as one that knows the way through a room, steers the robot while it holds.
fn steered(robot: &mut Robot, ticks: u32) {
    for _ in 0..ticks {
        let heading = robot.last().armed.state.unwrap().attitude.roll_pitch_heading().heading;
        steer(robot, heading).unwrap();
        robot.step_with(&[]);
    }
}

fn holding(config: CommanderConfig<WheelRates>) -> Robot {
    let alignment = LocalAlignmentConfig::planar(LocalPose::default());
    let mut robot = Robot::new([0.0; 3], None, commander(alignment, config));
    robot.arm(&mission(&[[9.0, 0.0]], &[MissionItem::Land]));
    robot.until(|now| now.armed.stage.mode == Mode::Mission);
    robot.commander.request(Request::Hold).unwrap();
    robot.until(|now| now.armed.stage.mode == Mode::Hold);
    robot
}

#[test]
fn a_robot_that_nobody_steers_any_more_stands_still() {
    let mut robot = holding(config());
    steered(&mut robot, 500);
    let place = robot.place();
    assert!((1.8..2.1).contains(&place.x), "0.4 m/s for 5 s: {place}");
    // The program hangs. The robot rolls on for 0.2 s, and stops.
    robot.wait_armed(1);
    let stopped = robot.place();
    assert!((0.05..0.2).contains(&(stopped.x - place.x)), "{place} {stopped}");
    robot.wait_armed(5);
    assert!((robot.place() - stopped).norm() < 1e-3);
    robot.commander.request(Request::Land).unwrap();
    let end = robot.finish();
    assert_eq!((end.gave_up, end.failed), (None, None));
}

/// A division by zero in the program that steers must not be the end of the drive.
#[test]
fn a_robot_is_not_steered_by_numbers_that_are_none() {
    let mut robot = holding(config());
    let until = Micros(robot.time().0.saturating_add(1_000_000));
    for (heading, rate, speed) in [
        (f64::NAN, 0.0, 0.4),
        (0.0, f64::NAN, 0.4),
        (0.0, 0.0, f64::NAN),
        (0.0, 0.0, f64::INFINITY),
    ] {
        let command = HeadingSpeed {
            heading: degrees(heading),
            rate: AngularVelocity::new::<angular_velocity::radian_per_second>(rate),
            speed: Velocity::new::<velocity::meter_per_second>(speed),
        };
        let refused = robot.commander.steer(command, until);
        assert!(matches!(refused, Err(Refusal::Fault(_))), "{command:?}: {refused:?}");
    }
    robot.wait_armed(2);
    assert_eq!(robot.last().armed.failsafe, None);
    steered(&mut robot, 100);
}

/// The failsafes don't ask who steers.
#[test]
fn a_robot_that_loses_its_place_cannot_be_steered() {
    let config = CommanderConfig {
        lost_limits: LostLimits::from(HealthLimits {
            position: meters(0.05),
            ..config().lost_limits.uncertainty
        }),
        ..config()
    };
    let mut robot = holding(config);
    let mut refused = None;
    for _ in 0..6_000 {
        refused = steer(&mut robot, degrees(0.0)).err();
        if refused.is_some() {
            break;
        }
        robot.step_with(&[]);
    }
    assert_eq!(refused, Some(Refusal::Already(Mode::Descend)));
    assert!(matches!(robot.last().armed.failsafe, Some(Failsafe::NavigationLost(_))));
    let place = robot.place();
    robot.finish();
    assert!((robot.place() - place).norm() < 0.2);
}

/// Whoever steers it doesn't have to know where the fences are.
#[test]
fn a_robot_that_is_steered_behind_a_fence_drives_back() {
    let mut robot = Robot::new(
        [0.0; 3],
        None,
        commander(LocalAlignmentConfig::planar(LocalPose::default()), config()),
    );
    let fence = Geofence::keep_out(&square(3.0, 0.0)).unwrap();
    robot.commander.set_fences(Fences::local(&[fence]).unwrap()).unwrap();
    robot.arm(&mission(&[[0.0, 5.0]], &[MissionItem::Land]));
    robot.until(|now| now.armed.stage.mode == Mode::Mission);
    robot.commander.request(Request::Hold).unwrap();
    robot.step_with(&[]);
    let mut refused = None;
    while refused.is_none() {
        refused = steer(&mut robot, degrees(0.0)).err();
        robot.step_with(&[]);
    }
    assert_eq!(refused, Some(Refusal::NothingHeld));
    assert_eq!(robot.last().armed.failsafe, Some(Failsafe::OutsideFence { fence: 1 }));
    robot.finish();
    assert!((1.9..2.2).contains(&robot.moments.iter().map(|now| now.place.x).fold(0.0, f64::max)));
}

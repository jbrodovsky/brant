//! One part of the vehicle is on the Earth, and the rest isn't. Nothing of that may go unnoticed.

use brant_flight::{
    CommanderConfig, ControlFault, Fences, Geofence, GnssUse, LocalAlignmentConfig, LocalPose, MissionItem,
    NavigationFrame, NotReady, Obstacle, Place, Refusal, Request, SourceRanking,
};
use strapdown::uom::si::length;
use strapdown::{
    Covariance, FixVelocity, Geodetic, GnssFix, LatitudeLongitude, NavError, PlanarNavigator, SensorEvent,
    SensorSample, StartState, TangentPlane,
};

use crate::rover::{Robot, commander, commander_with, config, degrees, meters, mission, navigator_on};

fn somewhere() -> Geodetic {
    let below = LatitudeLongitude {
        latitude: degrees(45.0),
        longitude: degrees(10.0),
    };
    Geodetic::new(below, meters(100.0)).unwrap()
}

fn robot(config: CommanderConfig<strapdown::WheelRates>) -> Robot {
    let alignment = LocalAlignmentConfig::planar(LocalPose::default());
    let mut robot = Robot::new([0.0; 3], None, commander(alignment, config));
    let ahead = mission(&[[6.0, 0.0]], &[MissionItem::Land]);
    robot.commander.load(ahead).unwrap();
    robot
}

fn reasons(robot: &mut Robot) -> Vec<Obstacle> {
    let ready = robot.wait(1).ready;
    let reasons = ready.err().iter().flat_map(NotReady::reasons).collect();
    let answer = robot.commander.request(Request::Arm);
    assert_eq!(answer, ready.map_err(Refusal::NotReady));
    reasons
}

/// It is far from the mission, if only its numbers are looked at.
fn fence() -> Geofence {
    let corners = [[50.0, 50.0], [60.0, 50.0], [60.0, 60.0]].map(|[north, east]| Place {
        north: meters(north),
        east: meters(east),
    });
    Geofence::keep_out(&corners).unwrap()
}

#[test]
fn fences_on_the_earth_keep_a_robot_in_a_room_from_arming() {
    let mut robot = robot(config());
    robot
        .commander
        .set_fences(Fences::new(somewhere(), &[fence()]).unwrap())
        .unwrap();
    assert_eq!(reasons(&mut robot), [Obstacle::FencesInOtherFrame]);
    // Fences for its own frame put it right, and so do none.
    robot.commander.set_fences(Fences::local(&[fence()]).unwrap()).unwrap();
    assert_eq!(robot.wait(1).ready, Ok(()));
    robot
        .commander
        .set_fences(Fences::new(somewhere(), &[]).unwrap())
        .unwrap();
    assert_eq!(reasons(&mut robot), []);
}

#[test]
fn a_local_start_is_none_on_the_earth() {
    let on_the_earth = CommanderConfig {
        frame: NavigationFrame::Geodetic,
        ..config()
    };
    let mut robot = robot(on_the_earth);
    assert_eq!(reasons(&mut robot), [Obstacle::StartInOtherFrame]);
}

/// The navigator says nothing of its plane, but it doesn't begin where the vehicle is.
#[test]
fn a_navigator_on_the_earth_is_refused_in_a_local_frame() {
    fn on_the_earth(start: &StartState) -> Result<PlanarNavigator, NavError> {
        navigator_on(TangentPlane::new(somewhere()), start)
    }
    let alignment = LocalAlignmentConfig::planar(LocalPose::default());
    let commander = commander_with(alignment, config(), on_the_earth);
    let mut robot = Robot::new([0.0; 3], None, commander);
    robot
        .commander
        .load(mission(&[[6.0, 0.0]], &[MissionItem::Land]))
        .unwrap();
    assert_eq!(robot.wait(1).ready, Ok(()));
    let refusal = robot.commander.request(Request::Arm).unwrap_err();
    assert!(
        matches!(refusal, Refusal::Fault(ControlFault::Setting(why)) if why.contains("frame")),
        "{refusal}"
    );
}

/// A receiver that is on board all the same is no source there, whatever the ranking says, and no error either.
#[test]
fn gnss_is_left_out_in_a_local_frame() {
    let mut robot = robot(config());
    robot.commander.rank_sources(SourceRanking::default());
    let fix = |time| SensorEvent {
        measured_at: time,
        available_at: time,
        sample: SensorSample::Gnss(GnssFix {
            position: somewhere().to_ecef(),
            position_covariance: Covariance::from_standard_deviations::<length::meter>([1.0; 3]),
            has_height: true,
            velocity: FixVelocity::None,
        }),
    };
    for _ in 0..600 {
        let event = fix(robot.time());
        robot.step_with(&[event]);
    }
    assert_eq!(robot.wait(1).starts_from, None);
    robot.commander.request(Request::Arm).unwrap();
    for _ in 0..600 {
        let event = fix(robot.time());
        robot.step_with(&[event]);
    }
    let armed = &robot.last().armed;
    assert_eq!(armed.autopilot.gnss, Some(GnssUse::LeftOut));
    assert_eq!((armed.autopilot.position_source, armed.autopilot.event), (None, None));
    assert_eq!(armed.doubts.iter().next(), None);
}

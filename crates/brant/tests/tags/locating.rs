//! Where the vehicle is by its pictures, and how uncertain.

use crate::scene::{Frame, LENS, SMALL, Scene, Truth, ahead, degrees, on_the_floor, on_the_wall, origin, turn};
use brant::tags::{Location, Mounting, NoLocation};
use strapdown::nalgebra::Vector3;
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::length::meter;
use strapdown::{Micros, SensorSample, TangentPlane};

/// Twenty flights at so many metres from a tag of 20 cm, so many degrees to the side.
fn pictures(away: f64, side: f64) -> impl Iterator<Item = (Truth, Result<Location, NoLocation>)> {
    (0..20_u32).map(move |step| {
        let mut scene = Scene::new(SMALL, ahead(), &[on_the_wall(3, 0.2, [0.0; 3])], u64::from(step));
        let along = f64::from(step);
        let sway = turn(5.0 * along.cos(), along.sin(), (2.0 * along).cos());
        let truth = Truth::looking_north(away, degrees(side), sway);
        let seen = scene.look(truth);
        (truth, scene.locate(&seen))
    })
}

fn error(truth: &Truth, location: &Location) -> Vector3<f64> {
    (location.pose.place - truth.place).get::<meter>()
}

/// The root of the variances along all three axes, in metres.
fn uncertainty(location: &Location) -> f64 {
    location.position.covariance.si().trace().sqrt()
}

#[test]
fn from_the_side_one_tag_is_enough() {
    for (away, side, worst) in [
        (1.5, 30.0, 0.01),
        (2.0, 45.0, 0.015),
        (3.0, 30.0, 0.06),
        (4.0, 40.0, 0.1),
    ] {
        for (truth, location) in pictures(away, side) {
            let location = location.unwrap();
            let error = error(&truth, &location);
            assert!(error.norm() < worst, "{error} at {away} m");
            let turn = truth.attitude.raw().angle_to(location.pose.attitude.raw());
            assert!(turn < 0.05, "{turn} at {away} m");
        }
    }
}

/// The squares of the errors, each in units of its uncertainty, are one on average if the uncertainty is right. Below, the errors are
/// smaller than it says. The corners of near tags are better than the 0.1 pixels of these settings.
#[test]
fn the_errors_are_within_the_uncertainty() {
    for (away, side) in [(1.5, 20.0), (2.0, 45.0), (3.0, 30.0), (4.0, 40.0)] {
        let (mut places, mut headings) = (0.0, 0.0);
        for (truth, location) in pictures(away, side) {
            let location = location.unwrap();
            let error = error(&truth, &location);
            let information = location.position.covariance.si().try_inverse().unwrap();
            places += error.dot(&(information * error)) / 3.0 / 20.0;
            let forward = truth.attitude.raw() * Vector3::x();
            let heading = location.heading.unwrap();
            let off = heading.heading.get::<radian>() - forward.y.atan2(forward.x);
            headings += (off.sin() / heading.sigma.get::<radian>()).powi(2) / 20.0;
        }
        assert!(places < 1.0 && headings < 1.0, "{places} {headings} at {away} m");
    }
}

#[test]
fn it_is_less_certain_from_further_away_and_from_straight_ahead() {
    let usual = |away, side| {
        let known: Vec<_> = pictures(away, side).filter_map(|(_, location)| location.ok()).collect();
        assert!(!known.is_empty(), "at {away} m and {side} degrees");
        known.iter().map(uncertainty).sum::<f64>() / known.len() as f64
    };
    let (near, far) = (usual(2.0, 40.0), usual(4.0, 40.0));
    assert!(far > 3.0 * near, "{near} {far}");
    let (aside, straight) = (usual(1.5, 40.0), usual(1.5, 0.0));
    assert!(straight > 3.0 * aside, "{aside} {straight}");
}

/// A small square that is turned a little to the left looks like one that is turned to the right.
#[test]
fn it_does_not_guess_between_two_poses() {
    let mut undecided = 0_u32;
    for (truth, location) in pictures(4.0, 5.0) {
        match location {
            Ok(location) => assert!(error(&truth, &location).norm() < 4.0 * uncertainty(&location)),
            Err(NoLocation::TwoPoses(poses)) => {
                undecided = undecided.saturating_add(1);
                let errors = poses.map(|pose| (pose.place - truth.place).get::<meter>().norm());
                assert!(errors.iter().any(|error| *error < 0.8), "{errors:?}");
            }
            Err(other) => panic!("{other}"),
        }
    }
    assert!(undecided >= 15, "{undecided}");
}

#[test]
fn a_second_tag_decides_it() {
    let tags = [
        on_the_wall(3, 0.2, [0.0, -0.6, 0.0]),
        on_the_wall(4, 0.2, [0.0, 0.6, 0.1]),
    ];
    for step in 0..10_u32 {
        let mut scene = Scene::new(LENS, ahead(), &tags, u64::from(step));
        let truth = Truth::looking_north(3.5, degrees(5.0), turn(f64::from(step), 0.0, 0.0));
        let seen = scene.look(truth);
        let location = scene.locate(&seen).unwrap();
        assert_eq!(location.tags, 2);
        assert!(error(&truth, &location).norm() < 0.1);
    }
}

/// A camera that looks down to tags on the floor, as on a drone that lands on them.
#[test]
fn it_works_with_tags_on_the_floor() {
    let mounting = Mounting {
        turn: turn(0.0, -90.0, 0.0),
        ..ahead()
    };
    let tags = [
        on_the_floor(8, 0.3, [0.4, 0.0, 0.0], 0.0),
        on_the_floor(9, 0.3, [-0.4, 0.2, 0.0], 130.0),
    ];
    let mut scene = Scene::new(LENS, mounting, &tags, 5);
    let truth = Truth::new([0.0, 0.1, -2.0], turn(4.0, -3.0, 70.0));
    let seen = scene.look(truth);
    let location = scene.locate(&seen).unwrap();
    assert_eq!(location.tags, 2);
    assert!(error(&truth, &location).norm() < 0.03);
    let turn = truth.attitude.raw().angle_to(location.pose.attitude.raw());
    assert!(turn < 0.02, "{turn}");
}

#[test]
fn it_notices_a_wrong_map() {
    let tags = [
        on_the_wall(3, 0.2, [0.0, -0.5, 0.0]),
        on_the_wall(4, 0.2, [0.0, 0.5, 0.0]),
    ];
    let mut scene = Scene::new(LENS, ahead(), &tags, 1);
    let truth = Truth::looking_north(2.5, degrees(20.0), turn(0.0, 0.0, 0.0));
    let seen = scene.look(truth);
    assert!(scene.locate(&seen).is_ok());
    // Somebody has hung up one of them 20 cm further down.
    let wrong = Scene::new(LENS, ahead(), &[tags[0], on_the_wall(4, 0.2, [0.0, 0.5, 0.2])], 1);
    assert!(matches!(wrong.locate(&seen), Err(NoLocation::DoesNotFit { pixels }) if pixels > 1.0));
    // None of the two is on this map.
    let other = Scene::new(LENS, ahead(), &[on_the_wall(9, 0.2, [0.0; 3])], 1);
    assert_eq!(other.locate(&seen), Err(NoLocation::NoTag));
    // Two with the same number: one of them is a copy that hangs somewhere else.
    let [first, second] = seen[..] else {
        panic!("{} tags", seen.len());
    };
    let twice = [
        first,
        brant::tags::SeenTag {
            number: first.number,
            ..second
        },
    ];
    assert_eq!(scene.locate(&twice), Err(NoLocation::NoTag));
}

#[test]
fn an_estimator_gets_a_position_and_a_heading() {
    let (truth, location) = pictures(2.0, 40.0).next().unwrap();
    let events: Vec<_> = location.unwrap().events(Micros(10), Micros(30)).collect();
    let [position, heading] = &events[..] else {
        panic!("{} events", events.len());
    };
    assert_eq!((position.measured_at, position.available_at), (Micros(10), Micros(30)));
    let (SensorSample::Position(position), SensorSample::Heading(heading)) = (&position.sample, &heading.sample) else {
        panic!("{events:?}");
    };
    let forward = truth.attitude.raw() * Vector3::x();
    assert!((heading.heading.get::<radian>() - forward.y.atan2(forward.x)).abs() < 0.02);
    // The position is that of the lens.
    let lens = truth.place + truth.attitude * ahead().place;
    let off = TangentPlane::new(origin()).to_local(&position.position) - lens;
    assert!(off.get::<meter>().norm() < 0.02);
}

/// A room that is nowhere on the Earth, with the same picture.
#[test]
fn in_a_local_frame_positions_count_from_the_origin_of_the_map() {
    let tags = [on_the_wall(3, 0.2, [0.0; 3])];
    let mut on_earth = Scene::new(SMALL, ahead(), &tags, 0);
    let truth = Truth::looking_north(2.0, degrees(40.0), turn(1.0, 2.0, 3.0));
    let seen = on_earth.look(truth);
    let on_earth = on_earth.locate(&seen).unwrap();
    let local = Scene::new_in(Frame::Local, SMALL, ahead(), &tags, 0)
        .locate(&seen)
        .unwrap();
    // The numbers are north, east and down, as those of the pose, of which the lever arm is a part.
    let lens = local.pose.place + local.pose.attitude * ahead().place;
    assert!((local.position.position.si() - lens.si()).norm() < 1e-12);
    // All else is the same as on the Earth.
    let same_place = Location {
        position: strapdown::PositionFix {
            position: on_earth.position.position,
            ..local.position
        },
        ..local
    };
    assert_eq!(same_place, on_earth);
    let back = TangentPlane::new(origin()).to_local(&on_earth.position.position);
    assert!((back.si() - local.position.position.si()).norm() < 1e-8);
}

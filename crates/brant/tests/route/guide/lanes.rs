//! Whether a robot keeps to its lanes.

use super::{Drive, OFFICE, config, office, with_box};
use brant::route::{Guide, Lane, Progress, Reason, Traffic};
use brant::world::{FloorPlan, position};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;

/// Along the corridor, which is 1.8 m wide, everybody keeps to the right.
fn lanes() -> Vec<Lane> {
    let ways = [[[5.05, 0.5], [5.05, 15.5]], [[5.95, 15.5], [5.95, 0.5]]];
    ways.map(|ends| lane(ends, 0.8)).to_vec()
}

fn lane(ends: [[f64; 2]; 2], width: f64) -> Lane {
    let ends = ends.map(Vector2::from).to_vec();
    Lane::new(ends, Length::new::<meter>(width), Traffic::OneWay).unwrap()
}

fn drive(plan: FloorPlan, lanes: Vec<Lane>) -> Drive {
    let mut drive = Drive::new(plan, 5);
    drive.guide = Guide::new(&OFFICE, config()).unwrap().with_lanes(lanes);
    drive
}

/// How far the robot drove against the lanes of the corridor, in metres.
fn against(drive: &Drive) -> f64 {
    let way: Vec<_> = drive.robot.way().collect();
    let steps = way.iter().zip(way.iter().skip(1));
    let wrong = steps.map(|(from, to)| match from.x {
        4.65..5.45 => (from.y - to.y).max(0.0),
        5.55..6.35 => (to.y - from.y).max(0.0),
        _ => 0.0,
    });
    wrong.sum()
}

#[test]
fn it_keeps_to_the_right_side_of_a_corridor() {
    let mut drive = drive(office(), lanes());
    for goal in [[3.0, 13.5], [8.0, 3.5], [3.0, 13.5], [3.0, 2.5]] {
        assert_eq!(drive.go_to(goal, None), Progress::Arrived);
    }
    // Only where it turns out of a door and into it.
    let against = against(&drive);
    assert!(against < 2.0, "{against} m");
}

/// The other side of the corridor has no lane.
#[test]
fn it_leaves_its_lane_around_something_that_is_in_it() {
    let right = lanes().remove(0);
    let mut drive = drive(with_box([4.6, 6.0], [5.4, 6.6]), vec![right]);
    assert_eq!(drive.go_to([3.0, 13.5], None), Progress::Arrived);
    let way: Vec<_> = drive
        .robot
        .way()
        .filter(|place| (4.6..6.4).contains(&place.x))
        .collect();
    let beside = |east: f64| way.iter().find(|place| place.y > east).unwrap().x;
    let (at_the_box, after_it) = (beside(6.3), beside(9.5));
    assert!(at_the_box > 5.5 && after_it < 5.45, "{at_the_box} {after_it}");
}

/// Both sides are one-way, so it would have to drive against the other lane.
#[test]
fn it_does_not_pass_something_against_the_other_lane() {
    let mut drive = drive(with_box([4.6, 6.0], [5.4, 6.6]), lanes());
    assert_eq!(drive.go_to([3.0, 13.5], None), Progress::GaveUp(Reason::NoWay));
}

/// The only way back is against the lane.
#[test]
fn it_never_drives_against_a_lane() {
    let whole = lane([[5.5, 0.0], [5.5, 16.0]], 1.8);
    let mut drive = drive(office(), vec![whole]);
    assert_eq!(drive.go_to([3.0, 13.5], None), Progress::Arrived);
    assert_eq!(drive.go_to([3.0, 2.5], None), Progress::GaveUp(Reason::NoWay));
    let off = position(&drive.robot.pose()) - Vector2::new(3.0, 13.5);
    assert!(off.norm() < 0.5, "{off}");
}

//! A robot that is longer than it is wide.

use std::f64::consts::TAU;

use brant::route::{Guide, GuideConfig, Progress, RobotShape, Speeds};
use brant::world::{LidarConfig, LidarRobot, Seen};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown_physics::Seed;

use super::{OFFICE, ROOMS, office, points_of, with_box};

/// 70 cm long and 40 cm wide, with its wheels nearer to the front. The doors are 1 m wide.
const SIZE: [f64; 3] = [0.25, 0.45, 0.2];

fn config() -> GuideConfig {
    let [front, rear, side] = SIZE.map(Length::new::<meter>);
    GuideConfig::new(RobotShape::Box { front, rear, side })
}

/// Drives to a goal, checks that nothing gets touched on the way, and gives how it ended.
fn go_to(robot: &mut LidarRobot, guide: &mut Guide, goal: [f64; 2], heading: Option<Angle>) -> Progress {
    guide.go_to(goal.into(), heading).unwrap();
    let mut speeds = Speeds::default();
    for _ in 0..30_000 {
        for seen in robot.go(speeds.forward, speeds.turn_rate).unwrap() {
            let Seen::Scan(scan) = seen else { continue };
            let points = points_of(&scan, |time| robot.pose_at(time));
            let progress = guide.step(&points, &robot.pose_at(points.taken_at())).unwrap();
            if matches!(progress, Progress::Arrived | Progress::GaveUp(_)) {
                return progress;
            }
            speeds = progress.speeds();
        }
        let [front, rear, side] = SIZE.map(Length::new::<meter>);
        let is_touched = robot.scene().is_touched_by_box(front, rear, side, &robot.pose());
        assert!(!is_touched.unwrap(), "at {:?}", robot.pose());
    }
    panic!("still driving after five minutes, at {:?}", robot.pose());
}

#[test]
fn a_long_robot_drives_from_room_to_room() {
    for seed in 1..4 {
        let mut robot = LidarRobot::new(office(), LidarConfig::small(), Seed::single(seed)).unwrap();
        let mut guide = Guide::new(&OFFICE, config()).unwrap();
        for goal in ROOMS {
            let progress = go_to(&mut robot, &mut guide, goal, None);
            assert_eq!(progress, Progress::Arrived, "{goal:?}");
        }
    }
}

/// The circle around the box has a radius of 49 cm, so it doesn't fit through a door of 1 m with 5 cm to each side.
#[test]
fn as_a_round_one_it_would_not_get_through_the_doors() {
    let mut robot = LidarRobot::new(office(), LidarConfig::small(), Seed::single(1)).unwrap();
    let around = Vector2::new(SIZE[1], SIZE[2]).norm();
    let config = GuideConfig::new(Length::new::<meter>(around));
    let mut guide = Guide::new(&OFFICE, config).unwrap();
    // The first room is beside the start.
    let progress = go_to(&mut robot, &mut guide, ROOMS[1], None);
    assert!(matches!(progress, Progress::GaveUp(_)));
}

/// The box stands 30 cm beside the robot, whose rear needs 49 cm to turn.
#[test]
fn it_does_not_turn_on_the_spot_where_its_rear_would_hit_something() {
    let plan = with_box([5.80, 0.5], [6.2, 1.6]);
    let mut robot = LidarRobot::new(plan, LidarConfig::small(), Seed::single(1)).unwrap();
    let mut guide = Guide::new(&OFFICE, config()).unwrap();
    let start = robot.pose();
    let goal = [start.north, start.east].map(|along| along.get::<meter>());
    let half_a_turn = Angle::new::<strapdown::uom::si::angle::radian>(TAU / 2.0);
    let progress = go_to(&mut robot, &mut guide, goal, Some(start.heading + half_a_turn));
    assert!(matches!(progress, Progress::GaveUp(_)), "{progress:?}");
}

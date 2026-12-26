//! Whether a car finds paths that it can drive, and touches nothing on them.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::f64::consts::TAU;
use std::sync::{Arc, LazyLock};

use brant_map::{GridConfig, OccupancyGrid, ScanPoints};
use brant_route::orientate::Guidance;
use brant_route::orientate::vehicle::VehicleState;
use brant_route::orientate::vehicle::path::{LineOfSight, PathState};
use brant_route::{CarConfig, CarPath, CarPlanner, RobotShape, RouteError, Rule, Zone};
use brant_world::{FloorPlan, LidarConfig, LidarRobot, Scene, Seen, position};
use strapdown::PlanarPose;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angle::{degree, radian};
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown_physics::Seed;

/// How far the car reaches ahead of its rear axle, behind it, and to each side, in centimetres. It is as large as an F1TENTH car.
const SIZE: [f64; 3] = [42.0, 9.0, 15.0];
/// In metres.
const RADIUS: f64 = 0.9;
/// A street with a gap between two parked cars at its south side, of 90 cm.
const STREET: &str = r#"
name = "street"
start = { north = 1.6, east = 0.5, heading_deg = 90.0 }
walls = [
    [[0.0, 0.0], [2.2, 0.0], [2.2, 6.0], [0.0, 6.0], [0.0, 0.0]],
    [[0.1, 1.6], [0.1, 2.2], [0.5, 2.2], [0.5, 1.6], [0.1, 1.6]],
    [[0.1, 3.1], [0.1, 3.7], [0.5, 3.7], [0.5, 3.1], [0.1, 3.1]],
]
way = [[1.6, 5.5], [0.8, 5.2], [0.8, 4.4], [1.2, 2.6], [0.8, 0.9]]
"#;

static OFFICE: LazyLock<OccupancyGrid> = LazyLock::new(|| map_of(&FloorPlan::office().unwrap()));

/// A map from a robot that knows where it is, and is steered through the building.
fn map_of(plan: &FloorPlan) -> OccupancyGrid {
    let mut robot = LidarRobot::new(plan.clone(), LidarConfig::small(), Seed::single(9)).unwrap();
    let mut map = OccupancyGrid::new(GridConfig::default()).unwrap();
    for place in plan.way() {
        for seen in robot.drive_to(*place).unwrap() {
            if let Seen::Scan(scan) = seen {
                let pose_at = |time| robot.pose_at(time);
                let points = ScanPoints::straighten(&scan.view(), &PlanarPose::default(), pose_at).unwrap();
                map.add(&points, &robot.pose_at(points.taken_at())).unwrap();
            }
        }
    }
    map
}

fn config() -> CarConfig {
    let [front, rear, side] = SIZE.map(Length::new::<centimeter>);
    CarConfig::new(RobotShape::Box { front, rear, side }, Length::new::<meter>(RADIUS))
}

fn planner() -> CarPlanner {
    CarPlanner::new(&config()).unwrap()
}

fn pose(north: f64, east: f64, heading: f64) -> PlanarPose {
    PlanarPose {
        north: Length::new::<meter>(north),
        east: Length::new::<meter>(east),
        heading: Angle::new::<degree>(heading),
    }
}

/// In degrees.
fn between(one: &PlanarPose, other: &PlanarPose) -> f64 {
    libm::remainder((one.heading - other.heading).get::<radian>(), TAU)
        .abs()
        .to_degrees()
}

/// Checks that a car can drive the path from the one pose to the other, and touches nothing.
fn check(path: &CarPath, plan: &FloorPlan, from: &PlanarPose, to: &PlanarPose) {
    let [front, rear, side] = SIZE.map(Length::new::<centimeter>);
    let scene = Scene::new(plan.clone());
    let poses: Vec<_> = path.poses(Length::new::<centimeter>(1.0)).collect();
    for pose in &poses {
        assert!(
            !scene.is_touched_by_box(front, rear, side, pose).unwrap(),
            "at {pose:?}"
        );
    }
    for (one, next) in poses.iter().zip(poses.iter().skip(1)) {
        let far = (position(one) - position(next)).norm();
        assert!(
            far < 0.0101 && between(one, next) < (0.0101 / RADIUS).to_degrees(),
            "{one:?} {next:?}"
        );
    }
    for (pose, expected) in [(poses.first(), from), (poses.last(), to)] {
        let pose = pose.unwrap();
        assert!(
            (position(pose) - position(expected)).norm() < 1e-6,
            "{pose:?} {expected:?}"
        );
        assert!(between(pose, expected) < 1e-4, "{pose:?} {expected:?}");
    }
    for curve in path.legs.iter().flat_map(|leg| &leg.curves) {
        assert!(curve.curvature.abs() * RADIUS < 1.0 + 1e-9);
    }
    // They take turns.
    for (one, next) in path.legs.iter().zip(path.legs.iter().skip(1)) {
        assert_ne!(one.is_reverse, next.is_reverse);
    }
}

#[test]
fn it_gets_from_every_room_to_every_other() {
    let plan = FloorPlan::office().unwrap();
    let rooms = [
        pose(3.0, 2.5, 0.0),
        pose(3.7, 9.0, 90.0),
        pose(3.0, 13.5, 200.0),
        pose(8.0, 3.5, 45.0),
        pose(7.5, 9.5, 180.0),
        pose(8.0, 12.5, -90.0),
    ];
    for from in &rooms {
        for to in rooms.iter().filter(|to| *to != from) {
            let path = planner().plan(&OFFICE, from, to).unwrap();
            check(&path, &plan, from, to);
        }
    }
}

#[test]
fn it_parks_between_two_cars() {
    let plan = FloorPlan::from_toml(STREET).unwrap();
    let map = map_of(&plan);
    let (from, to) = (pose(1.2, 0.6, 90.0), pose(0.36, 2.48, 90.0));
    for (from, to) in [(from, to), (to, from)] {
        let path = planner().plan(&map, &from, &to).unwrap();
        check(&path, &plan, &from, &to);
        assert!(path.legs.iter().any(|leg| leg.is_reverse));
    }
}

#[test]
fn it_turns_around_in_a_corridor() {
    // The corridor is 1.8 m wide, and the circle of the car 1.8 m for the middle of its rear axle alone.
    let (from, to) = (pose(5.5, 6.5, 90.0), pose(5.5, 6.5, -90.0));
    let path = planner().plan(&OFFICE, &from, &to).unwrap();
    check(&path, &FloorPlan::office().unwrap(), &from, &to);
}

#[test]
fn it_says_soon_that_there_is_no_way() {
    let closed = |south, north, west, east| {
        let corners = [[south, west], [south, east], [north, east], [north, west]];
        Zone::new(corners.map(Vector2::from).to_vec(), Rule::Closed).unwrap()
    };
    let (from, to) = (pose(5.5, 1.0, 90.0), pose(5.5, 9.0, 90.0));
    // Right across the corridor.
    let planner_with = |zone| planner().with_layers(vec![Arc::new(zone)]);
    let refused = planner_with(closed(4.0, 7.0, 4.0, 5.0)).plan(&OFFICE, &from, &to);
    assert!(matches!(refused, Err(RouteError::NoWay)), "{refused:?}");
    // A small robot could go there, but this car turns as a truck.
    let truck = CarConfig {
        turning_radius: Length::new::<meter>(12.0),
        most_tries: 1_000,
        ..config()
    };
    let refused = CarPlanner::new(&truck)
        .unwrap()
        .plan(&OFFICE, &from, &pose(3.0, 1.0, 180.0));
    assert!(matches!(refused, Err(RouteError::TooHard)), "{refused:?}");
}

#[test]
fn a_car_that_starts_beside_a_wall_gets_away() {
    let plan = FloorPlan::office().unwrap();
    // 2 cm from the wall, which is at 4.6 m. It would keep 5 cm anywhere else.
    let (from, to) = (pose(4.77, 5.5, 90.0), pose(5.5, 9.0, 90.0));
    let path = planner().plan(&OFFICE, &from, &to).unwrap();
    check(&path, &plan, &from, &to);
    let in_the_wall = planner().plan(&OFFICE, &pose(4.5, 5.5, 90.0), &to);
    assert!(matches!(in_the_wall, Err(RouteError::StartTaken)), "{in_the_wall:?}");
    let back = planner().plan(&OFFICE, &to, &from);
    assert!(matches!(back, Err(RouteError::GoalTaken)), "{back:?}");
}

#[test]
fn it_keeps_out_of_closed_zones() {
    let plan = FloorPlan::office().unwrap();
    let corners = [[5.5, 4.0], [5.5, 5.0], [6.4, 5.0], [6.4, 4.0]].map(Vector2::from);
    let zone = Zone::new(corners.to_vec(), Rule::Closed).unwrap();
    let (from, to) = (pose(5.7, 1.0, 90.0), pose(5.7, 8.0, 90.0));
    let path = planner()
        .with_layers(vec![Arc::new(zone)])
        .plan(&OFFICE, &from, &to)
        .unwrap();
    check(&path, &plan, &from, &to);
    let side = Length::new::<centimeter>(SIZE[2]).get::<meter>();
    for pose in path.poses(Length::new::<centimeter>(1.0)) {
        let place = position(&pose);
        assert!(!(4.0..5.0).contains(&place.y) || place.x < 5.5 - side, "{place:?}");
    }
}

#[test]
fn a_law_of_orientate_follows_the_path() {
    let plan = FloorPlan::from_toml(STREET).unwrap();
    let scene = Scene::new(plan.clone());
    let [front, rear, side] = SIZE.map(Length::new::<centimeter>);
    let path = planner()
        .plan(&map_of(&plan), &pose(1.2, 0.6, 90.0), &pose(0.36, 2.48, 90.0))
        .unwrap();
    // It starts 2 cm off the path, and 3 degrees.
    let (mut place, mut heading) = (Vector2::new(1.22, 0.6), 93.0_f64.to_radians());
    let mut law = LineOfSight::new(0.15).unwrap();
    let (speed, time_step) = (0.2, 0.01);
    for leg in &path.legs {
        let turned = if leg.is_reverse { TAU / 2.0 } else { 0.0 };
        for curve in &leg.curves {
            while !curve.is_done_at(place) {
                let course = heading + turned;
                let velocity = Vector2::new(libm::cos(course), libm::sin(course)) * speed;
                let state = PathState::new(&VehicleState::new(place, velocity), curve).unwrap();
                let wanted = law.update(&state, time_step).unwrap();
                let off = libm::remainder(wanted.course - course, TAU);
                // The car can turn a little tighter than it was told to plan.
                let turn_rate = (wanted.course_rate + 4.0 * off).clamp(-speed / 0.8, speed / 0.8);
                heading += turn_rate * time_step;
                place += velocity * time_step;
                let pose = PlanarPose {
                    heading: Angle::new::<radian>(heading),
                    ..pose(place.x, place.y, 0.0)
                };
                assert!(
                    !scene.is_touched_by_box(front, rear, side, &pose).unwrap(),
                    "at {pose:?}"
                );
            }
        }
    }
    let off = (place - Vector2::new(0.36, 2.48)).norm();
    assert!(off < 0.02, "{off}");
}

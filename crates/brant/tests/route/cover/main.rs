//! Whether a robot gets over a whole floor.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::sync::{Arc, LazyLock};

use brant::map::{GridConfig, OccupancyGrid, ScanPoints};
use brant::route::{
    Coverage, Guide, GuideConfig, Job, JobProgress, Lane, RobotShape, RouteError, Rule, Speeds, Stop, Traffic, Zone,
};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Seen, position};
use strapdown::PlanarPose;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::{centimeter, meter};
use strapdown_physics::Seed;

/// A room of 4 by 5 m with a table in it, and a cupboard at a wall.
const ROOM: &str = r#"
name = "room"
way = [[1.0, 4.0], [3.2, 4.0], [3.2, 1.0], [0.6, 1.0], [0.6, 0.6]]
walls = [
    [[0.0, 0.0], [4.0, 0.0], [4.0, 5.0], [0.0, 5.0], [0.0, 0.0]],
    [[1.6, 2.0], [2.4, 2.0], [2.4, 3.2], [1.6, 3.2], [1.6, 2.0]],
    [[4.0, 1.0], [3.5, 1.0], [3.5, 2.2], [4.0, 2.2]],
]

[start]
north = 0.6
east = 0.6
heading_deg = 0.0
"#;
const START: [f64; 2] = [0.6, 0.6];
/// The robot is this far from every wall when it keeps the room that it must: its radius and 5 cm, in metres.
const NEAREST: f64 = 0.17;

fn room() -> FloorPlan {
    FloorPlan::from_toml(ROOM).unwrap()
}

fn seen(robot: &LidarRobot, seen: Seen) -> Option<(ScanPoints, PlanarPose)> {
    let Seen::Scan(scan) = seen else { return None };
    let points = ScanPoints::straighten(&scan.view(), &PlanarPose::default(), |time| robot.pose_at(time)).unwrap();
    let pose = robot.pose_at(points.taken_at());
    Some((points, pose))
}

/// A map of the room, made with where the robot truly was.
static MAP: LazyLock<OccupancyGrid> = LazyLock::new(|| {
    let mut robot = LidarRobot::new(room(), LidarConfig::small(), Seed::single(1)).unwrap();
    let mut map = OccupancyGrid::new(GridConfig::default()).unwrap();
    for place in room().way() {
        for scan in robot.drive_to(*place).unwrap() {
            if let Some((points, pose)) = seen(&robot, scan) {
                map.add(&points, &pose).unwrap();
            }
        }
    }
    map
});

fn guide() -> Guide {
    let config = GuideConfig {
        margin: Length::new::<centimeter>(10.0),
        ..GuideConfig::new(LidarRobot::radius())
    };
    Guide::new(&MAP, config).unwrap()
}

fn floor(guide: &Guide) -> Coverage {
    Coverage::new(guide, Length::new::<centimeter>(20.0), START.into()).unwrap()
}

/// How far a place is from the nearest wall, in metres.
fn room_at(place: Vector2<f64>) -> f64 {
    let room = room();
    let to_wall = room.walls().iter().map(|wall| {
        let along = wall.to - wall.from;
        let part = ((place - wall.from).dot(&along) / along.norm_squared()).clamp(0.0, 1.0);
        (place - wall.from - along * part).norm()
    });
    to_wall.fold(f64::INFINITY, f64::min)
}

/// Moves the tool in a straight line from stop to stop, as a robot that makes no mistake.
fn follow(floor: &mut Coverage, stops: &[Stop]) {
    for (from, to) in stops.iter().zip(stops.iter().skip(1)) {
        for step in 0..=100 {
            floor.pass(from.place.lerp(&to.place, f64::from(step) / 100.0));
        }
    }
}

#[test]
fn the_rows_lead_over_all_of_the_floor() {
    let mut floor = floor(&guide());
    assert!(floor.done().abs() < 1e-12);
    let stops = floor.stops(START.into()).unwrap();
    // The room has 20 m², less 1.6 m² of furniture and what is too near to a wall. A row is 15 cm wide.
    assert!((60..130).contains(&stops.len()), "{} stops", stops.len());
    for stop in &stops {
        let room = room_at(stop.place);
        assert!(room > NEAREST, "{room} m of room at {:?}", stop.place);
    }
    follow(&mut floor, &stops);
    assert!(floor.done() > 0.97, "{}", floor.done());
    // What is left are corners.
    let rest = floor.stops(START.into()).unwrap();
    assert!(rest.len() < 8, "{} stops", rest.len());
}

#[test]
fn a_row_begins_with_the_robot_pointing_along_it() {
    let stops = floor(&guide()).stops(START.into()).unwrap();
    // The two ends of a row say the same, and the next row goes the other way or begins elsewhere.
    let is_row = |from: &Stop, to: &Stop| {
        let (along, heading) = (to.place - from.place, from.heading.unwrap_or_default().get::<radian>());
        let ahead = Vector2::new(heading.cos(), heading.sin()).dot(&along);
        from.heading.is_some() && from.heading == to.heading && ahead > 0.999 * along.norm() && ahead > 0.5
    };
    let rows = stops
        .iter()
        .zip(stops.iter().skip(1))
        .filter(|(from, to)| is_row(from, to));
    let length: f64 = rows.clone().map(|(from, to)| (to.place - from.place).norm()).sum();
    // 17 m² in rows of 15 cm are 113 m.
    assert!(rows.count() > 20 && (90.0..125.0).contains(&length), "{length} m");
}

#[test]
fn what_the_tool_has_been_over_is_not_done_again() {
    let mut floor = floor(&guide());
    let all = floor.stops(START.into()).unwrap();
    let (first, rest) = all.split_at(all.len() / 2);
    follow(&mut floor, first);
    let done = floor.done();
    assert!((0.3..0.7).contains(&done), "{done}");
    let left = floor.left().count();
    let again = floor.stops(first.last().unwrap().place).unwrap();
    assert!(again.len() <= rest.len() + 8, "{} for {}", again.len(), rest.len());
    follow(&mut floor, &again);
    assert!(
        floor.done() > 0.97 && floor.left().count() < left / 10,
        "{}",
        floor.done()
    );
}

#[test]
fn it_keeps_out_of_a_closed_zone() {
    let corners = [[0.0, 3.4], [4.0, 3.4], [4.0, 5.0], [0.0, 5.0]].map(Vector2::from);
    let zone = Zone::new(corners.to_vec(), Rule::Closed).unwrap();
    let guide = guide().with_layers(vec![Arc::new(zone)]);
    let floor = floor(&guide);
    let stops = floor.stops(START.into()).unwrap();
    assert!(stops.len() > 20, "{} stops", stops.len());
    for stop in stops {
        assert!(stop.place.y < 3.4 - NEAREST, "{:?}", stop.place);
    }
    // The tool reaches 10 cm farther than the middle of the robot gets.
    assert!(floor.left().all(|place| place.y < 3.4 - NEAREST + 0.1));
}

#[test]
fn a_tool_that_makes_no_sense_is_refused() {
    let guide = guide();
    for width in [0.0, -0.2, f64::NAN, 0.4, 0.07] {
        let floor = Coverage::new(&guide, Length::new::<meter>(width), START.into());
        assert!(matches!(floor, Err(RouteError::Number(_))), "{width} m");
    }
    let brush = Length::new::<meter>(0.2);
    for start in [[2.0, 2.6], [9.0, 9.0], [f64::NAN, 1.0]] {
        let floor = Coverage::new(&guide, brush, start.into());
        assert!(matches!(floor, Err(RouteError::StartTaken)), "{start:?}");
    }
}

/// It would plan rows that the guide then doesn't drive.
#[test]
fn a_guide_with_lanes_is_refused() {
    let lane = Lane::new(
        vec![[0.6, 0.6].into(), [3.0, 0.6].into()],
        Length::new::<meter>(0.5),
        Traffic::OneWay,
    );
    let guide = guide().with_lanes(vec![lane.unwrap()]);
    let floor = Coverage::new(&guide, Length::new::<centimeter>(20.0), START.into());
    assert!(matches!(floor, Err(RouteError::Number(_))));
}

/// No stops means that nothing is left, and never that the robot stands where it doesn't fit.
#[test]
fn a_robot_that_does_not_fit_where_it_is_hears_so() {
    let floor = floor(&guide());
    for from in [[0.02, 1.0], [2.0, 2.6], [9.0, 9.0]] {
        assert!(
            matches!(floor.stops(from.into()), Err(RouteError::StartTaken)),
            "{from:?}"
        );
    }
}

/// Of a tool that goes along a line, a cell is only done if all of it was under the tool.
#[test]
fn a_cell_that_the_tool_only_touches_is_left() {
    let mut floor = floor(&guide());
    let is_left = |floor: &Coverage, north: f64| {
        let mut near = floor
            .left()
            .filter(|place| (place - Vector2::new(north, 2.5)).amax() < 0.026);
        near.next().is_some()
    };
    let middle = floor
        .left()
        .map(|place| place.x)
        .min_by(|one, other| (one - 1.0).abs().total_cmp(&(other - 1.0).abs()));
    let middle = middle.unwrap();
    for step in 0..=100 {
        floor.pass(Vector2::new(middle, 1.5 + 0.02 * f64::from(step)));
    }
    for cells in [-1.0, 0.0, 1.0] {
        assert!(!is_left(&floor, middle + 0.05 * cells), "{cells}");
    }
    // Their middles were just under it, 10 cm away.
    for cells in [-2.0, 2.0] {
        assert!(is_left(&floor, middle + 0.05 * cells), "{cells}");
    }
}

/// 40 cm long and 24 cm wide. At the end of a row, its front points at the wall.
#[test]
fn a_long_robot_gets_to_the_ends_of_its_rows() {
    let [front, rear, side] = [0.2, 0.2, 0.12].map(Length::new::<meter>);
    let config = GuideConfig {
        margin: Length::new::<centimeter>(10.0),
        ..GuideConfig::new(RobotShape::Box { front, rear, side })
    };
    let guide = Guide::new(&MAP, config).unwrap();
    let mut robot = LidarRobot::new(room(), LidarConfig::small(), Seed::single(2)).unwrap();
    let floor = floor(&guide);
    let stops = floor.stops(START.into()).unwrap();
    assert!(stops.len() > 40);
    // The first few rows will do.
    let mut job = Job::new(guide, stops.into_iter().take(16).collect()).unwrap();
    let (mut speeds, mut progress) = (Speeds::default(), JobProgress::Waiting);
    while progress != JobProgress::Done {
        for scan in robot.go(speeds.forward, speeds.turn_rate).unwrap() {
            let Some((points, pose)) = seen(&robot, scan) else {
                continue;
            };
            progress = job.step(&points, &pose).unwrap();
            assert!(!matches!(progress, JobProgress::GaveUp(..)), "{progress:?}");
            if matches!(progress, JobProgress::At(_)) {
                job.carry_on();
            }
            speeds = progress.speeds();
        }
        let is_touched = robot.scene().is_touched_by_box(front, rear, side, &robot.pose());
        assert!(!is_touched.unwrap(), "at {:?}", robot.pose());
        assert!(robot.now().as_seconds() < 900.0);
    }
}

#[test]
fn a_robot_sweeps_the_room_and_touches_nothing() {
    let mut robot = LidarRobot::new(room(), LidarConfig::small(), Seed::single(2)).unwrap();
    let guide = guide();
    let mut floor = floor(&guide);
    let mut job = Job::new(guide, floor.stops(START.into()).unwrap()).unwrap();
    let (mut speeds, mut progress) = (Speeds::default(), JobProgress::Waiting);
    while progress != JobProgress::Done {
        for scan in robot.go(speeds.forward, speeds.turn_rate).unwrap() {
            let Some((points, pose)) = seen(&robot, scan) else {
                continue;
            };
            floor.pass(position(&pose));
            progress = job.step(&points, &pose).unwrap();
            assert!(!matches!(progress, JobProgress::GaveUp(..)), "{progress:?}");
            if matches!(progress, JobProgress::At(_)) {
                job.carry_on();
            }
            speeds = progress.speeds();
        }
        assert!(!robot.is_at_a_wall().unwrap(), "at {:?}", robot.pose());
        assert!(robot.now().as_seconds() < 900.0, "{} done", floor.done());
    }
    assert!(floor.done() > 0.95, "{}", floor.done());
}

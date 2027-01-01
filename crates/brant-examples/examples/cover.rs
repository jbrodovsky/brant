//! A robot sweeps the whole floor of a room with a brush of 20 cm, around a table and a cupboard.

use std::io::{Write, stdout};

use brant::map::{Cell, GridConfig, OccupancyGrid, ScanPoints};
use brant::route::{Coverage, Guide, GuideConfig, Job, JobProgress, Speeds};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Scan, Seen, position};
use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::{ExampleResult, wants_figure};
use strapdown::PlanarPose;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::centimeter;
use strapdown_physics::Seed;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/// The points of a scan. To keep this short, the robot knows where it is.
fn points(scan: &Scan, robot: &LidarRobot) -> Result<(ScanPoints, PlanarPose)> {
    let points = ScanPoints::straighten(&scan.view(), &PlanarPose::default(), |time| robot.pose_at(time))?;
    let pose = robot.pose_at(points.taken_at());
    Ok((points, pose))
}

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

/// Somebody steers the robot around the table once.
fn map(room: &FloorPlan) -> Result<OccupancyGrid> {
    let mut robot = LidarRobot::new(room.clone(), LidarConfig::small(), Seed::single(1))?;
    let mut map = OccupancyGrid::new(GridConfig::default())?;
    for place in room.way() {
        for seen in robot.drive_to(*place)? {
            if let Seen::Scan(scan) = seen {
                let (points, pose) = points(&scan, &robot)?;
                map.add(&points, &pose)?;
            }
        }
    }
    Ok(map)
}

/// Drives a job to its end, and gives how many stops the robot didn't get to.
fn drive(robot: &mut LidarRobot, job: &mut Job, floor: &mut Coverage) -> Result<usize> {
    let mut speeds = Speeds::default();
    let (mut progress, mut given_up) = (JobProgress::Waiting, 0_usize);
    while progress != JobProgress::Done {
        for seen in robot.go(speeds.forward, speeds.turn_rate)? {
            let Seen::Scan(scan) = seen else { continue };
            let (points, pose) = points(&scan, robot)?;
            // --8<-- [start:step]
            floor.pass(position(&pose));
            progress = job.step(&points, &pose)?;
            if matches!(progress, JobProgress::At(_) | JobProgress::GaveUp(..)) {
                job.carry_on();
            }
            speeds = progress.speeds();
            // --8<-- [end:step]
            if matches!(progress, JobProgress::GaveUp(..)) {
                given_up = given_up.saturating_add(1);
            }
        }
        if robot.is_at_a_wall()? {
            return Err("it touched something".into());
        }
    }
    Ok(given_up)
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let room = FloorPlan::from_toml(ROOM)?;
    let map = map(&room)?;
    let mut robot = LidarRobot::new(room, LidarConfig::small(), Seed::single(2))?;
    // --8<-- [start:stops]
    let config = GuideConfig {
        // It may drive nearer to the furniture than a robot that only passes by.
        margin: Length::new::<centimeter>(10.0),
        ..GuideConfig::new(LidarRobot::radius())
    };
    let guide = Guide::new(&map, config)?;
    let brush = Length::new::<centimeter>(20.0);
    let start = position(&robot.pose());
    let mut floor = Coverage::new(&guide, brush, start)?;
    // --8<-- [end:stops]
    writeln!(
        out,
        "{:>5}{:>8}{:>11}{:>8}{:>9}",
        "round", "stops", "given up", "done", "time"
    )?;
    for round in 1..=3 {
        // --8<-- [start:round]
        let stops = floor.stops(position(&robot.pose()))?;
        // --8<-- [end:round]
        if stops.is_empty() {
            break;
        }
        let count = stops.len();
        let mut job = Job::new(guide.clone(), stops)?;
        let given_up = drive(&mut robot, &mut job, &mut floor)?;
        let (done, seconds) = (100.0 * floor.done(), robot.now().as_seconds());
        writeln!(out, "{round:>5}{count:>8}{given_up:>11}{done:>6.1} %{seconds:>7.0} s")?;
    }
    let way: Vec<_> = robot.way().collect();
    let steps = way.iter().zip(way.iter().skip(1));
    let length: f64 = steps.map(|(from, to)| (to - from).norm()).sum();
    writeln!(out, "drove {length:.0} m")?;
    if wants_figure() {
        writeln!(out, "wrote {}", figure(&map, way, &floor).save("cover")?.display())?;
    }
    Ok(())
}

fn figure(map: &OccupancyGrid, way: Vec<Vector2<f64>>, floor: &Coverage) -> Figure {
    let drawn = |point: Vector2<f64>| (point.y, point.x);
    let taken = map.cells().filter(|(_, cell)| *cell == Cell::Taken);
    Figure::new("east (m)", "north (m)")
        .equal_axes()
        .legend(Corner::LowerRight)
        .small_dots("its map", Color::Grey, taken.map(|(middle, _)| drawn(middle)))
        .line("the robot", Color::Blue, way.into_iter().map(drawn))
        .small_dots("left out", Color::Orange, floor.left().map(drawn))
}

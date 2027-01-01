//! A robot drives from room to room through a corridor with two one-way lanes.

use std::io::{Write, stdout};

use brant::map::{Cell, GridConfig, OccupancyGrid, ScanPoints};
use brant::route::{Guide, GuideConfig, Lane, Progress, Traffic};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Scan, Seen};
use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::{ExampleResult, wants_figure};
use strapdown::PlanarPose;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::centimeter;
use strapdown_physics::Seed;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/// A place in each of the six rooms, north and east in metres.
const ROOMS: [[f64; 2]; 6] = [[3.0, 13.5], [3.7, 8.0], [8.0, 12.5], [3.0, 2.5], [7.5, 9.5], [8.0, 3.5]];
/// The middle of the corridor, between the two lanes, and its walls.
const MIDDLE: f64 = 5.5;
const CORRIDOR: std::ops::Range<f64> = 4.6..6.4;

// --8<-- [start:guide]
/// Everybody keeps to the right: to the east along the southern wall, and to the west along the northern one.
fn guide(map: &OccupancyGrid) -> Result<Guide> {
    let lane = |from: [f64; 2], to: [f64; 2]| {
        let width = Length::new::<centimeter>(80.0);
        Lane::new(vec![from.into(), to.into()], width, Traffic::OneWay)
    };
    let lanes = vec![lane([5.05, 0.5], [5.05, 15.5])?, lane([5.95, 15.5], [5.95, 0.5])?];
    let config = GuideConfig::new(Length::new::<centimeter>(12.0));
    Ok(Guide::new(map, config)?.with_lanes(lanes))
}
// --8<-- [end:guide]

/// The points of a scan. To keep this short, the robot knows where it is.
fn points(scan: &Scan, robot: &LidarRobot) -> Result<(ScanPoints, PlanarPose)> {
    let points = ScanPoints::straighten(&scan.view(), &PlanarPose::default(), |time| robot.pose_at(time))?;
    let pose = robot.pose_at(points.taken_at());
    Ok((points, pose))
}

fn map() -> Result<OccupancyGrid> {
    let office = FloorPlan::office()?;
    let mut robot = LidarRobot::new(office.clone(), LidarConfig::small(), Seed::single(1))?;
    let mut map = OccupancyGrid::new(GridConfig::default())?;
    for place in office.way() {
        for seen in robot.drive_to(*place)? {
            if let Seen::Scan(scan) = seen {
                let (points, pose) = points(&scan, &robot)?;
                map.add(&points, &pose)?;
            }
        }
    }
    Ok(map)
}

/// Drives to all rooms, and gives the way of the robot.
fn drive(mut guide: Guide) -> Result<Vec<Vector2<f64>>> {
    let mut robot = LidarRobot::new(FloorPlan::office()?, LidarConfig::small(), Seed::single(2))?;
    for room in ROOMS.map(Vector2::from) {
        guide.go_to(room, None)?;
        let mut progress = Progress::Waiting;
        while progress != Progress::Arrived {
            if let Progress::GaveUp(reason) = progress {
                return Err(format!("gave up: {reason:?}").into());
            }
            let speeds = progress.speeds();
            for seen in robot.go(speeds.forward, speeds.turn_rate)? {
                let Seen::Scan(scan) = seen else { continue };
                let (points, pose) = points(&scan, &robot)?;
                progress = guide.step(&points, &pose)?;
            }
            if robot.is_at_a_wall()? {
                return Err("it touched something".into());
            }
        }
    }
    Ok(robot.way().collect())
}

/// How many metres along the corridor the robot drove on the right side, and on the wrong one.
fn sides(way: &[Vector2<f64>]) -> (f64, f64) {
    let steps = way.iter().zip(way.iter().skip(1));
    let along = steps.filter(|(from, _)| CORRIDOR.contains(&from.x));
    along.fold((0.0, 0.0), |(right, wrong), (from, to)| {
        let east = to.y - from.y;
        if (east > 0.0) == (from.x < MIDDLE) {
            (right + east.abs(), wrong)
        } else {
            (right, wrong + east.abs())
        }
    })
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let map = map()?;
    let free = Guide::new(&map, GuideConfig::new(Length::new::<centimeter>(12.0)))?;
    let ways = [("with lanes", drive(guide(&map)?)?), ("without", drive(free)?)];
    writeln!(
        out,
        "{:>12}{:>12}{:>26}{:>13}",
        "", "way (m)", "right side of corridor", "wrong side"
    )?;
    for (name, way) in &ways {
        let length: f64 = way
            .iter()
            .zip(way.iter().skip(1))
            .map(|(from, to)| (to - from).norm())
            .sum();
        let (right, wrong) = sides(way);
        writeln!(out, "{name:>12}{length:>12.1}{right:>26.1}{wrong:>13.1}")?;
    }
    if wants_figure() {
        writeln!(out, "wrote {}", figure(&map, &ways).save("lanes")?.display())?;
    }
    Ok(())
}

fn figure(map: &OccupancyGrid, [(_, with), (_, without)]: &[(&str, Vec<Vector2<f64>>); 2]) -> Figure {
    let drawn = |point: &Vector2<f64>| (point.y, point.x);
    let taken: Vec<_> = map
        .cells()
        .filter(|(_, cell)| *cell == Cell::Taken)
        .map(|(middle, _)| middle)
        .collect();
    Figure::new("east (m)", "north (m)")
        .equal_axes()
        .legend(Corner::LowerRight)
        .small_dots("its map", Color::Grey, taken.iter().map(drawn))
        .line("without lanes", Color::Orange, without.iter().map(drawn))
        .line("with lanes", Color::Blue, with.iter().map(drawn))
}

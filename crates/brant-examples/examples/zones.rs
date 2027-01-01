//! A long robot drives through an office. One part of the corridor is closed, and in another it has to be slow.

use std::io::{Write, stdout};
use std::sync::Arc;

use brant::map::{Cell, GridConfig, OccupancyGrid, ScanPoints};
use brant::route::{Guide, GuideConfig, Progress, RobotShape, Rule, Speeds, Zone};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Scan, Seen};
use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::{ExampleResult, wants_figure};
use strapdown::PlanarPose;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::{Length, Velocity};
use strapdown::uom::si::length::centimeter;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown_physics::Seed;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/// A place in each of the six rooms, north and east in metres.
const ROOMS: [[f64; 2]; 6] = [[3.0, 2.5], [3.7, 8.0], [3.0, 13.5], [8.0, 12.5], [7.5, 9.5], [8.0, 3.5]];
/// South-west and north-east corners.
const CLOSED: [[f64; 2]; 2] = [[5.5, 5.0], [6.4, 7.0]];
const SLOW: [[f64; 2]; 2] = [[4.6, 10.0], [6.4, 12.0]];

const fn corners([[south, west], [north, east]]: [[f64; 2]; 2]) -> [[f64; 2]; 4] {
    [[south, west], [south, east], [north, east], [north, west]]
}

// --8<-- [start:guide]
/// 70 cm long and 40 cm wide, with its driven wheels nearer to the front.
fn shape() -> RobotShape {
    let centimeters = Length::new::<centimeter>;
    RobotShape::Box {
        front: centimeters(25.0),
        rear: centimeters(45.0),
        side: centimeters(20.0),
    }
}

fn guide(map: &OccupancyGrid) -> Result<Guide> {
    let slowly = Rule::AtMost(Velocity::new::<meter_per_second>(0.2));
    let closed = Zone::new(corners(CLOSED).map(Vector2::from).to_vec(), Rule::Closed)?;
    let slow = Zone::new(corners(SLOW).map(Vector2::from).to_vec(), slowly)?;
    let guide = Guide::new(map, GuideConfig::new(shape()))?;
    Ok(guide.with_layers(vec![Arc::new(closed), Arc::new(slow)]))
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

/// Drives to a room, and says how it ended and whether the robot touched something.
fn drive_to(room: Vector2<f64>, robot: &mut LidarRobot, guide: &mut Guide) -> Result<(Progress, bool)> {
    let RobotShape::Box { front, rear, side } = shape() else {
        return Err("the robot is a box".into());
    };
    guide.go_to(room, None)?;
    let (mut progress, mut touched) = (Progress::Waiting, false);
    while !matches!(progress, Progress::Arrived | Progress::GaveUp(_)) {
        let speeds: Speeds = progress.speeds();
        for seen in robot.go(speeds.forward, speeds.turn_rate)? {
            let Seen::Scan(scan) = seen else { continue };
            let (points, pose) = points(&scan, robot)?;
            progress = guide.step(&points, &pose)?;
        }
        touched |= robot.scene().is_touched_by_box(front, rear, side, &robot.pose())?;
    }
    Ok((progress, touched))
}

/// Whether a place is in a box, and at least 5 cm from its edge: as much as a cell of the map.
fn is_in([[south, west], [north, east]]: [[f64; 2]; 2], place: Vector2<f64>) -> bool {
    (south + 0.05..north - 0.05).contains(&place.x) && (west + 0.05..east - 0.05).contains(&place.y)
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let map = map()?;
    let mut robot = LidarRobot::new(FloorPlan::office()?, LidarConfig::small(), Seed::single(2))?;
    let mut guide = guide(&map)?;
    for room in ROOMS.map(Vector2::from) {
        let (progress, touched) = drive_to(room, &mut robot, &mut guide)?;
        writeln!(
            out,
            "{:4.0} s: {}, touched {}",
            robot.now().as_seconds(),
            if progress == Progress::Arrived {
                "arrived"
            } else {
                "gave up"
            },
            if touched { "something" } else { "nothing" },
        )?;
    }
    let way: Vec<_> = robot.way().collect();
    // The robot is looked at every 10 ms.
    let steps = way.iter().zip(way.iter().skip(1));
    let speeds = steps.map(|(from, to)| (*to, 100.0 * (to - from).norm()));
    let (slow, elsewhere): (Vec<_>, Vec<_>) = speeds.partition(|(place, _)| is_in(SLOW, *place));
    for (name, speeds) in [("in the slow zone", slow), ("elsewhere", elsewhere)] {
        let fastest = speeds.iter().map(|(_, speed)| *speed).fold(0.0, f64::max);
        writeln!(out, "fastest {name}: {fastest:.2} m/s")?;
    }
    if wants_figure() {
        writeln!(out, "wrote {}", figure(&map, way).save("zones")?.display())?;
    }
    Ok(())
}

fn figure(map: &OccupancyGrid, way: Vec<Vector2<f64>>) -> Figure {
    let drawn = |point: Vector2<f64>| (point.y, point.x);
    let around = |zone| {
        let corners = corners(zone).map(|corner| drawn(corner.into()));
        corners.into_iter().cycle().take(5)
    };
    let taken = map.cells().filter(|(_, cell)| *cell == Cell::Taken);
    Figure::new("east (m)", "north (m)")
        .equal_axes()
        .legend(Corner::LowerRight)
        .small_dots("its map", Color::Grey, taken.map(|(middle, _)| drawn(middle)))
        .line("the robot", Color::Blue, way.into_iter().map(drawn))
        .line("closed", Color::Orange, around(CLOSED))
        .dashed("at most 0.2 m/s", Color::Orange, around(SLOW))
}

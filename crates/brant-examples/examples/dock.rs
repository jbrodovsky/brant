//! A robot drives onto its charger by the shape that its lidar sees, though it is 5 cm wrong about where it is.

use std::io::{Write, stdout};

use brant::map::{GridConfig, OccupancyGrid, ScanPoints};
use brant::route::{DockConfig, DockProgress, DockShape, DockWay, Docking, Guide, GuideConfig};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Scan, Seen, Wall, position};
use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::{ExampleResult, wants_figure};
use strapdown::PlanarPose;
use strapdown::nalgebra::{Rotation2, Vector2};
use strapdown::uom::si::angle::{degree, radian};
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown_physics::Seed;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/// A room of 4 by 5 m.
const ROOM: &str = r#"
name = "room"
way = [[1.0, 4.0], [3.0, 4.0], [3.0, 1.5], [1.0, 1.5], [1.0, 4.0]]
walls = [[[0.0, 0.0], [4.0, 0.0], [4.0, 5.0], [0.0, 5.0], [0.0, 0.0]]]

[start]
north = 1.0
east = 4.0
heading_deg = 0.0
"#;

// --8<-- [start:shape]
/// What the lidar sees of the charger, from the robot that stands on it: a plate of 30 cm, 15 cm ahead of its middle, with two
/// wings. Ahead and to the right, in metres.
const SHAPE: [[f64; 2]; 4] = [[0.05, -0.25], [0.15, -0.15], [0.15, 0.15], [0.05, 0.25]];

/// The robot stands at the west wall, and looks at it.
fn dock() -> PlanarPose {
    PlanarPose {
        north: Length::new::<meter>(2.0),
        east: Length::new::<meter>(0.45),
        heading: Angle::new::<degree>(270.0),
    }
}
// --8<-- [end:shape]

/// A point that is given as seen from the docked robot, on the map.
fn on_map(corner: [f64; 2]) -> Vector2<f64> {
    Rotation2::new(dock().heading.get::<radian>()) * Vector2::from(corner) + position(&dock())
}

/// The room with the charger in it.
fn room() -> Result<FloorPlan> {
    let plain = FloorPlan::from_toml(ROOM)?;
    let corners = SHAPE.map(on_map);
    let sides = corners.iter().zip(corners.iter().skip(1));
    let charger = sides.map(|(from, to)| Wall { from: *from, to: *to });
    let walls = plain.walls().iter().copied().chain(charger).collect();
    Ok(FloorPlan::new("room", plain.start(), walls)?.with_way(plain.way().to_vec())?)
}

/// The points of a scan, and where the robot truly was.
fn points(scan: &Scan, robot: &LidarRobot) -> Result<(ScanPoints, PlanarPose)> {
    let points = ScanPoints::straighten(&scan.view(), &PlanarPose::default(), |time| robot.pose_at(time))?;
    let pose = robot.pose_at(points.taken_at());
    Ok((points, pose))
}

/// Somebody steers the robot through the room once.
fn map() -> Result<OccupancyGrid> {
    let mut robot = LidarRobot::new(room()?, LidarConfig::small(), Seed::single(1))?;
    let mut map = OccupancyGrid::new(GridConfig::default())?;
    for place in room()?.way() {
        for seen in robot.drive_to(*place)? {
            if let Seen::Scan(scan) = seen {
                let (points, pose) = points(&scan, &robot)?;
                map.add(&points, &pose)?;
            }
        }
    }
    Ok(map)
}

/// Where the robot thinks it is: 5 cm and 1.5° off, as after a long drive.
fn believed(truly: &PlanarPose) -> PlanarPose {
    PlanarPose {
        north: truly.north + Length::new::<centimeter>(4.0),
        east: truly.east - Length::new::<centimeter>(3.0),
        heading: truly.heading + Angle::new::<degree>(1.5),
    }
}

/// Docks, and gives the way of the robot.
fn drive(mut docking: Docking) -> Result<Vec<Vector2<f64>>> {
    let mut robot = LidarRobot::new(room()?, LidarConfig::small(), Seed::single(3))?;
    let mut progress = DockProgress::Waiting;
    while progress != DockProgress::Docked {
        if let DockProgress::GaveUp(reason) = progress {
            return Err(format!("gave up: {reason:?}").into());
        }
        let speeds = progress.speeds();
        for seen in robot.go(speeds.forward, speeds.turn_rate)? {
            let Seen::Scan(scan) = seen else { continue };
            let (points, truly) = points(&scan, &robot)?;
            // --8<-- [start:step]
            progress = docking.step(&points, &believed(&truly))?;
            // --8<-- [end:step]
        }
        if robot.is_at_a_wall()? {
            return Err("it touched something".into());
        }
    }
    Ok(robot.way().collect())
}

/// How far the end of a way is beside the middle line of the charger, in centimetres.
fn beside(way: &[Vector2<f64>]) -> f64 {
    let end = way.last().copied().unwrap_or_default();
    let from_dock = Rotation2::new(-dock().heading.get::<radian>()) * (end - position(&dock()));
    from_dock.y * 100.0
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let map = map()?;
    // --8<-- [start:docking]
    let guide = Guide::new(&map, GuideConfig::new(LidarRobot::radius()))?;
    let shape = DockShape::new(SHAPE.map(Vector2::from).to_vec())?;
    let docking = Docking::new(guide.clone(), dock(), DockConfig::new(DockWay::DriveOn))?.with_shape(shape);
    // --8<-- [end:docking]
    let blind = Docking::new(guide, dock(), DockConfig::new(DockWay::DriveOn))?;
    let ways = [("by its shape", drive(docking)?), ("by the map alone", drive(blind)?)];
    for (name, way) in &ways {
        writeln!(
            out,
            "{name:>17}: {:4.1} cm beside the middle of the charger",
            beside(way).abs()
        )?;
    }
    if wants_figure() {
        writeln!(out, "wrote {}", figure(&ways).save("dock")?.display())?;
    }
    Ok(())
}

fn figure([(_, seeing), (_, blind)]: &[(&str, Vec<Vector2<f64>>); 2]) -> Figure {
    let drawn = |point: &Vector2<f64>| (point.y, point.x);
    let is_near = |point: &&Vector2<f64>| (*point - position(&dock())).norm() < 1.0;
    let charger = SHAPE.map(on_map);
    let middle = [on_map([-0.9, 0.0]), on_map([0.15, 0.0])];
    Figure::new("east (m)", "north (m)")
        .equal_axes()
        .legend(Corner::UpperRight)
        .line("the charger", Color::Grey, charger.iter().map(drawn))
        .line("its middle line", Color::Grey, middle.iter().map(drawn))
        .line(
            "by the map alone",
            Color::Orange,
            blind.iter().filter(is_near).map(drawn),
        )
        .line("by its shape", Color::Blue, seeing.iter().filter(is_near).map(drawn))
}

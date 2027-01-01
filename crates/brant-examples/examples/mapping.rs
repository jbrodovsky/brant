//! A robot drives through an office and makes a map of it.

use std::io::{Write, stdout};

use brant::map::{Cell, GridConfig, OccupancyGrid, ScanPoints};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Seen};
use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::{ExampleResult, wants_figure};
use strapdown::PlanarPose;
use strapdown::nalgebra::Vector2;
use strapdown_physics::Seed;

/// North is up in a figure.
fn drawn(point: Vector2<f64>) -> (f64, f64) {
    (point.y, point.x)
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let plan = FloorPlan::office()?;
    let mut robot = LidarRobot::new(plan.clone(), LidarConfig::small(), Seed::single(1))?;
    // --8<-- [start:map]
    let mut map = OccupancyGrid::new(GridConfig::default())?;
    let lidar_on_robot = PlanarPose::default();
    for place in plan.way() {
        for seen in robot.drive_to(*place)? {
            let Seen::Scan(scan) = seen else { continue };
            let points = ScanPoints::straighten(&scan.view(), &lidar_on_robot, |time| robot.pose_at(time))?;
            map.add(&points, &robot.pose_at(points.taken_at()))?;
        }
    }
    // --8<-- [end:map]
    let count = |kind| map.cells().filter(|(_, cell)| *cell == kind).count();
    writeln!(out, "after {:.0} s, the map has", robot.now().as_seconds())?;
    writeln!(out, "{:6} cells that are free", count(Cell::Free))?;
    writeln!(out, "{:6} cells that are taken", count(Cell::Taken))?;
    // --8<-- [start:save]
    let path = std::env::temp_dir().join("office.yaml");
    map.save(&path)?;
    // --8<-- [end:save]
    if wants_figure() {
        let taken = map.cells().filter(|(_, cell)| *cell == Cell::Taken);
        let taken = taken.map(|(middle, _)| drawn(middle));
        let figure = Figure::new("east (m)", "north (m)")
            .equal_axes()
            .legend(Corner::LowerRight);
        let figure = figure.small_dots("taken in the map", Color::Blue, taken).line(
            "way of the robot",
            Color::Orange,
            robot.way().map(drawn),
        );
        let labels = std::iter::once("walls of the plan").chain(std::iter::repeat(""));
        let figure = plan.walls().iter().zip(labels).fold(figure, |figure, (wall, label)| {
            figure.line(label, Color::Grey, [drawn(wall.from), drawn(wall.to)])
        });
        writeln!(out, "wrote {}", figure.save("mapping")?.display())?;
    }
    Ok(())
}

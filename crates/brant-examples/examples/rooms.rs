//! A small robot drives through a simulated office, and its lidar looks at the walls.

use std::io::{Write, stdout};

use brant::world::{FloorPlan, LidarConfig, LidarRobot, Scan, Seen, position};
use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::{ExampleResult, wants_figure};
use strapdown::PlanarPose;
use strapdown::nalgebra::{Rotation2, Vector2};
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;
use strapdown_physics::Seed;

/// The points of a scan, north and east, as if the robot had stood still at `pose` all the time.
fn points(pose: &PlanarPose, scan: &Scan) -> Vec<Vector2<f64>> {
    let axes = Rotation2::new(pose.heading.get::<radian>());
    let view = scan.view();
    let points = view.beams().filter_map(|beam| beam.point());
    points.map(|point| position(pose) + axes * point).collect()
}

/// Where the robot was at the start of a scan.
fn pose_of(robot: &LidarRobot, scan: &Scan) -> PlanarPose {
    robot.pose_at(scan.view().started_at)
}

/// The scan during which the robot turned the most.
fn fastest_turn<'a>(robot: &LidarRobot, scans: &'a [Scan]) -> Option<&'a Scan> {
    let pairs = scans.iter().zip(scans.iter().skip(1));
    let turns = pairs.map(|(scan, next)| {
        (
            scan,
            (pose_of(robot, next).heading - pose_of(robot, scan).heading).abs(),
        )
    });
    turns
        .max_by(|(_, one), (_, other)| one.value.total_cmp(&other.value))
        .map(|(scan, _)| scan)
}

/// East and north, as the figure has them.
fn flat(points: impl IntoIterator<Item = Vector2<f64>>) -> Vec<(f64, f64)> {
    points.into_iter().map(|point| (point.y, point.x)).collect()
}

/// Draws the walls. Only the first is in the legend.
fn with_walls(figure: Figure, plan: &FloorPlan) -> Figure {
    let labels = std::iter::once("walls").chain(std::iter::repeat(""));
    plan.walls().iter().zip(labels).fold(figure, |figure, (wall, label)| {
        figure.line(label, Color::Grey, flat([wall.from, wall.to]))
    })
}

fn draw(robot: &LidarRobot, scans: &[Scan]) -> Figure {
    let figure = Figure::new("east (m)", "north (m)")
        .equal_axes()
        .legend(Corner::LowerRight);
    let figure = with_walls(figure, robot.scene().plan()).line("way of the robot", Color::Blue, flat(robot.way()));
    let chosen = [
        ("a scan at the start", Color::Orange, scans.first()),
        ("one while it turns", Color::Green, fastest_turn(robot, scans)),
    ];
    chosen
        .into_iter()
        .fold(figure, |figure, (label, color, scan)| match scan {
            Some(scan) => figure.small_dots(label, color, flat(points(&pose_of(robot, scan), scan))),
            None => figure,
        })
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    // --8<-- [start:drive]
    let plan = FloorPlan::office()?;
    let way = plan.way().to_vec();
    let mut robot = LidarRobot::new(plan, LidarConfig::small(), Seed::single(1))?;
    let mut scans = Vec::new();
    for place in way {
        for seen in robot.drive_to(place)? {
            match seen {
                Seen::Scan(scan) => scans.push(scan),
                // The odometry of its wheels, for an estimator.
                Seen::Sensor(_) => {}
            }
        }
    }
    // --8<-- [end:drive]
    writeln!(out, "{} scans in {:.0} s", scans.len(), robot.now().as_seconds())?;
    let beams: usize = scans.iter().map(|scan| scan.view().ranges.len()).sum();
    let seen: usize = scans
        .iter()
        .map(|scan| scan.view().ranges.iter().flatten().count())
        .sum();
    writeln!(out, "{:.1}% of the beams came back", 100.0 * seen as f64 / beams as f64)?;
    let clearances = robot.way().map(|place| {
        let pose = PlanarPose {
            north: Length::new::<meter>(place.x),
            east: Length::new::<meter>(place.y),
            ..PlanarPose::default()
        };
        robot.scene().clearance(&pose).get::<meter>()
    });
    let nearest = clearances.fold(f64::INFINITY, f64::min);
    writeln!(out, "its middle was never nearer to a wall than {nearest:.2} m")?;
    if wants_figure() {
        writeln!(out, "wrote {}", draw(&robot, &scans).save("rooms")?.display())?;
    }
    Ok(())
}

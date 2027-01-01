//! A robot maps a building from the bytes that its lidar sends.

use std::io::{Write, stdout};

use brant::devices::{BadLine, Faults, Sent};
use brant::map::{LaserScan, Mapper, MapperConfig, PoseHistory};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Seen, navigator, position};
use brant_drivers::ld19::Ld19;
use brant_drivers::lidar::{Turn, Turns};
use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::{ExampleResult, wants_figure};
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::{Estimator, Micros, NavError, PlanarPose};
use strapdown_physics::Seed;

// --8<-- [start:scan]
/// A turn of the lidar as `brant::map` takes it.
fn as_scan<'a>(turn: &Turn<'a>) -> LaserScan<'a> {
    LaserScan {
        started_at: turn.started_at,
        duration: turn.duration,
        first_angle: turn.first_angle,
        angle_step: turn.angle_step,
        smallest_range: Length::new::<centimeter>(2.0),
        largest_range: Length::new::<meter>(12.0),
        ranges: turn.ranges,
    }
}
// --8<-- [end:scan]

/// The driver of the lidar, and what has come out of it.
struct Reader {
    lidar: Ld19,
    turns: Turns,
}

impl Reader {
    // --8<-- [start:read]
    /// Reads what came over the line, and calls `use_scan` with each turn that is complete.
    fn read(
        &mut self,
        came: &Sent,
        mut use_scan: impl FnMut(&LaserScan<'_>) -> Result<(), NavError>,
    ) -> Result<(), NavError> {
        for byte in &came.bytes {
            let Some(packet) = self.lidar.receive(*byte, came.at) else {
                continue;
            };
            for point in &packet.points {
                if let Some(turn) = self.turns.add(point) {
                    use_scan(&as_scan(&turn))?;
                }
            }
        }
        Ok(())
    }
    // --8<-- [end:read]
}

/// How far off a map's pose of the robot was, after each scan: the time in seconds and centimetres.
type Errors = Vec<(f64, f64)>;

/// Maps with every scan, and notes how far off the robot's pose was.
fn map(
    mapper: &mut Mapper,
    scan: &LaserScan<'_>,
    history: &PoseHistory,
    robot: &LidarRobot,
    errors: &mut Errors,
) -> Result<(), NavError> {
    mapper.step(scan, |time| history.at(time).unwrap_or_default())?;
    if let Some(end) = scan.beams().last() {
        let off = position(&mapper.pose()) - position(&robot.pose_at(end.time));
        errors.push((end.time.as_seconds(), 100.0 * off.norm()));
    }
    Ok(())
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let plan = FloorPlan::floor()?;
    let mut robot = LidarRobot::new(plan.clone(), LidarConfig::ld19(), Seed::single(1))?;
    let start = robot.pose();
    let mut seen = robot.wait(20)?;
    for place in plan.way() {
        seen.extend(robot.drive_to(*place)?);
    }
    let mut device = brant::devices::Ld19::new();
    let faults = Faults {
        flipped: 1e-4,
        lost: 1e-4,
        longest_delay: Micros(16_000),
    };
    let mut line = BadLine::new(faults, Seed::single(1));
    let mut reader = Reader {
        lidar: Ld19::new(),
        turns: Turns::new(),
    };
    let mut wheels = navigator(PlanarPose::default())?;
    let mut history = PoseHistory::new(Micros(500_000));
    let mut from_scans = Mapper::new(&start, MapperConfig::default())?;
    let mut from_bytes = from_scans.clone();
    let (mut scan_errors, mut byte_errors) = (Errors::new(), Errors::new());
    for seen in seen {
        match seen {
            Seen::Sensor(event) => {
                wheels.handle(&event, &mut |_| {})?;
                history.push(event.available_at, wheels.pose())?;
            }
            Seen::Scan(scan) => {
                map(&mut from_scans, &scan.view(), &history, &robot, &mut scan_errors)?;
                for sent in device.see(&scan.view()) {
                    reader.read(&line.pass(&sent), |scan| {
                        map(&mut from_bytes, scan, &history, &robot, &mut byte_errors)
                    })?;
                }
            }
        }
    }
    writeln!(
        out,
        "{:.0} s, {} turns of the lidar",
        robot.now().as_seconds(),
        scan_errors.len()
    )?;
    writeln!(
        out,
        "the driver read {} turns, and {} packets were broken",
        byte_errors.len(),
        reader.lidar.broken_packets()
    )?;
    writeln!(out, "How far off the map's pose of the robot was, in centimetres:")?;
    writeln!(out, "{:>24}{:>8}{:>8}", "", "worst", "end")?;
    for (name, errors) in [("without the bytes", &scan_errors), ("from the bytes", &byte_errors)] {
        let worst = errors.iter().map(|error| error.1).fold(0.0, f64::max);
        let end = errors.last().map_or(0.0, |error| error.1);
        writeln!(out, "{name:>24}{worst:>8.1}{end:>8.1}")?;
    }
    if wants_figure() {
        let figure = Figure::new("time (s)", "off by (cm)")
            .legend(Corner::UpperRight)
            .line("without the bytes", Color::Orange, scan_errors)
            .line("from the bytes", Color::Blue, byte_errors);
        writeln!(out, "wrote {}", figure.save("lidar_driver")?.display())?;
    }
    Ok(())
}

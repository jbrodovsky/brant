//! A robot drives through a building that nobody has a map of, and makes one.

use std::io::{Write, stdout};
use std::time::Instant;

use brant::map::{Cell, Mapper, MapperConfig, OccupancyGrid, PoseHistory, ScanOdometry, ScanOdometryConfig};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Seen, navigator, position, seen_from};
use brant_examples::figure::{Color, Corner, Figure, save_panels};
use brant_examples::{ExampleResult, wants_figure};
use strapdown::nalgebra::Vector2;
use strapdown::{Estimator, Micros, PlanarPose};
use strapdown_physics::Seed;

/// How far off each was after a scan, in centimetres.
struct Errors {
    seconds: f64,
    wheels: f64,
    /// With the wheels and the scans, but without closing loops.
    scans: f64,
    mapper: f64,
}

/// One of the errors.
type Kind = fn(&Errors) -> f64;

/// `pose`, which is as seen from `start`, as seen from the origin.
fn placed(start: &PlanarPose, pose: &PlanarPose) -> PlanarPose {
    seen_from(&seen_from(start, &PlanarPose::default()), pose)
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let plan = FloorPlan::floor()?;
    let mut robot = LidarRobot::new(plan.clone(), LidarConfig::small(), Seed::single(1))?;
    let start = robot.pose();
    let mut seen = robot.wait(20)?;
    for place in plan.way() {
        seen.extend(robot.drive_to(*place)?);
    }
    let mut odometry = ScanOdometry::new(ScanOdometryConfig::default())?;
    let mut errors = Vec::new();
    let mut seconds = (0.0_f64, 0.0_f64);
    // The few messages of the wheels between two scans hardly take any time.
    let mut began = Instant::now();
    // --8<-- [start:slam]
    let mut wheels = navigator(PlanarPose::default())?;
    let mut history = PoseHistory::new(Micros(500_000));
    let mut mapper = Mapper::new(&start, MapperConfig::default())?;
    for seen in seen {
        match seen {
            Seen::Sensor(event) => {
                wheels.handle(&event, &mut |_| {})?;
                history.push(event.available_at, wheels.pose())?;
            }
            Seen::Scan(scan) => {
                let pose_at = |time| history.at(time).unwrap_or_default();
                mapper.step(&scan.view(), pose_at)?;
                // --8<-- [end:slam]
                let took = began.elapsed().as_secs_f64();
                seconds = (seconds.0 + took, seconds.1.max(took));
                odometry.step(&scan.view(), pose_at)?;
                let end = scan.view().beams().last().ok_or("an empty scan")?.time;
                let off = |pose: PlanarPose| 100.0 * (position(&pose) - position(&robot.pose_at(end))).norm();
                errors.push(Errors {
                    seconds: end.as_seconds(),
                    wheels: off(placed(&start, &wheels.pose())),
                    scans: off(placed(&start, &odometry.pose())),
                    mapper: off(mapper.pose()),
                });
                began = Instant::now();
                // --8<-- [start:slam-end]
            }
        }
    }
    // --8<-- [end:slam-end]
    let ways = robot.way().zip(robot.way().skip(1));
    let way: f64 = ways.map(|(from, to)| (to - from).norm()).sum();
    writeln!(out, "{way:.0} m in {:.0} s", robot.now().as_seconds())?;
    writeln!(out, "How far off it was, in centimetres:")?;
    writeln!(out, "{:>24}{:>8}{:>8}", "", "worst", "end")?;
    let kinds: [(&str, Kind); 3] = [
        ("wheels", |errors| errors.wheels),
        ("wheels and scans", |errors| errors.scans),
        ("with closed loops", |errors| errors.mapper),
    ];
    for (name, of) in kinds {
        let worst = errors.iter().map(of).fold(0.0, f64::max);
        let end = errors.last().map_or(0.0, of);
        writeln!(out, "{name:>24}{worst:>8.1}{end:>8.1}")?;
    }
    writeln!(
        out,
        "the map was corrected {} times, with {} loops",
        mapper.corrections(),
        mapper.loops()
    )?;
    // Not the same on every computer, so it isn't among the numbers.
    writeln!(
        std::io::stderr().lock(),
        "{:.1} s for all scans, {:.0} ms for the slowest",
        seconds.0,
        1e3 * seconds.1
    )?;
    if wants_figure() {
        let way: Vec<_> = mapper.way().map(|pose| position(&pose)).collect();
        let figure = save_panels("slam", &[map_figure(mapper.map()?, &way), error_figure(&errors)])?;
        writeln!(out, "wrote {}", figure.display())?;
    }
    Ok(())
}

fn map_figure(map: &OccupancyGrid, way: &[Vector2<f64>]) -> Figure {
    let drawn = |point: Vector2<f64>| (point.y, point.x);
    let taken = map.cells().filter(|(_, cell)| *cell == Cell::Taken);
    Figure::new("east (m)", "north (m)")
        .equal_axes()
        .legend(Corner::UpperLeft)
        .small_dots("map", Color::Blue, taken.map(|(middle, _)| drawn(middle)))
        .line("way on the map", Color::Orange, way.iter().copied().map(drawn))
}

fn error_figure(errors: &[Errors]) -> Figure {
    let line = |of: Kind| errors.iter().map(move |errors| (errors.seconds, of(errors)));
    Figure::new("time (s)", "off by (cm)")
        .line("wheels and scans", Color::Orange, line(|errors| errors.scans))
        .line("with closed loops", Color::Blue, line(|errors| errors.mapper))
}

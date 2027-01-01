//! A robot is switched on somewhere in a building that it mapped before, and finds out where it is.

use std::io::{Write, stdout};
use std::path::Path;

use brant::map::{Cell, Localizer, LocalizerConfig, Mapper, MapperConfig, OccupancyGrid, PoseHistory};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Seen, navigator, position, seen_from};
use brant_examples::figure::{Color, Corner, Figure, save_panels};
use brant_examples::{ExampleResult, wants_figure};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{Estimator, Micros, PlanarPose, SourceId, TangentPlane};
use strapdown_physics::Seed;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/// The walls and the ends of the corridors, in metres.
const START: Vector2<f64> = Vector2::new(1.0, 20.0);
const WAY: [Vector2<f64>; 5] = [
    Vector2::new(1.0, 1.0),
    Vector2::new(23.0, 1.0),
    Vector2::new(23.0, 39.0),
    Vector2::new(1.0, 39.0),
    START,
];

/// What the robot knew after a scan.
struct Step {
    seconds: f64,
    truth: Vector2<f64>,
    guesses: Vec<Vector2<f64>>,
    /// How far off it was, in centimetres, once it knew where it is.
    off: Option<f64>,
    /// The standard deviation that it gave, in centimetres.
    sigma: Option<f64>,
    /// How far off it would be by its wheels, had they been told the start.
    wheels: f64,
}

/// Maps the building, as in the example `slam`.
fn save_map(plan: &FloorPlan, path: &Path) -> ExampleResult {
    let mut robot = LidarRobot::new(plan.clone(), LidarConfig::small(), Seed::single(1))?;
    let mut mapper = Mapper::new(&robot.pose(), MapperConfig::default())?;
    let mut wheels = navigator(PlanarPose::default())?;
    let mut history = PoseHistory::new(Micros(500_000));
    for place in plan.way() {
        for seen in robot.drive_to(*place)? {
            match seen {
                Seen::Sensor(event) => {
                    wheels.handle(&event, &mut |_| {})?;
                    history.push(event.available_at, wheels.pose())?;
                }
                Seen::Scan(scan) => mapper.step(&scan.view(), |time| history.at(time).unwrap_or_default())?,
            }
        }
    }
    mapper.map()?.save(path)?;
    Ok(())
}

/// On another day, from another place.
fn drive(plan: &FloorPlan, path: &Path) -> Result<Vec<Step>> {
    let start = PlanarPose {
        north: Length::new::<meter>(START.x),
        east: Length::new::<meter>(START.y),
        heading: Angle::new::<degree>(-90.0),
    };
    let plan = FloorPlan::new("floor", start, plan.walls().to_vec())?;
    let mut robot = LidarRobot::new(plan, LidarConfig::small(), Seed::single(2))?;
    let mut seen = robot.wait(20)?;
    for place in WAY {
        seen.extend(robot.drive_to(place)?);
    }
    let mut steps = Vec::new();
    // --8<-- [start:localize]
    let map = OccupancyGrid::load(path)?;
    let mut localizer = Localizer::new(&map, LocalizerConfig::default())?;
    let mut wheels = navigator(PlanarPose::default())?;
    let mut history = PoseHistory::new(Micros(500_000));
    for seen in seen {
        match seen {
            Seen::Sensor(event) => {
                wheels.handle(&event, &mut |_| {})?;
                history.push(event.available_at, wheels.pose())?;
            }
            Seen::Scan(scan) => {
                let pose_at = |time| history.at(time).unwrap_or_default();
                let whereabouts = localizer.step(&scan.view(), pose_at)?;
                if let Some(located) = whereabouts.located() {
                    // For an autopilot. Once a second is enough.
                    let [_position, _heading] = located.samples(&TangentPlane::local(), SourceId(1));
                }
                // --8<-- [end:localize]
                let end = scan.view().beams().last().ok_or("an empty scan")?.time;
                let truth = position(&robot.pose_at(end));
                let off = |pose: &PlanarPose| 100.0 * (position(pose) - truth).norm();
                let located = whereabouts.located();
                let by_wheels = seen_from(&seen_from(&start, &PlanarPose::default()), &wheels.pose());
                steps.push(Step {
                    seconds: end.as_seconds(),
                    truth,
                    guesses: localizer.guesses().map(|guess| position(&guess.pose)).collect(),
                    off: located.map(|located| off(&located.pose)),
                    sigma: located.map(|located| 100.0 * (located.covariance.m11 + located.covariance.m22).sqrt()),
                    wheels: off(&by_wheels),
                });
                // --8<-- [start:localize-end]
            }
        }
    }
    // --8<-- [end:localize-end]
    Ok(steps)
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let plan = FloorPlan::floor()?;
    let folder = std::env::temp_dir().join(format!("brant-localize-{}", std::process::id()));
    std::fs::create_dir_all(&folder)?;
    let path = folder.join("floor.yaml");
    save_map(&plan, &path)?;
    let map = OccupancyGrid::load(&path)?;
    let steps = drive(&plan, &path)?;
    std::fs::remove_dir_all(&folder)?;

    let first = steps.first().ok_or("no scan")?;
    writeln!(out, "after the first scan it may be at {} places", first.guesses.len())?;
    let sure = steps.iter().find(|step| step.off.is_some()).ok_or("never found")?;
    let way = (sure.truth - first.truth).norm();
    writeln!(out, "it knows where it is after {:.0} s and {way:.0} m", sure.seconds)?;
    let later: Vec<_> = steps.iter().filter(|step| step.seconds >= sure.seconds).collect();
    let unsure = later.iter().filter(|step| step.off.is_none()).count();
    writeln!(
        out,
        "from then on it was unsure after {unsure} of {} scans",
        later.len()
    )?;
    let worst = later.iter().filter_map(|step| step.off).fold(0.0, f64::max);
    let wheels = later.iter().map(|step| step.wheels).fold(0.0, f64::max);
    writeln!(
        out,
        "off by {worst:.1} cm at worst, and by {wheels:.0} cm with the wheels alone"
    )?;
    if wants_figure() {
        let figure = save_panels(
            "localize",
            &[map_figure(&map, first, sure, &steps), error_figure(&steps)],
        )?;
        writeln!(out, "wrote {}", figure.display())?;
    }
    Ok(())
}

fn map_figure(map: &OccupancyGrid, first: &Step, sure: &Step, steps: &[Step]) -> Figure {
    let drawn = |point: Vector2<f64>| (point.y, point.x);
    let taken = map.cells().filter(|(_, cell)| *cell == Cell::Taken);
    let until_sure = steps.iter().filter(|step| step.seconds <= sure.seconds);
    Figure::new("east (m)", "north (m)")
        .equal_axes()
        .legend(Corner::UpperLeft)
        .small_dots("saved map", Color::Blue, taken.map(|(middle, _)| drawn(middle)))
        .line(
            "way until it was sure",
            Color::Orange,
            until_sure.map(|step| drawn(step.truth)),
        )
        .dots("first guesses", Color::Orange, first.guesses.iter().copied().map(drawn))
}

fn error_figure(steps: &[Step]) -> Figure {
    let line = |of: fn(&Step) -> Option<f64>| steps.iter().filter_map(move |step| Some((step.seconds, of(step)?)));
    Figure::new("time (s)", "off by (cm)")
        .line("its standard deviation", Color::Orange, line(|step| step.sigma))
        .line("on the map", Color::Blue, line(|step| step.off))
}

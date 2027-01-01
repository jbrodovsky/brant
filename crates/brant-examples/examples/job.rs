//! A robot has something to do in three rooms. A cart closes the corridor for a while, and one door stays shut.

use std::io::{Write, stdout};

use brant::map::{Cell, GridConfig, OccupancyGrid, ScanPoints};
use brant::route::{Attempt, Guide, GuideConfig, Job, JobProgress, Speeds, Stop};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Scan, Seen, Wall, position};
use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::{ExampleResult, wants_figure};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::time::second;
use strapdown::{Micros, PlanarPose};
use strapdown_physics::Seed;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/// Where it should go: north and east in metres.
const STOPS: [[f64; 2]; 3] = [[3.7, 8.0], [8.0, 12.5], [3.0, 13.5]];
/// South-west and north-east corners of what stands in the way: a cart in the corridor, and a shut door.
const CART: [[f64; 2]; 2] = [[4.6, 5.0], [6.4, 5.6]];
const DOOR: [[f64; 2]; 2] = [[6.4, 12.0], [6.5, 13.0]];
/// When the cart is gone.
const CART_LEAVES: Micros = Micros(180_000_000);

fn office_with(boxes: &[[[f64; 2]; 2]]) -> Result<FloorPlan> {
    let office = FloorPlan::office()?;
    let sides = boxes.iter().flat_map(|[[south, west], [north, east]]| {
        let corners = [[*south, *west], [*south, *east], [*north, *east], [*north, *west]].map(Vector2::from);
        let next = corners.into_iter().cycle().skip(1);
        corners.into_iter().zip(next).map(|(from, to)| Wall { from, to })
    });
    let walls = office.walls().iter().copied().chain(sides).collect();
    Ok(FloorPlan::new("office", office.start(), walls)?)
}

/// The points of a scan. To keep this short, the robot knows where it is.
fn points(scan: &Scan, robot: &LidarRobot) -> Result<(ScanPoints, PlanarPose)> {
    let points = ScanPoints::straighten(&scan.view(), &PlanarPose::default(), |time| robot.pose_at(time))?;
    let pose = robot.pose_at(points.taken_at());
    Ok((points, pose))
}

/// Somebody steers the robot through all rooms and back.
fn map(robot: &mut LidarRobot) -> Result<OccupancyGrid> {
    let office = FloorPlan::office()?;
    let start = position(&office.start());
    let mut map = OccupancyGrid::new(GridConfig::default())?;
    for place in office.way().iter().chain([&Vector2::new(5.5, 2.5), &start]) {
        for seen in robot.drive_to(*place)? {
            if let Seen::Scan(scan) = seen {
                let (points, pose) = points(&scan, robot)?;
                map.add(&points, &pose)?;
            }
        }
    }
    Ok(map)
}

fn say(attempt: Attempt) -> String {
    match attempt {
        Attempt::Forget => "stuck: forgets what it saw".to_owned(),
        Attempt::BackUp(_) => "stuck: backs up".to_owned(),
        Attempt::LookAround => "stuck: looks around".to_owned(),
        Attempt::Wait(time) => format!("stuck: waits {:.0} s", time.get::<second>()),
    }
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let mut robot = LidarRobot::new(FloorPlan::office()?, LidarConfig::small(), Seed::single(1))?;
    let map = map(&mut robot)?;
    let before = robot.way().count();
    let began = robot.now();
    robot.change_plan(office_with(&[CART, DOOR])?);
    // --8<-- [start:job]
    let guide = Guide::new(&map, GuideConfig::new(LidarRobot::radius()))?;
    let stops = STOPS.map(|place| Stop {
        place: place.into(),
        heading: None,
    });
    let mut job = Job::new(guide, stops.to_vec())?;
    // --8<-- [end:job]
    let mut said = String::new();
    let mut speeds = Speeds::default();
    let mut progress = JobProgress::Waiting;
    let mut is_cart_there = true;
    while progress != JobProgress::Done {
        if is_cart_there && robot.now() > CART_LEAVES {
            is_cart_there = false;
            robot.change_plan(office_with(&[DOOR])?);
        }
        for seen in robot.go(speeds.forward, speeds.turn_rate)? {
            let Seen::Scan(scan) = seen else { continue };
            let (points, pose) = points(&scan, &robot)?;
            // --8<-- [start:step]
            progress = job.step(&points, &pose)?;
            speeds = progress.speeds();
            let now = match progress {
                JobProgress::Driving(_) | JobProgress::Waiting => "drives".to_owned(),
                JobProgress::Trying(attempt, _) => say(attempt),
                JobProgress::At(stop) => {
                    // Here it does what it came for.
                    job.carry_on();
                    format!("is at stop {}", stop.saturating_add(1))
                }
                JobProgress::GaveUp(stop, reason) => {
                    job.carry_on();
                    format!("leaves out stop {}: {reason:?}", stop.saturating_add(1))
                }
                JobProgress::Done => "is done".to_owned(),
            };
            // --8<-- [end:step]
            if now != said {
                let seconds = robot.now().as_seconds() - began.as_seconds();
                writeln!(out, "{seconds:4.0} s: {now}")?;
                said = now;
            }
        }
        if robot.is_at_a_wall()? {
            return Err("it touched something".into());
        }
    }
    if wants_figure() {
        let way = robot.way().skip(before).collect();
        writeln!(out, "wrote {}", figure(&map, way)?.save("job")?.display())?;
    }
    Ok(())
}

fn figure(map: &OccupancyGrid, way: Vec<Vector2<f64>>) -> Result<Figure> {
    let drawn = |point: Vector2<f64>| (point.y, point.x);
    let taken = map.cells().filter(|(_, cell)| *cell == Cell::Taken);
    let figure = Figure::new("east (m)", "north (m)")
        .equal_axes()
        .legend(Corner::LowerRight)
        .small_dots("its map", Color::Grey, taken.map(|(middle, _)| drawn(middle)))
        .line("the robot", Color::Blue, way.into_iter().map(drawn))
        .dots("stops", Color::Blue, STOPS.map(|place| drawn(place.into())));
    let plan = office_with(&[CART, DOOR])?;
    let boxes = plan.walls().iter().skip(FloorPlan::office()?.walls().len());
    let labels = std::iter::once("in the way").chain(std::iter::repeat(""));
    Ok(boxes.zip(labels).fold(figure, |figure, (side, label)| {
        figure.line(label, Color::Orange, [drawn(side.from), drawn(side.to)])
    }))
}

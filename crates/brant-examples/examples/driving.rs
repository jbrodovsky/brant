//! A robot maps an office, and then drives from room to room by that map. Meanwhile, somebody has put boxes there.

use std::io::{Write, stdout};
use std::time::Instant;

use brant::map::{Cell, Mapper, MapperConfig, OccupancyGrid, PoseHistory, ScanPoints};
use brant::route::{Guide, GuideConfig, Progress, Speeds};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Seen, Wall, navigator, position};
use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::{ExampleResult, wants_figure};
use strapdown::nalgebra::Vector2;
use strapdown::{Estimator, Micros, PlanarNavigator, PlanarPose};
use strapdown_physics::Seed;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/// A place in each of the six rooms, north and east in metres.
const ROOMS: [[f64; 2]; 6] = [[3.0, 2.5], [3.7, 8.0], [3.0, 13.5], [8.0, 12.5], [7.5, 9.5], [8.0, 3.5]];
/// Two boxes that aren't on the map: their south-west and north-east corners.
const BOXES: [[[f64; 2]; 2]; 2] = [[[5.6, 5.4], [6.4, 6.0]], [[4.6, 10.6], [5.3, 11.2]]];

/// What finds the robot: its wheels, and a map that it makes on the way.
struct Eyes {
    wheels: PlanarNavigator,
    history: PoseHistory,
    mapper: Mapper,
}

impl Eyes {
    /// Takes what a sensor saw. If it was a scan, it gives its points.
    fn see(&mut self, seen: &Seen) -> Result<Option<ScanPoints>> {
        match seen {
            Seen::Sensor(event) => {
                self.wheels.handle(event, &mut |_| {})?;
                self.history.push(event.available_at, self.wheels.pose())?;
                Ok(None)
            }
            Seen::Scan(scan) => {
                let pose_at = |time| self.history.at(time).unwrap_or_default();
                self.mapper.step(&scan.view(), pose_at)?;
                let lidar_on_robot = PlanarPose::default();
                Ok(Some(ScanPoints::straighten(&scan.view(), &lidar_on_robot, pose_at)?))
            }
        }
    }
}

fn office_with_boxes() -> Result<FloorPlan> {
    let office = FloorPlan::office()?;
    let sides = BOXES.into_iter().flat_map(|[[south, west], [north, east]]| {
        let corners = [[south, west], [south, east], [north, east], [north, west]].map(Vector2::from);
        let next = corners.into_iter().cycle().skip(1);
        corners.into_iter().zip(next).map(|(from, to)| Wall { from, to })
    });
    let walls = office.walls().iter().copied().chain(sides).collect();
    Ok(FloorPlan::new("office with boxes", office.start(), walls)?)
}

/// Drives to a room, and says how it ended and whether the robot touched something.
fn drive_to(
    room: Vector2<f64>,
    robot: &mut LidarRobot,
    eyes: &mut Eyes,
    guide: &mut Guide,
) -> Result<(Progress, bool)> {
    let mut touched = false;
    let mut progress = Progress::Waiting;
    // --8<-- [start:drive]
    guide.go_to(room, None)?;
    let mut speeds = Speeds::default();
    while !matches!(progress, Progress::Arrived | Progress::GaveUp(_)) {
        let corrections = eyes.mapper.corrections();
        for seen in robot.go(speeds.forward, speeds.turn_rate)? {
            let Some(points) = eyes.see(&seen)? else { continue };
            if eyes.mapper.corrections() != corrections {
                guide.renew_map(eyes.mapper.map()?)?;
            }
            progress = guide.step(&points, &eyes.mapper.pose())?;
            speeds = progress.speeds();
        }
        touched |= robot.is_at_a_wall()?;
    }
    // --8<-- [end:drive]
    Ok((progress, touched))
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let plan = FloorPlan::office()?;
    let mut robot = LidarRobot::new(plan.clone(), LidarConfig::small(), Seed::single(1))?;
    let mut eyes = Eyes {
        wheels: navigator(PlanarPose::default())?,
        history: PoseHistory::new(Micros(500_000)),
        mapper: Mapper::new(&plan.start(), MapperConfig::default())?,
    };
    // Somebody steers it through the rooms once.
    let mut seen = robot.wait(20)?;
    for place in plan.way() {
        seen.extend(robot.drive_to(*place)?);
    }
    for seen in &seen {
        eyes.see(seen)?;
    }
    writeln!(out, "mapped the office in {:.0} s", robot.now().as_seconds())?;

    robot.change_plan(office_with_boxes()?);
    let before = robot.way().count();
    // --8<-- [start:guide]
    let mut guide = Guide::new(eyes.mapper.map()?, GuideConfig::new(LidarRobot::radius()))?;
    // --8<-- [end:guide]
    let began = Instant::now();
    for room in ROOMS.map(Vector2::from) {
        let (progress, touched) = drive_to(room, &mut robot, &mut eyes, &mut guide)?;
        writeln!(
            out,
            "{:4.0} s: {}, {:.0} cm from the goal, {}",
            robot.now().as_seconds(),
            if progress == Progress::Arrived {
                "arrived"
            } else {
                "gave up"
            },
            100.0 * (position(&robot.pose()) - room).norm(),
            if touched {
                "touched something"
            } else {
                "touched nothing"
            },
        )?;
    }
    // Not the same on every computer, so it isn't among the numbers.
    writeln!(
        std::io::stderr().lock(),
        "driving took {:.1} s to compute",
        began.elapsed().as_secs_f64()
    )?;
    if wants_figure() {
        let way = robot.way().skip(before).collect();
        writeln!(
            out,
            "wrote {}",
            figure(eyes.mapper.map()?, way)?.save("driving")?.display()
        )?;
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
        .line("the robot", Color::Blue, way.into_iter().map(drawn));
    let plan = office_with_boxes()?;
    let boxes = plan.walls().iter().skip(FloorPlan::office()?.walls().len());
    let labels = std::iter::once("boxes put there later").chain(std::iter::repeat(""));
    Ok(boxes.zip(labels).fold(figure, |figure, (side, label)| {
        figure.line(label, Color::Orange, [drawn(side.from), drawn(side.to)])
    }))
}

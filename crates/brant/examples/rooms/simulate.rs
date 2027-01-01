//! The robot in its rooms, and what becomes of each goal.

use std::ffi::OsString;
use std::fmt::Write as _;
use std::io::{BufRead, BufReader, Write as _};
use std::path::Path;
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::mpsc::{Receiver, channel};
use std::time::{Duration, Instant};

use brant::map::{GridConfig, OccupancyGrid, ScanPoints};
use brant::route::Speeds;
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Seen, Wall, navigator, position};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{AngularVelocity, Velocity};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::{Estimator, PlanarNavigator, PlanarPose, SensorEvent, SensorSample};
use strapdown_physics::Seed;

use crate::Result;
use crate::talk;

/// What the simulation does at once.
const TICK: Duration = Duration::from_millis(10);
/// If the robot isn't at its goal after so many seconds, the drive to it has failed.
const LONGEST: f64 = 180.0;
/// The program has so many seconds to say that it is ready.
const GETTING_READY: f64 = 120.0;

/// What the robot has to do, and what is in its way.
struct Course {
    seed: u64,
    /// The rooms with the boxes in them.
    plan: FloorPlan,
    /// North and east in metres.
    goals: Vec<Vector2<f64>>,
}

impl Course {
    fn read(text: &str) -> Result<Self> {
        let office = FloorPlan::office()?;
        let (mut seed, mut walls, mut goals) = (0, office.walls().to_vec(), Vec::new());
        for line in text.lines() {
            match talk::words(line)? {
                ("seed", numbers) => seed = talk::micros(numbers.iter().sum())?.0,
                ("box", numbers) => walls.extend(sides(numbers.try_into().map_err(|_| "a box has four numbers")?)),
                ("goal", numbers) => {
                    let place: [f64; 2] = numbers.try_into().map_err(|_| "a goal has two numbers")?;
                    goals.push(place.into());
                }
                (other, _) => return Err(format!("what is {other}?").into()),
            }
        }
        let plan = FloorPlan::new("office with boxes", office.start(), walls)?;
        Ok(Self { seed, plan, goals })
    }
}

/// The four sides of a box.
fn sides([south, west, north, east]: [f64; 4]) -> impl Iterator<Item = Wall> {
    let corners = [[south, west], [south, east], [north, east], [north, west]].map(Vector2::from);
    let next = corners.into_iter().cycle().skip(1);
    corners.into_iter().zip(next).map(|(from, to)| Wall { from, to })
}

/// The map that the program has: without the boxes, and from a robot that knew where it was.
fn map() -> Result<OccupancyGrid> {
    let plan = FloorPlan::office()?;
    let mut robot = LidarRobot::new(plan.clone(), LidarConfig::small(), Seed::single(0))?;
    let mut map = OccupancyGrid::new(GridConfig::default())?;
    for place in plan
        .way()
        .iter()
        .chain([&Vector2::new(5.5, 2.5), &position(&plan.start())])
    {
        for seen in robot.drive_to(*place)? {
            if let Seen::Scan(scan) = seen {
                let points = ScanPoints::straighten(&scan.view(), &PlanarPose::default(), |time| robot.pose_at(time))?;
                map.add(&points, &robot.pose_at(points.taken_at()))?;
            }
        }
    }
    Ok(map)
}

/// The program that drives.
struct Program {
    child: Child,
    ears: Option<ChildStdin>,
    said: Receiver<String>,
}

impl Program {
    fn start(program: &OsString, more: &[OsString], out: &Path) -> Result<Self> {
        let mut child = Command::new(program)
            .args(more)
            .arg(out)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()?;
        let mouth = child.stdout.take().ok_or("it has no output")?;
        let ears = child.stdin.take();
        let (sender, said) = channel();
        std::thread::spawn(move || {
            for line in BufReader::new(mouth).lines().map_while(std::result::Result::ok) {
                if sender.send(line).is_err() {
                    break;
                }
            }
        });
        Ok(Self { child, ears, said })
    }

    fn tell(&mut self, line: &str) -> Result<()> {
        let ears = self.ears.as_mut().ok_or("it is over")?;
        writeln!(ears, "{line}")?;
        Ok(())
    }

    /// Lets it end by itself.
    fn end(mut self) -> Result<()> {
        self.ears = None;
        let status = self.child.wait()?;
        if status.success() {
            Ok(())
        } else {
            Err(format!("the program that drives ended with {status}").into())
        }
    }
}

/// How the drive to a goal went.
struct Went {
    how: &'static str,
    seconds: f64,
    /// How far from the goal the robot was at the end, and from the nearest thing at worst, in metres.
    off: f64,
    nearest: f64,
}

struct Simulation {
    robot: LidarRobot,
    wheels: PlanarNavigator,
    speeds: Speeds,
    program: Program,
    began: Instant,
    ticks: u32,
    way: String,
}

impl Simulation {
    fn new(course: &Course, program: Program) -> Result<Self> {
        let seed = Seed::single(course.seed);
        Ok(Self {
            robot: LidarRobot::new(course.plan.clone(), LidarConfig::small(), seed)?,
            wheels: navigator(PlanarPose::default())?,
            speeds: Speeds::default(),
            program,
            began: Instant::now(),
            ticks: 0,
            way: String::new(),
        })
    }

    /// Goes on for 10 ms, once it is time for that. Gives what the program said that isn't about speeds.
    fn tick(&mut self) -> Result<Vec<String>> {
        self.ticks = self.ticks.saturating_add(1);
        let due = TICK.saturating_mul(self.ticks);
        std::thread::sleep(due.saturating_sub(self.began.elapsed()));
        let mut said = Vec::new();
        while let Ok(line) = self.program.said.try_recv() {
            match talk::words(&line)? {
                ("speeds", numbers) => self.speeds = speeds(&numbers)?,
                _ => said.push(line),
            }
        }
        for seen in self.robot.go(self.speeds.forward, self.speeds.turn_rate)? {
            match seen {
                Seen::Sensor(event) => self.feel(&event)?,
                Seen::Scan(scan) => self.program.tell(&talk::scan(&scan))?,
            }
        }
        self.program.tell(&format!("clock {}", self.robot.now().0))?;
        if self.ticks.is_multiple_of(10) {
            let place = position(&self.robot.pose());
            let line = format!("{:.2},{:.4},{:.4}\n", self.robot.now().as_seconds(), place.x, place.y);
            self.way.push_str(&line);
        }
        Ok(said)
    }

    /// Goes on with the wheels alone, and tells the program.
    fn feel(&mut self, event: &SensorEvent) -> Result<()> {
        self.wheels.handle(event, &mut |_| {})?;
        if let SensorSample::Odometry(odometry) = &event.sample {
            let speeds = Speeds {
                forward: odometry.forward.map_or_else(Velocity::default, |forward| forward.value),
                turn_rate: odometry
                    .turn_rate
                    .map_or_else(AngularVelocity::default, |turn| turn.value),
            };
            let line = talk::wheels(event.available_at, &self.wheels.pose(), &speeds);
            self.program.tell(&line)?;
        }
        Ok(())
    }

    /// Waits until the program can begin.
    fn get_ready(&mut self) -> Result<()> {
        while !self.tick()?.iter().any(|line| line == "ready") {
            if self.robot.now().as_seconds() > GETTING_READY {
                return Err("the program isn't ready after two minutes".into());
            }
        }
        Ok(())
    }

    /// Has the robot drive to a goal.
    fn go_to(&mut self, number: usize, goal: Vector2<f64>) -> Result<Went> {
        self.program.tell(&format!("go {number}"))?;
        let from = self.robot.now().as_seconds();
        let mut nearest = f64::INFINITY;
        loop {
            let said = self.tick()?;
            let pose = self.robot.pose();
            let room = self.robot.scene().clearance(&pose) - LidarRobot::radius();
            nearest = nearest.min(room.get::<meter>());
            let seconds = self.robot.now().as_seconds() - from;
            if let Some(how) = outcome(&said, nearest, seconds) {
                let off = (position(&pose) - goal).norm();
                return Ok(Went {
                    how,
                    seconds,
                    off,
                    nearest,
                });
            }
        }
    }
}

/// What became of the drive to a goal, once it is over. A touch counts first: a robot that says that it has arrived while it touches
/// something has lost the course.
fn outcome(said: &[String], nearest: f64, seconds: f64) -> Option<&'static str> {
    if nearest <= 0.0 {
        return Some("touched");
    }
    let how = said.iter().find_map(|line| match line.as_str() {
        "arrived" => Some("arrived"),
        "gave-up" => Some("gave-up"),
        _ => None,
    });
    how.or_else(|| (seconds > LONGEST).then_some("too-long"))
}

fn speeds(numbers: &[f64]) -> Result<Speeds> {
    let [forward, turn] = numbers else {
        return Err("two speeds are needed".into());
    };
    Ok(Speeds {
        forward: Velocity::new::<meter_per_second>(*forward),
        turn_rate: AngularVelocity::new::<radian_per_second>(-turn),
    })
}

/// Lets a program drive a course, and writes how it went.
pub(crate) fn simulate(course: &Path, out: &Path, program: &OsString, more: &[OsString]) -> Result<()> {
    let course = Course::read(&std::fs::read_to_string(course)?)?;
    std::fs::create_dir_all(out)?;
    map()?.save(out.join("map.yaml"))?;
    let mut program = Program::start(program, more, out)?;
    for goal in &course.goals {
        program.tell(&format!("goal {} {}", goal.y, goal.x))?;
    }
    let mut simulation = Simulation::new(&course, program)?;
    simulation.get_ready()?;
    let mut rows = "goal,how,seconds,off_m,nearest_m\n".to_owned();
    for (number, goal) in course.goals.iter().enumerate() {
        let went = simulation.go_to(number, *goal)?;
        let Went {
            how,
            seconds,
            off,
            nearest,
        } = went;
        writeln!(rows, "{number},{how},{seconds:.2},{off:.4},{nearest:.4}")?;
        // Who touched something has lost the course.
        if how == "touched" {
            break;
        }
    }
    std::fs::write(out.join("goals.csv"), rows)?;
    std::fs::write(out.join("way.csv"), &simulation.way)?;
    simulation.program.end()
}

#[cfg(test)]
mod tests {
    use super::outcome;

    #[test]
    fn a_touch_counts_before_what_the_program_says_at_the_same_time() {
        for says in ["arrived", "gave-up"] {
            let said = [says.to_owned()];
            assert_eq!(outcome(&said, 0.05, 20.0), Some(says));
            assert_eq!(outcome(&said, 0.0, 20.0), Some("touched"));
            assert_eq!(outcome(&said, -0.01, 200.0), Some("touched"));
        }
        assert_eq!(outcome(&[], 0.05, 20.0), None);
        assert_eq!(outcome(&[], 0.05, 200.0), Some("too-long"));
    }
}

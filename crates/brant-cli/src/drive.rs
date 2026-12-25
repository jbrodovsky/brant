//! Drives in simulated rooms: a robot maps a building that it doesn't know, and then goes where it is told by that map.
//!
//! While it maps, somebody steers it along the `way` of the floor plan, as a person would with a joystick. After that,
//! nobody helps. Only its wheels and its lidar tell it where it is, all the time. [`run`] says how each drive ended, and
//! writes to the output folder:
//!
//! - `map.yaml` and `map.pgm`, the map, which other tools can read,
//! - `drive.svg`, a plot of the map with the way of the robot and its goals.
//!
//! The same settings give the same files, bit for bit, on the same machine.

mod error;
mod picture;

use std::fmt::{self, Display, Formatter};
use std::fs;
use std::path::PathBuf;

use brant_map::{Mapper, MapperConfig, PoseHistory, ScanPoints};
use brant_route::{Guide, GuideConfig, Progress, Reason, Speeds};
use brant_world::{FloorPlan, LidarConfig, LidarRobot, Seen, navigator, position};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::{Length, Time};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::uom::si::time::second;
use strapdown::{Estimator, Micros, PlanarNavigator, PlanarPose};
use strapdown_physics::Seed;

pub use error::DriveError;

/// How long the robot stands still at first, in steps of its simulation.
const STEPS_AT_REST: u32 = 20;
/// How long back it knows where its wheels were. A turn of the lidar takes a tenth of a second.
const HISTORY: Micros = Micros(500_000);

/// What to drive through, and where to.
#[derive(Debug, Clone)]
pub struct DriveConfig {
    /// The building. It needs a [`way`](FloorPlan::way), along which the robot is steered while it maps.
    pub plan: FloorPlan,
    /// Where to go, one after the other: north and east in metres, on the floor plan.
    pub goals: Vec<Vector2<f64>>,
    /// What sets the errors of the sensors.
    pub seed: u64,
    /// The folder for the results. It is made if there is none.
    pub output: PathBuf,
}

/// How the drive to one goal ended.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct GoalSummary {
    /// The goal, north and east in metres.
    pub goal: Vector2<f64>,
    /// Why the robot gave up, if it did.
    pub gave_up: Option<Reason>,
    /// How long it took.
    pub took: Time,
    /// How far from the goal the robot truly was in the end.
    pub off: Length,
}

/// How it all went. Its [`Display`] is what `brant drive` prints.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct DriveSummary {
    /// The name of the floor plan.
    pub plan: String,
    /// How long the robot was steered through the building.
    pub mapped_in: Time,
    /// One for each goal, in their order.
    pub goals: Vec<GoalSummary>,
    /// The least distance from the side of the robot to a wall, from the start on. Negative if it touched one.
    pub nearest: Length,
}

impl DriveSummary {
    /// Whether the robot came to every goal and touched nothing.
    pub fn is_success(&self) -> bool {
        self.goals.iter().all(|goal| goal.gave_up.is_none()) && self.nearest > Length::default()
    }
}

impl Display for DriveSummary {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        writeln!(
            f,
            "Mapped \"{}\" in {:.0} s.\n",
            self.plan,
            self.mapped_in.get::<second>()
        )?;
        writeln!(f, "north (m)  east (m)  time (s)  off the goal (cm)")?;
        for summary in &self.goals {
            write!(
                f,
                "{:9.2}  {:8.2}  {:8.0}  {:17.0}",
                summary.goal.x,
                summary.goal.y,
                summary.took.get::<second>(),
                summary.off.get::<centimeter>()
            )?;
            match summary.gave_up {
                None => writeln!(f)?,
                Some(Reason::NoWay) => writeln!(f, "  gave up: there is no way")?,
                Some(Reason::Blocked) => writeln!(f, "  gave up: something is in the way")?,
            }
        }
        let nearest = self.nearest.get::<centimeter>();
        if nearest <= 0.0 {
            write!(f, "\nIt touched a wall.")
        } else if nearest < 1.0 {
            write!(f, "\nIt touched nothing, but came nearer than 1 cm to a wall.")
        } else {
            // Rounded down, because it says what the robot kept at least.
            write!(
                f,
                "\nIt touched nothing, and was never nearer than {:.0} cm to a wall.",
                nearest.floor()
            )
        }
    }
}

/// The robot, and what finds it: its wheels, and the map that it makes.
struct Drive {
    robot: LidarRobot,
    wheels: PlanarNavigator,
    history: PoseHistory,
    mapper: Mapper,
}

impl Drive {
    fn new(plan: &FloorPlan, seed: u64) -> Result<Self, DriveError> {
        Ok(Self {
            robot: LidarRobot::new(plan.clone(), LidarConfig::small(), Seed::single(seed))?,
            wheels: navigator(PlanarPose::default())?,
            history: PoseHistory::new(HISTORY),
            mapper: Mapper::new(&plan.start(), MapperConfig::default())?,
        })
    }

    /// Takes what a sensor saw. If it was a scan, it gives its points.
    fn see(&mut self, seen: &Seen) -> Result<Option<ScanPoints>, DriveError> {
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

    /// Is steered along `way`, and maps what it sees.
    fn map(&mut self, way: &[Vector2<f64>]) -> Result<(), DriveError> {
        for seen in self.robot.wait(STEPS_AT_REST)? {
            self.see(&seen)?;
        }
        for place in way {
            for seen in self.robot.drive_to(*place)? {
                self.see(&seen)?;
            }
        }
        Ok(())
    }

    /// Drives to `goal` by its own map, until it is there or gives up.
    fn go_to(&mut self, goal: Vector2<f64>, guide: &mut Guide) -> Result<GoalSummary, DriveError> {
        let began = self.robot.now();
        guide
            .go_to(goal, None)
            .map_err(|source| DriveError::Goal { goal, source })?;
        let mut progress = Progress::Waiting;
        let mut speeds = Speeds::default();
        while !matches!(progress, Progress::Arrived | Progress::GaveUp(_)) {
            for seen in self.robot.go(speeds.forward, speeds.turn_rate)? {
                let corrections = self.mapper.corrections();
                let Some(points) = self.see(&seen)? else { continue };
                if self.mapper.corrections() != corrections {
                    guide.renew_map(self.mapper.map()?)?;
                }
                progress = guide.step(&points, &self.mapper.pose())?;
                speeds = progress.speeds();
            }
        }
        Ok(GoalSummary {
            goal,
            gave_up: match progress {
                Progress::GaveUp(reason) => Some(reason),
                _ => None,
            },
            took: Time::new::<second>(self.robot.now().as_seconds() - began.as_seconds()),
            off: Length::new::<meter>((position(&self.robot.pose()) - goal).norm()),
        })
    }

    /// The least distance from the side of the robot to a wall of `plan` on its whole way.
    fn nearest(&self, plan: &FloorPlan) -> Length {
        let distances = self.robot.way().flat_map(|place| {
            plan.walls()
                .iter()
                .map(move |wall| (wall.nearest(place) - place).norm())
        });
        Length::new::<meter>(distances.fold(f64::INFINITY, f64::min)) - LidarRobot::radius()
    }
}

/// Maps the building of `config`, drives to its goals one after the other, and writes the results. See the [module](self)
/// for what these are. It goes on to the next goal if it gives one up.
///
/// # Errors
///
/// Returns a [`DriveError`] if the floor plan has no way or no goal is given, if the robot doesn't fit where a goal is, if a
/// number can't be used, or if a result can't be written. Not if the robot gives up or touches something: see
/// [`DriveSummary::is_success`].
///
/// # Examples
///
/// ```no_run
/// use brant_cli::drive::{DriveConfig, DriveError, run};
/// use brant_world::FloorPlan;
/// use strapdown::nalgebra::Vector2;
///
/// let summary = run(&DriveConfig {
///     plan: FloorPlan::office()?,
///     goals: vec![Vector2::new(7.5, 9.5)],
///     seed: 1,
///     output: "target/drive".into(),
/// })?;
/// println!("{summary}");
/// # Ok::<(), DriveError>(())
/// ```
pub fn run(config: &DriveConfig) -> Result<DriveSummary, DriveError> {
    if config.plan.way().is_empty() {
        return Err(DriveError::NoWay);
    }
    if config.goals.is_empty() {
        return Err(DriveError::NoGoal);
    }
    // Before the drive, so that a folder that can't be made costs no time.
    fs::create_dir_all(&config.output).map_err(|source| DriveError::Write {
        path: config.output.clone(),
        source,
    })?;
    let mut drive = Drive::new(&config.plan, config.seed)?;
    drive.map(config.plan.way())?;
    let mapped_in = Time::new::<second>(drive.robot.now().as_seconds());
    let places_before = drive.robot.way().count();
    let mut guide = Guide::new(drive.mapper.map()?, GuideConfig::new(LidarRobot::radius()))?;
    let goals = config.goals.iter().map(|goal| drive.go_to(*goal, &mut guide));
    let goals = goals.collect::<Result<_, _>>()?;

    let map = drive.mapper.map()?;
    map.save(config.output.join("map.yaml"))?;
    let way: Vec<_> = drive.robot.way().collect();
    let picture = picture::svg(map, way.split_at(places_before.min(way.len())), &config.goals);
    let path = config.output.join("drive.svg");
    fs::write(&path, picture).map_err(|source| DriveError::Write { path, source })?;
    Ok(DriveSummary {
        plan: config.plan.name().to_owned(),
        mapped_in,
        goals,
        nearest: drive.nearest(&config.plan),
    })
}

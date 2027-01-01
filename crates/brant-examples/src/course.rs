//! Exercises for a course, and the score of whoever solves them: a small robot with a lidar that has to get somewhere.
//!
//! A solution is a [`Steering`]. [`score`] drives it through a [`Task`] ten times, each time with other errors of the sensors.

use std::error::Error;
use std::fmt;
use std::thread;

use brant::map::{LaserScan, PoseHistory, ScanPoints};
use brant::route::Speeds;
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Seen, navigator, position};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{Estimator, Micros, PlanarNavigator, PlanarPose};
use strapdown_physics::Seed;

/// How many times each task is driven.
pub const RUNS: u32 = 10;

/// The robot has arrived when its middle is this near to the goal, in metres.
pub const NEAR_ENOUGH: f64 = 0.25;

/// What a solution returns. Any error will do.
pub type Result<T> = std::result::Result<T, Box<dyn Error + Send + Sync>>;

/// What the robot knows after each turn of its lidar, ten times a second.
#[derive(Debug)]
pub struct View<'a> {
    /// Where it has to go, north and east in metres.
    pub goal: Vector2<f64>,
    /// Where it is, if its wheels are right. They are a little wrong, and the errors add up.
    pub pose: PlanarPose,
    /// What the lidar saw: points ahead and to the right of the robot, in metres.
    pub points: &'a [Vector2<f64>],
    /// The same as it came from the lidar.
    pub scan: LaserScan<'a>,
    /// Where the robot was in the last half second, by its wheels.
    pub history: &'a PoseHistory,
}

impl View<'_> {
    /// Where the goal is, as the robot sees it: how far, and how far to the right of where it points.
    ///
    /// `pose` is where you think that the robot is, such as [`pose`](Self::pose).
    pub fn way_to_goal(&self, pose: &PlanarPose) -> (Length, Angle) {
        let way = self.goal - position(pose);
        let turn = way.y.atan2(way.x) - pose.heading.value;
        let turn = turn.sin().atan2(turn.cos());
        (
            Length::new::<meter>(way.norm()),
            Angle {
                value: turn,
                ..Angle::default()
            },
        )
    }
}

/// A solution.
pub trait Steering {
    /// How fast the robot should drive and turn from now on.
    ///
    /// # Errors
    ///
    /// Any error ends the scoring, so that a mistake in the program isn't taken for a slow robot.
    fn steer(&mut self, view: &View<'_>) -> Result<Speeds>;
}

impl<F: FnMut(&View<'_>) -> Speeds> Steering for F {
    fn steer(&mut self, view: &View<'_>) -> Result<Speeds> {
        Ok(self(view))
    }
}

/// An exercise.
#[derive(Clone, Debug)]
pub struct Task {
    /// What it is called.
    pub name: &'static str,
    /// The floor, with the place where the robot starts.
    pub plan: FloorPlan,
    /// The places to go to, one after the other, north and east in metres.
    pub goals: Vec<Vector2<f64>>,
    /// It has to be there after so many seconds.
    pub time: f64,
}

impl Task {
    /// The exercises, from the easiest on.
    ///
    /// # Errors
    ///
    /// None in practice: the floor plans are good.
    pub fn all() -> Result<Vec<Self>> {
        let hall = |more: &str| {
            let text = format!(
                "name = \"hall\"\nstart = {{ north = 1.0, east = 1.0, heading_deg = 0.0 }}\n\
                 walls = [[[0.0, 0.0], [8.0, 0.0], [8.0, 8.0], [0.0, 8.0], [0.0, 0.0]]{more}]"
            );
            FloorPlan::from_toml(&text)
        };
        let places = |places: &[[f64; 2]]| places.iter().copied().map(Vector2::from).collect();
        Ok(vec![
            Self {
                name: "an empty hall",
                plan: hall("")?,
                goals: places(&[[6.0, 6.0], [2.0, 5.0]]),
                time: 60.0,
            },
            Self {
                name: "boxes in the way",
                plan: hall(
                    ", [[3.0, 2.8], [3.0, 4.2], [4.2, 4.2], [4.2, 2.8], [3.0, 2.8]], \
                     [[4.6, 5.4], [4.6, 6.4], [5.2, 6.4], [5.2, 5.4], [4.6, 5.4]]",
                )?,
                goals: places(&[[6.5, 6.5], [1.5, 5.0]]),
                time: 90.0,
            },
            Self {
                name: "twice round the block",
                plan: FloorPlan::ring()?,
                goals: {
                    let way = FloorPlan::ring()?.way().to_vec();
                    way.iter().chain(&way).copied().collect()
                },
                time: 400.0,
            },
        ])
    }
}

/// How ten runs went.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Score {
    /// In how many of them the robot got to all its goals in time and touched nothing: the points.
    pub points: u32,
    /// In how many it touched something, which ends the run.
    pub touched: u32,
    /// In how many it ran out of time.
    pub late: u32,
    /// How long those that count took, on average, in seconds.
    pub time: Option<f64>,
}

impl fmt::Display for Score {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Self {
            points, touched, late, ..
        } = self;
        write!(formatter, "{points:6}{touched:9}{late:9}")?;
        match self.time {
            Some(time) => write!(formatter, "{time:10.0} s"),
            None => write!(formatter, "{:>12}", "-"),
        }
    }
}

/// How a run ended.
enum End {
    Arrived { after: f64 },
    Touched,
    Late,
}

/// Lets a new solution of `make` drive through the task in each of ten runs. The same solution always gets the same score.
///
/// # Errors
///
/// Returns the first error of a solution, or an error if the time of the task isn't finite or the simulator can't go on.
pub fn score<S: Steering>(task: &Task, make: impl Fn() -> Result<S> + Sync) -> Result<Score> {
    if !task.time.is_finite() {
        return Err("the time of a task has to be a finite number".into());
    }
    let make = &make;
    let mut ends: Vec<Result<End>> = (0..RUNS).map(|_| Ok(End::Late)).collect();
    thread::scope(|scope| {
        for (seed, end) in (1..).zip(&mut ends) {
            scope.spawn(move || *end = make().and_then(|mut solution| drive(task, &mut solution, seed)));
        }
    });
    let mut score = Score::default();
    let mut times = 0.0;
    for end in ends {
        match end? {
            End::Arrived { after } => {
                score.points = score.points.saturating_add(1);
                times += after;
            }
            End::Touched => score.touched = score.touched.saturating_add(1),
            End::Late => score.late = score.late.saturating_add(1),
        }
    }
    score.time = (score.points > 0).then(|| times / f64::from(score.points));
    Ok(score)
}

/// Where the robot is by its wheels.
struct Wheels {
    navigator: PlanarNavigator,
    history: PoseHistory,
}

fn drive(task: &Task, solution: &mut impl Steering, seed: u64) -> Result<End> {
    let mut robot = LidarRobot::new(task.plan.clone(), LidarConfig::small(), Seed::single(seed))?;
    let mut wheels = Wheels {
        navigator: navigator(task.plan.start())?,
        history: PoseHistory::new(Micros(500_000)),
    };
    let mut goals = task.goals.iter().copied();
    let Some(mut goal) = goals.next() else {
        return Ok(End::Arrived { after: 0.0 });
    };
    let mut speeds = Speeds::default();
    loop {
        if robot.now().as_seconds() > task.time {
            return Ok(End::Late);
        }
        for seen in robot.go(speeds.forward, speeds.turn_rate)? {
            let scan = match &seen {
                Seen::Sensor(event) => {
                    wheels.navigator.handle(event, &mut |_| {})?;
                    wheels.history.push(event.available_at, wheels.navigator.pose())?;
                    continue;
                }
                Seen::Scan(scan) => scan.view(),
            };
            let pose_at = |time| wheels.history.at(time).unwrap_or_else(|| task.plan.start());
            let points = ScanPoints::straighten(&scan, &PlanarPose::default(), pose_at)?;
            let view = View {
                goal,
                pose: wheels.navigator.pose(),
                points: points.points(),
                scan,
                history: &wheels.history,
            };
            speeds = solution.steer(&view)?;
        }
        if robot.is_at_a_wall()? {
            return Ok(End::Touched);
        }
        // Where it truly is counts.
        if (position(&robot.pose()) - goal).norm() < NEAR_ENOUGH {
            match goals.next() {
                Some(next) => goal = next,
                None => {
                    return Ok(End::Arrived {
                        after: robot.now().as_seconds(),
                    });
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use strapdown::uom::si::f64::{AngularVelocity, Velocity};
    use strapdown::uom::si::{angular_velocity::radian_per_second, velocity::meter_per_second};

    use super::*;

    fn ahead(forward: f64) -> Speeds {
        Speeds {
            forward: Velocity::new::<meter_per_second>(forward),
            turn_rate: AngularVelocity::new::<radian_per_second>(0.0),
        }
    }

    fn hall(goals: &[[f64; 2]]) -> Task {
        let mut hall = Task::all().unwrap().remove(0);
        hall.goals = goals.iter().copied().map(Vector2::from).collect();
        hall
    }

    #[test]
    fn a_robot_that_reaches_all_goals_gets_all_points() {
        // Both are straight ahead of it.
        let task = hall(&[[3.0, 1.0], [5.0, 1.0]]);
        let score = score(&task, || Ok(|_: &View<'_>| ahead(0.4))).unwrap();
        assert_eq!((score.points, score.touched, score.late), (RUNS, 0, 0));
        // 3.75 m at 0.4 m/s.
        assert!((score.time.unwrap() - 9.4).abs() < 1.0, "{score:?}");
    }

    #[test]
    fn a_robot_at_a_wall_gets_no_point() {
        let score = score(&hall(&[[1.0, 6.0]]), || Ok(|_: &View<'_>| ahead(0.4))).unwrap();
        assert_eq!((score.points, score.touched, score.time), (0, RUNS, None));
    }

    #[test]
    fn a_robot_that_stands_still_is_late() {
        let score = score(&hall(&[[1.0, 6.0]]), || Ok(|_: &View<'_>| ahead(0.0))).unwrap();
        assert_eq!((score.points, score.late), (0, RUNS));
    }

    /// Nothing would end a run then.
    #[test]
    fn a_task_without_an_end_is_refused() {
        for time in [f64::NAN, f64::INFINITY] {
            let task = Task {
                time,
                ..hall(&[[1.0, 6.0]])
            };
            assert!(score(&task, || Ok(|_: &View<'_>| ahead(0.0))).is_err(), "{time}");
        }
    }

    struct Broken;

    impl Steering for Broken {
        fn steer(&mut self, _: &View<'_>) -> Result<Speeds> {
            Err("divided by zero".into())
        }
    }

    #[test]
    fn a_mistake_in_a_solution_is_not_hidden() {
        let score = score(&hall(&[[1.0, 6.0]]), || Ok(Broken));
        assert_eq!(score.unwrap_err().to_string(), "divided by zero");
    }

    #[test]
    fn the_goal_is_seen_from_the_robot() {
        let pose = PlanarPose {
            heading: Angle {
                value: std::f64::consts::FRAC_PI_2,
                ..Angle::default()
            },
            ..PlanarPose::default()
        };
        let history = PoseHistory::new(Micros(500_000));
        let view = View {
            goal: Vector2::new(2.0, 0.0),
            pose,
            points: &[],
            scan: LaserScan {
                started_at: Micros(0),
                duration: Micros(100_000),
                first_angle: Angle::default(),
                angle_step: Angle::default(),
                smallest_range: Length::default(),
                largest_range: Length::default(),
                ranges: &[],
            },
            history: &history,
        };
        // It points east, so what is in the north is on its left.
        let (distance, turn) = view.way_to_goal(&pose);
        assert!((distance.value - 2.0).abs() < 1e-9);
        assert!((turn.value + std::f64::consts::FRAC_PI_2).abs() < 1e-9);
    }
}

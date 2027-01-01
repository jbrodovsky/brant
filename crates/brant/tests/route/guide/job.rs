//! Whether a robot gets unstuck by itself, and does the whole job.

use super::{OFFICE, config, office, points_of, with_box};
use brant::route::{Attempt, Guide, Job, JobProgress, Lane, Reason, RouteError, Speeds, Stop, Traffic};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Seen, position};
use strapdown::Micros;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::{Length, Time};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::uom::si::time::second;
use strapdown_physics::Seed;

/// The near half of the corridor, and the far one.
const NEAR: [f64; 2] = [5.5, 3.0];
const FAR: [f64; 2] = [5.5, 9.0];
/// A room in the near half.
const NEAR_ROOM: [f64; 2] = [3.0, 2.5];

/// The office with a box that closes the corridor between the two.
fn closed() -> FloorPlan {
    with_box([4.6, 5.0], [6.4, 5.6])
}

fn wait(seconds: f64) -> Attempt {
    Attempt::Wait(Time::new::<second>(seconds))
}

fn back_up(centimeters: f64) -> Attempt {
    Attempt::BackUp(Length::new::<centimeter>(centimeters))
}

struct Drive {
    robot: LidarRobot,
    job: Job,
    speeds: Speeds,
    /// What it tried so far.
    tried: Vec<Attempt>,
    /// Whether the wheels turn without moving the robot.
    is_stuck: bool,
}

impl Drive {
    fn new(plan: FloorPlan, stops: &[[f64; 2]]) -> Self {
        let stops = stops.iter().map(|place| Stop {
            place: Vector2::from(*place),
            heading: None,
        });
        let guide = Guide::new(&OFFICE, config()).unwrap();
        Self {
            robot: LidarRobot::new(plan, LidarConfig::small(), Seed::single(1)).unwrap(),
            job: Job::new(guide, stops.collect()).unwrap(),
            speeds: Speeds::default(),
            tried: Vec::new(),
            is_stuck: false,
        }
    }

    fn with_attempts(mut self, attempts: &[Attempt]) -> Self {
        self.job = self.job.with_attempts(attempts.to_vec()).unwrap();
        self
    }

    /// Goes on for 10 ms, and touches nothing.
    fn tick(&mut self) -> Option<JobProgress> {
        let mut last = None;
        let speeds = if self.is_stuck { Speeds::default() } else { self.speeds };
        for seen in self.robot.go(speeds.forward, speeds.turn_rate).unwrap() {
            let Seen::Scan(scan) = seen else { continue };
            let points = points_of(&scan, |time| self.robot.pose_at(time));
            let progress = self.job.step(&points, &self.robot.pose_at(points.taken_at())).unwrap();
            // Each attempt begins with a standstill.
            if let JobProgress::Trying(attempt, speeds) = progress
                && speeds == Speeds::default()
                && self.tried.last() != Some(&attempt)
            {
                self.tried.push(attempt);
            }
            self.speeds = progress.speeds();
            last = Some(progress);
        }
        assert!(!self.robot.is_at_a_wall().unwrap(), "at {:?}", self.robot.pose());
        last
    }

    /// Drives until the robot is somewhere, has given up or is done.
    fn go(&mut self) -> JobProgress {
        for _ in 0..30_000 {
            let Some(progress) = self.tick() else { continue };
            if matches!(
                progress,
                JobProgress::At(_) | JobProgress::GaveUp(..) | JobProgress::Done
            ) {
                return progress;
            }
        }
        panic!("still driving after five minutes, at {:?}", self.robot.pose());
    }

    fn go_for(&mut self, seconds: u32) {
        for _ in 0..seconds.saturating_mul(100) {
            self.tick();
        }
    }

    fn off(&self, place: [f64; 2]) -> f64 {
        (position(&self.robot.pose()) - Vector2::from(place)).norm()
    }
}

#[test]
fn it_goes_to_each_stop_and_waits_there() {
    let mut drive = Drive::new(office(), &[NEAR, FAR]);
    assert_eq!(drive.go(), JobProgress::At(0));
    assert!(drive.off(NEAR) < 0.06);
    drive.go_for(20);
    assert_eq!(drive.go(), JobProgress::At(0));
    drive.job.carry_on();
    assert_eq!(drive.go(), JobProgress::At(1));
    assert!(drive.off(FAR) < 0.06);
    drive.job.carry_on();
    assert_eq!(drive.go(), JobProgress::Done);
    assert_eq!((drive.tried, drive.speeds), (vec![], Speeds::default()));
}

#[test]
fn it_gets_there_once_a_box_is_taken_away() {
    let mut drive = Drive::new(closed(), &[FAR]);
    drive.go_for(40);
    drive.robot.change_plan(office());
    assert_eq!(drive.go(), JobProgress::At(0));
    assert!(drive.off(FAR) < 0.06);
}

#[test]
fn it_tries_all_in_order_then_says_why_and_goes_on() {
    let attempts = [Attempt::LookAround, back_up(30.0), wait(3.0), Attempt::Forget];
    let mut drive = Drive::new(closed(), &[FAR, NEAR]).with_attempts(&attempts);
    assert_eq!(drive.go(), JobProgress::GaveUp(0, Reason::NoWay));
    assert_eq!(drive.tried, attempts);
    // It stays so.
    drive.go_for(5);
    assert_eq!(drive.go(), JobProgress::GaveUp(0, Reason::NoWay));
    drive.job.carry_on();
    assert_eq!(drive.go(), JobProgress::At(1));
}

/// The robot saw the box, and is in a room when that is taken away. From there it can't see that the corridor is free.
#[test]
fn it_forgets_a_box_that_is_gone() {
    for (attempts, end) in [
        (vec![], JobProgress::GaveUp(1, Reason::NoWay)),
        (vec![Attempt::Forget], JobProgress::At(1)),
    ] {
        let mut drive = Drive::new(closed(), &[NEAR_ROOM, FAR]).with_attempts(&attempts);
        assert_eq!(drive.go(), JobProgress::At(0));
        drive.robot.change_plan(office());
        drive.job.carry_on();
        assert_eq!(drive.go(), end);
    }
}

/// A box stands in its lane, and to back up would be against the traffic behind it.
#[test]
fn it_does_not_back_up_against_its_lane() {
    let lane = |ends: [[f64; 2]; 2]| {
        let ends = ends.map(Vector2::from).to_vec();
        Lane::new(ends, Length::new::<meter>(1.8), Traffic::OneWay).unwrap()
    };
    let east = lane([[5.5, 0.0], [5.5, 16.0]]);
    let stop = Stop {
        place: FAR.into(),
        heading: None,
    };
    let guide = Guide::new(&OFFICE, config()).unwrap();
    for (lanes, is_back) in [(vec![], true), (vec![east], false)] {
        let mut drive = Drive::new(closed(), &[FAR]);
        drive.job = Job::new(guide.clone().with_lanes(lanes), vec![stop]).unwrap();
        drive = drive.with_attempts(&[back_up(20.0)]);
        let mut farthest = f64::NEG_INFINITY;
        let mut back = 0.0_f64;
        for _ in 0..6000 {
            drive.tick();
            let east = position(&drive.robot.pose()).y;
            farthest = farthest.max(east);
            back = back.max(farthest - east);
        }
        assert_eq!(drive.go(), JobProgress::GaveUp(0, Reason::NoWay));
        assert_eq!(back > 0.15, is_back, "{back}");
        assert!(is_back || back < 0.02, "{back}");
    }
}

/// How far the robot is from where it was when it began to back up, in metres, and how long that took in seconds.
fn backed_up(plan: FloorPlan, way: f64) -> (f64, f64) {
    let mut drive = Drive::new(plan, &[FAR]).with_attempts(&[back_up(way), wait(60.0)]);
    while drive.tried.is_empty() {
        drive.tick();
    }
    let (from, began) = (position(&drive.robot.pose()), drive.robot.now());
    while drive.tried.len() < 2 {
        drive.tick();
    }
    let took = drive.robot.now().as_seconds() - began.as_seconds();
    ((position(&drive.robot.pose()) - from).norm(), took)
}

#[test]
fn it_backs_up_as_far_as_it_should_or_can() {
    let (way, _) = backed_up(closed(), 50.0);
    assert!((way - 0.5).abs() < 0.05, "{way} m");
    // The end of the corridor is behind it. `tick` checks that it doesn't touch that.
    let (way, seconds) = backed_up(closed(), 5_000.0);
    assert!(way < 5.0 && seconds < 60.0, "{way} m in {seconds} s");
}

/// Its lidar shows a free way behind it, but it doesn't move.
#[test]
fn it_goes_on_to_the_next_attempt_when_its_wheels_are_stuck() {
    let mut drive = Drive::new(closed(), &[FAR]).with_attempts(&[back_up(20.0), wait(3.0)]);
    while drive.tried.is_empty() {
        drive.tick();
    }
    drive.is_stuck = true;
    let began = drive.robot.now();
    assert_eq!(drive.go(), JobProgress::GaveUp(0, Reason::NoWay));
    assert_eq!(drive.tried, [back_up(20.0), wait(3.0)]);
    let took = drive.robot.now().as_seconds() - began.as_seconds();
    assert!((13.0..60.0).contains(&took), "{took} s");
}

#[test]
fn a_stop_can_be_left_out_on_the_way() {
    let mut drive = Drive::new(office(), &[FAR, NEAR]);
    drive.go_for(2);
    drive.job.carry_on();
    assert_eq!(drive.go(), JobProgress::At(1));
    assert!(drive.robot.now() < Micros(15_000_000));
}

#[test]
fn a_job_without_stops_is_done_at_once() {
    assert_eq!(Drive::new(office(), &[]).go(), JobProgress::Done);
}

#[test]
fn a_job_that_can_not_be_done_is_refused() {
    let guide = Guide::new(&OFFICE, config()).unwrap();
    let in_a_wall = Stop {
        place: Vector2::new(4.55, 5.0),
        heading: None,
    };
    let refused = Job::new(guide.clone(), vec![in_a_wall]);
    assert!(matches!(refused, Err(RouteError::GoalTaken)));
    for wrong in [
        wait(0.0),
        wait(f64::NAN),
        back_up(-1.0),
        Attempt::BackUp(Length::new::<meter>(f64::INFINITY)),
    ] {
        let refused = Job::new(guide.clone(), vec![]).unwrap().with_attempts(vec![wrong]);
        assert!(matches!(refused, Err(RouteError::Number(_))), "{wrong:?}");
    }
}

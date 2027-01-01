//! Many places one after the other, and what a robot tries when it is stuck.

use crate::map::{OccupancyGrid, ScanPoints};
use strapdown::PlanarPose;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::{Angle, Length, Time};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::uom::si::time::second;

use crate::route::driver::{Drive, Driver, Speeds};
use crate::route::error::check_positive;
use crate::route::{Guide, Progress, Reason, RouteError};

/// A place where the robot has something to do.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stop {
    /// Where it is on the map, north and east in metres.
    pub place: Vector2<f64>,
    /// Where the robot points there, if that matters.
    pub heading: Option<Angle>,
}

/// What a robot can try when it isn't getting anywhere. After each, it sets out for the same place again.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Attempt {
    /// Forgets what the lidar saw, but not the map. It helps if something is gone from where the robot can't see it now.
    Forget,
    /// Backs up in a straight line for so far, or until something is behind it. It makes room for others, and for the robot. If its
    /// wheels are stuck, it ends when the robot hasn't moved for the [`patience`](crate::route::GuideConfig::patience) of its guide. It never
    /// backs up against a one-way [`Lane`](crate::route::Lane).
    BackUp(Length),
    /// Turns once on the spot. It helps a lidar that doesn't see all around.
    LookAround,
    /// Stands still for so long. It helps if somebody is in the way.
    Wait(Time),
}

/// How a [`Job`] goes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum JobProgress {
    /// The robot is on its way to a stop. The wheels should do this.
    Driving(Speeds),
    /// Something is in the way. The robot should stand still, and goes on by itself as soon as it can.
    Waiting,
    /// It is stuck, and tries this. The wheels should do what the speeds say.
    Trying(Attempt, Speeds),
    /// It is at the stop with this number, counted from zero. It stays until [`Job::carry_on`].
    At(usize),
    /// It has tried everything, and didn't get to the stop with this number. It stands still until [`Job::carry_on`].
    GaveUp(usize, Reason),
    /// It has been at every stop, or given it up.
    Done,
}

impl JobProgress {
    /// What the wheels should do.
    pub fn speeds(&self) -> Speeds {
        match self {
            Self::Driving(speeds) | Self::Trying(_, speeds) => *speeds,
            Self::Waiting | Self::At(_) | Self::GaveUp(..) | Self::Done => Speeds::default(),
        }
    }
}

/// An attempt that has begun.
#[derive(Clone, Copy, Debug)]
struct Trying {
    attempt: Attempt,
    /// Where the robot was then, in metres.
    from: Vector2<f64>,
    /// How many seconds ago that was.
    since: f64,
    /// The farthest it has backed up, in metres, and after how many seconds it got there.
    farthest: (f64, f64),
}

/// The robot has backed up farther if it is by so much, in metres. Less can be an error of its place.
const FARTHER: f64 = 0.01;

impl Trying {
    /// For how many seconds the robot, which is `way` metres from where it began, hasn't got any farther.
    fn seconds_without_progress(&mut self, way: f64) -> f64 {
        if way > self.farthest.0 + FARTHER {
            self.farthest = (way, self.since);
        }
        self.since - self.farthest.1
    }
}

#[derive(Clone, Copy, Debug)]
enum State {
    /// It has a goal from its guide.
    Driving,
    /// Stuck, for this reason.
    Stuck(Trying, Reason),
    At,
    GaveUp(Reason),
}

/// Sends a robot to many places, one after the other. When it is stuck, it tries what [`with_attempts`](Self::with_attempts) says,
/// in that order. If it still can't get to a place, it says why.
///
/// It is a plain state machine around a [`Guide`]. Call [`step`](Self::step) for each scan of the lidar, and
/// [`carry_on`](Self::carry_on) once the robot has done what it had to do at a stop.
///
/// Each stop has all attempts again. So a job always ends, if nobody takes forever at a stop.
#[derive(Clone, Debug)]
pub struct Job {
    guide: Guide,
    stops: Vec<Stop>,
    attempts: Vec<Attempt>,
    /// Which stop is the next, or the one where it is.
    stop: usize,
    /// How many attempts it has made on the way to it.
    tried: usize,
    state: State,
}

impl Job {
    /// Sends the robot of `guide` to these stops. When it is stuck, it forgets what it has seen, backs up 20 cm, looks around, and
    /// waits, first for ten seconds and then for thirty. After each of these, it tries to get there again.
    ///
    /// # Errors
    ///
    /// Returns [`RouteError::GoalTaken`] if the robot doesn't fit at one of the stops, by the map alone, and
    /// [`RouteError::Number`] if a heading isn't finite.
    pub fn new(mut guide: Guide, stops: Vec<Stop>) -> Result<Self, RouteError> {
        // The first one comes last, so that the robot sets out for it.
        for stop in stops.iter().rev() {
            guide.go_to(stop.place, stop.heading)?;
        }
        Ok(Self {
            guide,
            stops,
            attempts: vec![
                Attempt::Forget,
                Attempt::BackUp(Length::new::<centimeter>(20.0)),
                Attempt::LookAround,
                Attempt::Wait(Time::new::<second>(10.0)),
                Attempt::Wait(Time::new::<second>(30.0)),
            ],
            stop: 0,
            tried: 0,
            state: State::Driving,
        })
    }

    /// Tries these when the robot is stuck, in this order, and each once for each stop. To try something twice, name it twice.
    /// Without any, it gives up at once.
    ///
    /// # Errors
    ///
    /// Returns [`RouteError::Number`] if a length or a time isn't a positive number.
    pub fn with_attempts(mut self, attempts: Vec<Attempt>) -> Result<Self, RouteError> {
        for attempt in &attempts {
            match attempt {
                Attempt::BackUp(way) => check_positive(way.get::<meter>(), "length of the way back")?,
                Attempt::Wait(time) => check_positive(time.get::<second>(), "time to wait")?,
                Attempt::Forget | Attempt::LookAround => {}
            }
        }
        self.attempts = attempts;
        Ok(self)
    }

    /// Takes a new map, as [`Guide::renew_map`] does.
    ///
    /// # Errors
    ///
    /// Returns [`RouteError::Number`] if the cells of the map can't be used.
    pub fn renew_map(&mut self, map: &OccupancyGrid) -> Result<(), RouteError> {
        self.guide.renew_map(map)
    }

    /// Goes on to the next stop. While the robot is still on its way to one, it leaves that one out.
    pub fn carry_on(&mut self) {
        self.stop = self.stop.saturating_add(1);
        self.tried = 0;
        self.set_out(Reason::NoWay);
    }

    /// What to do until the next scan. `pose` is where the robot was on the map at the end of this one.
    ///
    /// # Errors
    ///
    /// Returns [`RouteError::Map`] if the pose isn't finite, or so far off that the map would get too large. The robot should stop
    /// then.
    pub fn step(&mut self, scan: &ScanPoints, pose: &PlanarPose) -> Result<JobProgress, RouteError> {
        if self.stop >= self.stops.len() {
            self.guide.step(scan, pose)?;
            return Ok(JobProgress::Done);
        }
        match self.state {
            State::Driving => {
                let progress = self.guide.step(scan, pose)?;
                Ok(self.take(progress, pose))
            }
            State::Stuck(trying, reason) => self.go_on_trying(trying, reason, scan, pose),
            State::At => {
                self.guide.step(scan, pose)?;
                Ok(JobProgress::At(self.stop))
            }
            State::GaveUp(reason) => {
                self.guide.step(scan, pose)?;
                Ok(JobProgress::GaveUp(self.stop, reason))
            }
        }
    }

    /// Takes what the guide says.
    fn take(&mut self, progress: Progress, pose: &PlanarPose) -> JobProgress {
        match progress {
            Progress::Driving(speeds) => JobProgress::Driving(speeds),
            Progress::Waiting => JobProgress::Waiting,
            Progress::Arrived => {
                self.state = State::At;
                JobProgress::At(self.stop)
            }
            Progress::GaveUp(reason) => self.get_stuck(reason, pose),
        }
    }

    /// Begins the next attempt, or gives up if there is none.
    fn get_stuck(&mut self, reason: Reason, pose: &PlanarPose) -> JobProgress {
        let Some(attempt) = self.attempts.get(self.tried).copied() else {
            self.state = State::GaveUp(reason);
            return JobProgress::GaveUp(self.stop, reason);
        };
        self.tried = self.tried.saturating_add(1);
        let trying = Trying {
            attempt,
            from: position(pose),
            since: 0.0,
            farthest: (0.0, 0.0),
        };
        self.state = State::Stuck(trying, reason);
        JobProgress::Trying(attempt, Speeds::default())
    }

    fn go_on_trying(
        &mut self,
        mut trying: Trying,
        reason: Reason,
        scan: &ScanPoints,
        pose: &PlanarPose,
    ) -> Result<JobProgress, RouteError> {
        trying.since += self.guide.interval().get::<second>();
        let backed_up = (position(pose) - trying.from).norm();
        let is_moving = trying.seconds_without_progress(backed_up) < self.guide.patience().get::<second>();
        let next = match trying.attempt {
            Attempt::Forget => {
                self.guide.forget_seen()?;
                None
            }
            Attempt::BackUp(way) if is_moving && backed_up < way.get::<meter>() && self.guide.may_back_up(pose) => {
                let drive = self.guide.manoeuvre(scan, pose, Driver::back_up)?;
                // Something is behind it, so it can't get farther.
                Some(drive).filter(|drive| *drive != Drive::Waiting)
            }
            Attempt::LookAround if trying.since < self.guide.seconds_for_a_turn() => {
                Some(self.guide.manoeuvre(scan, pose, |driver, _, seen| driver.turn(seen))?)
            }
            Attempt::Wait(time) if trying.since < time.get::<second>() => {
                Some(self.guide.manoeuvre(scan, pose, |driver, _, _| stand_still(driver))?)
            }
            Attempt::BackUp(_) | Attempt::LookAround | Attempt::Wait(_) => None,
        };
        if let Some(drive) = next {
            self.state = State::Stuck(trying, reason);
            let speeds = match drive {
                Drive::Moving(speeds) => speeds,
                Drive::Waiting | Drive::Arrived => Speeds::default(),
            };
            return Ok(JobProgress::Trying(trying.attempt, speeds));
        }
        self.set_out(reason);
        Ok(JobProgress::Trying(trying.attempt, Speeds::default()))
    }

    /// Sets out for the present stop, from a standstill. A new map can say that the robot doesn't fit there any more.
    fn set_out(&mut self, reason: Reason) {
        self.guide.stop();
        let Some(stop) = self.stops.get(self.stop) else {
            return;
        };
        self.state = match self.guide.go_to(stop.place, stop.heading) {
            Ok(()) => State::Driving,
            Err(_) => State::GaveUp(reason),
        };
    }
}

const fn stand_still(driver: &mut Driver) -> Drive {
    driver.stop();
    Drive::Waiting
}

fn position(pose: &PlanarPose) -> Vector2<f64> {
    Vector2::new(pose.north.get::<meter>(), pose.east.get::<meter>())
}

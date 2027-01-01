//! Onto a dock, by what the robot sees of it.

mod shape;

use crate::map::ScanPoints;
use strapdown::nalgebra::{Rotation2, Vector2};
use strapdown::uom::si::angle::{degree, radian};
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{Angle, AngularVelocity, Length, Velocity};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::uom::si::time::second;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::{NavError, PlanarPose};

pub use self::shape::DockShape;
use crate::route::driver::{Drive, Limits, Speeds};
use crate::route::error::check_positive;
use crate::route::{Guide, Progress, Reason, RouteError};

/// How a robot gets onto its dock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DockWay {
    /// Forwards.
    DriveOn,
    /// Backwards.
    BackIn,
}

/// How a robot docks.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DockConfig {
    /// Forwards or backwards.
    pub way: DockWay,
    /// How far before the dock the robot lines up with it. The last stretch is a straight line of this length.
    pub approach: Length,
    /// How fast it drives on the last stretch, if neither its guide nor a zone wants it to be slower.
    pub speed: Velocity,
    /// It has to be this near to the middle line of the dock in the end, to either side.
    pub nearness: Length,
    /// And point this well where it should.
    pub alignment: Angle,
    /// On the last stretch it stops for whatever is in its way, but it doesn't look at what is farther than the place where it will
    /// stand, less this: there the dock is what it sees.
    pub unchecked: Length,
    /// How often it tries in all, before it gives up.
    pub attempts: u32,
}

impl DockConfig {
    /// Lines up 60 cm before the dock, and drives the rest at 0.1 m/s. It has to end within 1 cm of the middle line and 2° of the
    /// direction, and tries three times.
    pub fn new(way: DockWay) -> Self {
        Self {
            way,
            approach: Length::new::<centimeter>(60.0),
            speed: Velocity::new::<meter_per_second>(0.1),
            nearness: Length::new::<centimeter>(1.0),
            alignment: Angle::new::<degree>(2.0),
            unchecked: Length::new::<centimeter>(10.0),
            attempts: 3,
        }
    }

    fn numbers(&self) -> Result<Numbers, NavError> {
        let numbers = Numbers {
            ahead: match self.way {
                DockWay::DriveOn => 1.0,
                DockWay::BackIn => -1.0,
            },
            approach: self.approach.get::<meter>(),
            speed: self.speed.get::<meter_per_second>(),
            nearness: self.nearness.get::<meter>(),
            alignment: self.alignment.get::<radian>(),
            unchecked: self.unchecked.get::<meter>(),
        };
        check_positive(numbers.approach, "length of the approach to a dock")?;
        check_positive(numbers.speed, "speed onto a dock")?;
        check_positive(numbers.nearness, "nearness to the middle of a dock")?;
        check_positive(numbers.alignment, "alignment on a dock")?;
        check_positive(numbers.unchecked, "unchecked length before a dock")?;
        if self.attempts == 0 {
            return Err(NavError::Invalid {
                what: "attempts to dock: none",
            });
        }
        Ok(numbers)
    }
}

/// The same in metres, radians and seconds.
#[derive(Clone, Copy, Debug)]
struct Numbers {
    /// 1 if the robot drives on forwards, and -1 if it backs in.
    ahead: f64,
    approach: f64,
    speed: f64,
    nearness: f64,
    alignment: f64,
    unchecked: f64,
}

/// How docking goes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DockProgress {
    /// The robot is on its way to the place before the dock. The wheels should do this.
    Approaching(Speeds),
    /// It is on the last stretch.
    Docking(Speeds),
    /// Something is in the way. The robot should stand still, and goes on by itself as soon as it can.
    Waiting,
    /// It ended beside the dock or askew, and drives back out to try again. The number is that of the attempt that failed, from 1.
    Missed(u32, Speeds),
    /// It is on the dock.
    Docked,
    /// It didn't get to the place before the dock, or it missed the dock every time. It stands still.
    GaveUp(Reason),
}

impl DockProgress {
    /// What the wheels should do.
    pub fn speeds(&self) -> Speeds {
        match self {
            Self::Approaching(speeds) | Self::Docking(speeds) | Self::Missed(_, speeds) => *speeds,
            Self::Waiting | Self::Docked | Self::GaveUp(_) => Speeds::default(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum State {
    Approaching,
    Docking,
    /// Back to the place before the dock.
    BackingOut,
    Docked,
    GaveUp(Reason),
}

/// Where the robot is as seen from the dock.
#[derive(Clone, Copy, Debug)]
struct Off {
    /// How far it still has to go along the middle line of the dock, in metres. Negative if it is too far.
    left: f64,
    /// How far it is to the right of that line, as it looks in the direction in which it will stand.
    right: f64,
    /// How far it is turned to the right of that direction, in radians.
    turned: f64,
}

impl Off {
    fn of(pose: &PlanarPose, dock: &PlanarPose, ahead: f64) -> Self {
        let heading = dock.heading.get::<radian>();
        let from_dock = Rotation2::new(-heading) * (position(pose) - position(dock));
        let turned = pose.heading.get::<radian>() - heading;
        Self {
            left: -ahead * from_dock.x,
            right: from_dock.y,
            turned: off_angle(turned),
        }
    }
}

/// How fast a robot comes back to the line, for each metre that it drives: it is back after about three times the inverse.
const BACK_TO_LINE: f64 = 10.0;
/// The slowest that it drives on the last stretch, in m/s, so that it gets there.
const SLOWEST: f64 = 0.02;
/// It gets slower from this many seconds before the end.
const SLOWING: f64 = 1.0;
/// A new sight of the dock counts this much, and what was known before the rest. The sights are noisy.
const NEW: f64 = 0.3;
/// The place before the dock is another one if it has moved by more than this since the guide got it, in metres, or if the dock has
/// turned by more than this, in radians.
const MOVED: (f64, f64) = (0.03, 0.03);
/// The guide gets another one at most every so many seconds.
const NEXT_GOAL: f64 = 1.0;

/// Brings a robot onto a dock: a charger that it drives onto, or a place that it backs into.
///
/// First it drives to a place in front of the dock, as a [`Guide`] does, and turns to it. Then it drives the last stretch in a
/// straight line, slowly, and steers by where it sees the dock: by the [`DockShape`] in the scans of its lidar, or by a pose that
/// you give it, such as from a tag on the dock that a camera sees. If it ends beside the dock, it drives back out and tries again.
///
/// Call [`step`](Self::step) or [`step_seeing`](Self::step_seeing) for each scan of the lidar.
#[derive(Clone, Debug)]
pub struct Docking {
    guide: Guide,
    limits: Limits,
    numbers: Numbers,
    most_attempts: u32,
    /// Where the robot stands when it is docked, as far as it knows.
    dock: PlanarPose,
    /// The place before it that the guide has as its goal, and for how many seconds.
    goal: (Vector2<f64>, Angle),
    since_goal: f64,
    shape: Option<DockShape>,
    state: State,
    /// How many attempts have failed.
    missed: u32,
    /// How fast it drives now, in m/s.
    speed: f64,
    /// For how many seconds something has been in the way.
    waiting: f64,
}

impl Docking {
    /// `dock` is the pose that the robot has on the map when it is docked, as well as you know it.
    ///
    /// # Errors
    ///
    /// Returns [`RouteError::Number`] if a number of the config isn't positive or the pose isn't finite, and
    /// [`RouteError::GoalTaken`] if the robot doesn't fit before the dock, by the map.
    pub fn new(guide: Guide, dock: PlanarPose, config: DockConfig) -> Result<Self, RouteError> {
        let numbers = config.numbers()?;
        if ![dock.north.value, dock.east.value, dock.heading.value]
            .iter()
            .all(|number| number.is_finite())
        {
            return Err(NavError::NonFinite { what: "pose of a dock" }.into());
        }
        let (_, limits) = guide.ground_and_limits();
        let mut docking = Self {
            guide,
            limits,
            numbers,
            most_attempts: config.attempts,
            dock,
            goal: (Vector2::zeros(), Angle::default()),
            since_goal: 0.0,
            shape: None,
            state: State::Approaching,
            missed: 0,
            speed: 0.0,
            waiting: 0.0,
        };
        docking.goal = docking.before();
        let (place, heading) = docking.goal;
        docking.guide.go_to(place, Some(heading))?;
        Ok(docking)
    }

    /// Looks for this shape in each scan, where the dock should be, and steers by it.
    #[must_use]
    pub fn with_shape(mut self, shape: DockShape) -> Self {
        self.shape = Some(shape);
        self
    }

    /// Where the robot stands on the map when it is docked, by all that it has seen so far.
    pub const fn dock(&self) -> PlanarPose {
        self.dock
    }

    /// The guide, to go on with after docking.
    pub fn into_guide(self) -> Guide {
        self.guide
    }

    /// The place before the dock, where the robot lines up, and where it points there.
    fn before(&self) -> (Vector2<f64>, Angle) {
        let heading = self.dock.heading.get::<radian>();
        let ahead = Vector2::new(heading.cos(), heading.sin());
        let place = position(&self.dock) - ahead * (self.numbers.ahead * self.numbers.approach);
        (place, self.dock.heading)
    }

    /// Tells the guide if the place before the dock is another one by now. If the robot doesn't fit there, it goes on to the old one: the
    /// next sights may say something else.
    fn follow_the_dock(&mut self) {
        self.since_goal += self.limits.interval;
        let (now, heading) = self.before();
        let (then, old_heading) = self.goal;
        let turned = off_angle((heading - old_heading).get::<radian>());
        let has_moved = (now - then).norm() > MOVED.0 || turned.abs() > MOVED.1;
        if has_moved && self.since_goal >= NEXT_GOAL {
            self.since_goal = 0.0;
            if self.guide.move_goal(now, Some(heading)).is_ok() {
                self.goal = (now, heading);
            }
        }
    }

    /// What to do until the next scan. `pose` is where the robot was on the map at the end of this one.
    ///
    /// # Errors
    ///
    /// Returns [`RouteError::Map`] if the pose isn't finite, or so far off that the map would get too large. The robot should stop
    /// then.
    pub fn step(&mut self, scan: &ScanPoints, pose: &PlanarPose) -> Result<DockProgress, RouteError> {
        self.step_seeing(scan, pose, None)
    }

    /// The same, when something else than the lidar sees the dock. `seen` is the pose on the map that the robot will have when it
    /// is docked, by that sight and by `pose`. Only how the two lie to each other matters: `pose` may be off.
    ///
    /// # Errors
    ///
    /// As [`step`](Self::step).
    pub fn step_seeing(
        &mut self,
        scan: &ScanPoints,
        pose: &PlanarPose,
        seen: Option<PlanarPose>,
    ) -> Result<DockProgress, RouteError> {
        let by_shape = || self.shape.as_ref().and_then(|shape| shape.find(scan, pose, &self.dock));
        if let Some(seen) = seen.or_else(by_shape) {
            self.see(&seen);
        }
        match self.state {
            State::Approaching => self.approach(scan, pose),
            State::Docking => self.last_stretch(scan, pose, 0.0),
            State::BackingOut => self.last_stretch(scan, pose, self.numbers.approach),
            State::Docked => {
                self.guide.step(scan, pose)?;
                Ok(DockProgress::Docked)
            }
            State::GaveUp(reason) => {
                self.guide.step(scan, pose)?;
                Ok(DockProgress::GaveUp(reason))
            }
        }
    }

    /// Takes a sight of the dock into what is known of it.
    fn see(&mut self, seen: &PlanarPose) {
        let turned = off_angle((seen.heading - self.dock.heading).get::<radian>());
        if !turned.is_finite() || !position(seen).iter().all(|number| number.is_finite()) {
            return;
        }
        self.dock.north += (seen.north - self.dock.north) * NEW;
        self.dock.east += (seen.east - self.dock.east) * NEW;
        self.dock.heading += Angle::new::<radian>(turned * NEW);
    }

    fn approach(&mut self, scan: &ScanPoints, pose: &PlanarPose) -> Result<DockProgress, RouteError> {
        self.follow_the_dock();
        Ok(match self.guide.step(scan, pose)? {
            Progress::Driving(speeds) => DockProgress::Approaching(speeds),
            Progress::Waiting => DockProgress::Waiting,
            Progress::GaveUp(reason) => {
                self.state = State::GaveUp(reason);
                DockProgress::GaveUp(reason)
            }
            Progress::Arrived => {
                (self.state, self.speed, self.waiting) = (State::Docking, 0.0, 0.0);
                DockProgress::Docking(Speeds::default())
            }
        })
    }

    /// Drives along the middle line of the dock until `end` metres before it: onto the dock, or back out.
    fn last_stretch(&mut self, scan: &ScanPoints, pose: &PlanarPose, end: f64) -> Result<DockProgress, RouteError> {
        // The guide keeps track of what the lidar sees, and knows the zones.
        let (mut fastest, mut in_the_way) = (0.0, Vec::new());
        self.guide.manoeuvre(scan, pose, |driver, allowed, points| {
            (fastest, in_the_way) = (self.limits.speed.min(allowed), points.to_vec());
            driver.stop();
            Drive::Waiting
        })?;
        let off = Off::of(pose, &self.dock, self.numbers.ahead);
        let is_out = self.state == State::BackingOut;
        // How far it still has to go, and in which direction of the robot that is.
        let (left, direction) = if is_out {
            (end - off.left, -self.numbers.ahead)
        } else {
            (off.left - end, self.numbers.ahead)
        };
        // Towards the dock, what is as far as the dock is the dock. Away from it, the dock is behind the robot.
        let dock_from = if is_out {
            f64::INFINITY
        } else {
            off.left - self.numbers.unchecked
        };
        if left <= 0.0 && self.speed.abs() <= SLOWEST {
            return Ok(self.arrive(&off));
        }
        if fastest <= 0.0 || self.is_blocked(&in_the_way, direction, left, dock_from) {
            return Ok(self.wait());
        }
        self.waiting = 0.0;
        let most = self.numbers.speed.min(fastest);
        let wanted = (left / SLOWING).min(most).max(SLOWEST.min(most)) * direction;
        self.change_speed(if left <= 0.0 { 0.0 } else { wanted });
        let speeds = Speeds {
            forward: Velocity::new::<meter_per_second>(self.speed),
            turn_rate: AngularVelocity::new::<radian_per_second>(self.turn(&off)),
        };
        Ok(if is_out {
            DockProgress::Missed(self.missed, speeds)
        } else {
            DockProgress::Docking(speeds)
        })
    }

    /// Gets nearer to this speed until the next scan, as far as the robot can. It gets faster and slower alike in both directions.
    fn change_speed(&mut self, wanted: f64) {
        let gets_faster = wanted.abs() > self.speed.abs() && wanted * self.speed >= 0.0;
        let limit = if gets_faster {
            self.limits.faster
        } else {
            self.limits.slower
        };
        let most = limit * self.limits.interval;
        self.speed += (wanted - self.speed).clamp(-most, most);
    }

    /// How fast to turn, to get onto the middle line of the dock and along it. Backwards, the robot steers the other way by itself.
    fn turn(&self, off: &Off) -> f64 {
        let damping = 2.0 * BACK_TO_LINE * self.speed.abs();
        let turn = -damping * off.turned - BACK_TO_LINE * BACK_TO_LINE * self.speed * off.right;
        turn.clamp(-self.limits.turn, self.limits.turn)
    }

    /// The robot stands at the end of the stretch.
    fn arrive(&mut self, off: &Off) -> DockProgress {
        self.speed = 0.0;
        if self.state == State::BackingOut {
            self.state = State::Docking;
            return DockProgress::Docking(Speeds::default());
        }
        if off.right.abs() <= self.numbers.nearness && off.turned.abs() <= self.numbers.alignment {
            self.state = State::Docked;
            self.guide.stop();
            return DockProgress::Docked;
        }
        self.missed = self.missed.saturating_add(1);
        if self.missed >= self.most_attempts {
            self.state = State::GaveUp(Reason::Blocked);
            return DockProgress::GaveUp(Reason::Blocked);
        }
        self.state = State::BackingOut;
        DockProgress::Missed(self.missed, Speeds::default())
    }

    /// Stands still, and gives up when that takes too long.
    fn wait(&mut self) -> DockProgress {
        self.speed = 0.0;
        self.waiting += self.limits.interval;
        if self.waiting > self.guide.patience().get::<second>() {
            self.state = State::GaveUp(Reason::Blocked);
            return DockProgress::GaveUp(Reason::Blocked);
        }
        DockProgress::Waiting
    }

    /// Whether something is on the way of the robot, by the lidar or by a closed zone, as far as it gets until it can stand still. What is farther
    /// ahead than `dock_from` metres is the dock itself.
    fn is_blocked(&self, points: &[Vector2<f64>], direction: f64, left: f64, dock_from: f64) -> bool {
        let reach = self.limits.outline.largest() + self.limits.room;
        let stopping = self.limits.interval * self.speed.abs() + self.speed * self.speed / (2.0 * self.limits.slower);
        let far = (reach + stopping + self.limits.room).min(reach + left).min(dock_from);
        points.iter().any(|point| {
            let ahead = point.x * direction;
            ahead > 0.0 && ahead < far && point.y.abs() < reach
        })
    }
}

/// The same angle, from minus half a turn to half a turn.
fn off_angle(radians: f64) -> f64 {
    radians.sin().atan2(radians.cos())
}

fn position(pose: &PlanarPose) -> Vector2<f64> {
    Vector2::new(pose.north.get::<meter>(), pose.east.get::<meter>())
}

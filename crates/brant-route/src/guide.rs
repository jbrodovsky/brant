//! Brings a robot to a goal on a map, from scan to scan.

use brant_map::{GridConfig, OccupancyGrid, ScanPoints};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::acceleration::meter_per_second_squared;
use strapdown::uom::si::angle::{degree, radian};
use strapdown::uom::si::angular_acceleration::radian_per_second_squared;
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{Acceleration, Angle, AngularAcceleration, AngularVelocity, Length, Time, Velocity};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::uom::si::time::second;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::{NavError, PlanarPose};

use crate::RouteError;
use crate::driver::{Drive, Driver, Limits, Speeds};
use crate::error::check_positive;
use crate::ground::Ground;
use crate::ways::Ways;

/// What a robot can do, and how careful it is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GuideConfig {
    /// The robot fits into a circle of this radius around the middle of its driven wheels.
    pub radius: Length,
    /// How fast it drives at most.
    pub speed: Velocity,
    /// How fast it may turn.
    pub turn_rate: AngularVelocity,
    /// How fast it gets faster.
    pub acceleration: Acceleration,
    /// How fast it gets slower. It counts on this to stop in time, so take what it reaches on every floor.
    pub braking: Acceleration,
    /// How fast its turning changes.
    pub turn_acceleration: AngularAcceleration,
    /// How much room it wants to each side. It goes through narrower places too, but takes a detour if that isn't much longer.
    pub margin: Length,
    /// It never drives closer to anything than this.
    pub room: Length,
    /// It has arrived when it is this near to the goal.
    pub nearness: Length,
    /// And when it points this well where it should.
    pub alignment: Angle,
    /// The time from one scan to the next.
    pub interval: Time,
    /// How often it looks for a new way.
    pub replan: Time,
    /// If it hasn't come nearer to the goal for this long, it gives up.
    pub patience: Time,
}

impl GuideConfig {
    /// For a small robot of this radius that can turn on the spot, with a lidar that turns ten times a second: 0.5 m/s, turns of
    /// 1 rad/s, 0.5 m/s² to get faster and 1 m/s² to stop. It gives up after ten seconds.
    pub fn new(radius: Length) -> Self {
        Self {
            radius,
            speed: Velocity::new::<meter_per_second>(0.5),
            turn_rate: AngularVelocity::new::<radian_per_second>(1.0),
            acceleration: Acceleration::new::<meter_per_second_squared>(0.5),
            braking: Acceleration::new::<meter_per_second_squared>(1.0),
            turn_acceleration: AngularAcceleration::new::<radian_per_second_squared>(3.0),
            margin: Length::new::<centimeter>(25.0),
            room: Length::new::<centimeter>(5.0),
            nearness: Length::new::<centimeter>(5.0),
            alignment: Angle::new::<degree>(3.0),
            interval: Time::new::<second>(0.1),
            replan: Time::new::<second>(0.5),
            patience: Time::new::<second>(10.0),
        }
    }

    fn limits(&self) -> Result<Limits, NavError> {
        let limits = Limits {
            radius: self.radius.get::<meter>(),
            speed: self.speed.get::<meter_per_second>(),
            turn: self.turn_rate.get::<radian_per_second>(),
            faster: self.acceleration.get::<meter_per_second_squared>(),
            slower: self.braking.get::<meter_per_second_squared>(),
            turning: self.turn_acceleration.get::<radian_per_second_squared>(),
            margin: self.margin.get::<meter>(),
            room: self.room.get::<meter>(),
            nearness: self.nearness.get::<meter>(),
            alignment: self.alignment.get::<radian>(),
            interval: self.interval.get::<second>(),
        };
        for (number, what) in [
            (limits.radius, "radius of the robot"),
            (limits.speed, "speed of the robot"),
            (limits.turn, "turn rate"),
            (limits.faster, "acceleration"),
            (limits.slower, "braking"),
            (limits.turning, "turn acceleration"),
            (limits.margin, "margin of a way"),
            (limits.room, "room to obstacles"),
            (limits.nearness, "nearness to the goal"),
            (limits.alignment, "alignment at the goal"),
            (limits.interval, "time between two scans"),
            (self.replan.get::<second>(), "time between two plans"),
            (self.patience.get::<second>(), "patience"),
        ] {
            check_positive(number, what)?;
        }
        Ok(limits)
    }
}

/// How it goes on the way.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Progress {
    /// It is on its way. The wheels should do this.
    Driving(Speeds),
    /// Something is in the way. The robot should stand still, and goes on by itself as soon as it can.
    Waiting,
    /// It is where it should be, or has nowhere to go.
    Arrived,
    /// It hasn't come nearer to the goal for too long. It stands still until it gets a new goal.
    GaveUp(Reason),
}

/// Why a robot gave up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reason {
    /// No way leads to the goal, as far as the robot can see.
    NoWay,
    /// There is a way, but something keeps the robot from following it.
    Blocked,
}

impl Progress {
    /// What the wheels should do: nothing, unless the robot is driving.
    pub fn speeds(&self) -> Speeds {
        match self {
            Self::Driving(speeds) => *speeds,
            Self::Waiting | Self::Arrived | Self::GaveUp(_) => Speeds::default(),
        }
    }
}

/// Where to go, and how it went so far.
#[derive(Clone, Debug)]
struct Trip {
    goal: Vector2<f64>,
    heading: Option<Angle>,
    /// `None` if there is none for now.
    ways: Option<Ways>,
    /// How many seconds ago that was found out.
    planned: f64,
    /// The least time that was left to the goal, and how many seconds ago that was.
    least: f64,
    since: f64,
}

/// By this many seconds it has to come nearer, or else it isn't getting anywhere.
const NEARER: f64 = 0.5;

/// Brings a robot to goals on a map. It finds the way, sees what is in it, and drives around that.
///
/// Call [`step`](Self::step) for each scan of the lidar, and give the wheels what it says.
///
/// It isn't a safety device: it knows what the lidar sees, at the height of the lidar.
#[derive(Clone, Debug)]
pub struct Guide {
    config: GuideConfig,
    limits: Limits,
    map: OccupancyGrid,
    /// What the lidar saw lately, whether it is on the map or not.
    seen: OccupancyGrid,
    driver: Driver,
    trip: Option<Trip>,
    gave_up: Option<Reason>,
}

impl Guide {
    /// A robot without a goal, on a map.
    ///
    /// # Errors
    ///
    /// Returns [`RouteError::Number`] if a number can't be used.
    pub fn new(map: &OccupancyGrid, config: GuideConfig) -> Result<Self, RouteError> {
        let limits = config.limits()?;
        Ok(Self {
            config,
            limits,
            map: map.clone(),
            seen: nothing_seen(map)?,
            driver: Driver::new(limits),
            trip: None,
            gave_up: None,
        })
    }

    /// Takes a new map, after the old one was corrected or grew. What the lidar saw before is forgotten, and the goal stays.
    ///
    /// # Errors
    ///
    /// Returns [`RouteError::Number`] if the cells of the map can't be used.
    pub fn renew_map(&mut self, map: &OccupancyGrid) -> Result<(), RouteError> {
        self.seen = nothing_seen(map)?;
        self.map = map.clone();
        if let Some(trip) = &mut self.trip {
            trip.planned = f64::INFINITY;
        }
        Ok(())
    }

    /// Goes to a place on the map, north and east in metres. With a `heading`, the robot turns to it there.
    ///
    /// # Errors
    ///
    /// Returns [`RouteError::GoalTaken`] if the robot doesn't fit there, by the map alone. It keeps its old goal then.
    pub fn go_to(&mut self, goal: Vector2<f64>, heading: Option<Angle>) -> Result<(), RouteError> {
        let ways = Ways::to(goal, &Ground::new(&self.map), &self.limits).ok_or(RouteError::GoalTaken)?;
        self.gave_up = None;
        self.trip = Some(Trip {
            goal,
            heading,
            ways: Some(ways),
            planned: f64::INFINITY,
            least: f64::INFINITY,
            since: 0.0,
        });
        Ok(())
    }

    /// Stops, and forgets the goal.
    pub fn stop(&mut self) {
        self.trip = None;
        self.gave_up = None;
    }

    /// What to do until the next scan. `pose` is where the robot was on the map at the end of this one.
    ///
    /// # Errors
    ///
    /// Returns [`RouteError::Map`] if the pose isn't finite, or so far off that the map would get too large. The robot should stop
    /// then.
    pub fn step(&mut self, scan: &ScanPoints, pose: &PlanarPose) -> Result<Progress, RouteError> {
        self.seen.add(scan, pose)?;
        let Some(mut trip) = self.trip.take() else {
            return Ok(self.gave_up.map_or(Progress::Arrived, Progress::GaveUp));
        };
        trip.planned += self.limits.interval;
        trip.since += self.limits.interval;
        if trip.planned >= self.config.replan.get::<second>() {
            trip.planned = 0.0;
            let ground = Ground::new(&self.map).without(&self.seen);
            trip.ways = Ways::to(trip.goal, &ground, &self.limits);
        }
        let place = Vector2::new(pose.north.get::<meter>(), pose.east.get::<meter>());
        let left = trip.ways.as_ref().and_then(|ways| ways.seconds_from(place));
        if let Some(left) = left.filter(|left| *left < trip.least - NEARER) {
            (trip.least, trip.since) = (left, 0.0);
        }
        let drive = trip.ways.as_ref().map_or(Drive::Waiting, |ways| {
            self.driver.step(ways, trip.heading, pose, scan.points())
        });
        let progress = match drive {
            Drive::Moving(speeds) => Progress::Driving(speeds),
            Drive::Waiting => Progress::Waiting,
            Drive::Arrived => return Ok(Progress::Arrived),
        };
        if trip.since > self.config.patience.get::<second>() {
            let reason = if left.is_some() { Reason::Blocked } else { Reason::NoWay };
            self.gave_up = Some(reason);
            self.driver = Driver::new(self.limits);
            return Ok(Progress::GaveUp(reason));
        }
        self.trip = Some(trip);
        Ok(progress)
    }
}

/// An empty map for what the lidar sees now. One scan is enough to put something there, and two or three that see through it take
/// it away again.
fn nothing_seen(map: &OccupancyGrid) -> Result<OccupancyGrid, NavError> {
    OccupancyGrid::new(GridConfig {
        hit: 0.85,
        miss: 0.3,
        surest: 0.85,
        ..*map.config()
    })
}

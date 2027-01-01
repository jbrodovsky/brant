//! Brings a robot to a goal on a map, from scan to scan.

use std::borrow::Cow;
use std::ops::RangeInclusive;
use std::sync::Arc;

use brant_map::{GridConfig, OccupancyGrid, ScanPoints};
use strapdown::nalgebra::{Rotation2, Vector2};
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
use crate::ground::{Frame, Ground};
use crate::lane::{Lane, LaneMap};
use crate::layer::{Layer, Rules};
use crate::shape::RobotShape;
use crate::ways::Ways;

/// What a robot can do, and how careful it is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GuideConfig {
    /// What the robot looks like from above.
    pub shape: RobotShape,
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
    /// How many speeds it tries in each step, evenly spread over what it can reach until the next scan, from 3 to 100. With many, each
    /// step takes longer. With few, the robot is slower, and may not get to its goal at all.
    pub speeds_tried: u32,
    /// How many turn rates it tries with each of these speeds, from 3 to 100.
    pub turns_tried: u32,
    /// How far ahead it follows each of them. The farther, the longer it takes to its goals.
    pub look_ahead: Time,
}

/// How many speeds or turn rates can be tried.
const TRIED: RangeInclusive<u32> = 3..=100;

impl GuideConfig {
    /// For a small robot of this shape that can turn on the spot, with a lidar that turns ten times a second: 0.5 m/s, turns of
    /// 1 rad/s, 0.5 m/s² to get faster and 1 m/s² to stop. It gives up after ten seconds.
    ///
    /// The shape is the radius of a round robot, or a [`RobotShape`].
    pub fn new(shape: impl Into<RobotShape>) -> Self {
        Self {
            shape: shape.into(),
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
            speeds_tried: 7,
            turns_tried: 21,
            look_ahead: Time::new::<second>(1.5),
        }
    }

    /// Whether a robot can be guided with these settings.
    ///
    /// # Errors
    ///
    /// Returns a [`NavError`] that names the setting that is wrong.
    pub fn check(&self) -> Result<(), NavError> {
        self.limits().map(drop)
    }

    pub(crate) fn limits(&self) -> Result<Limits, NavError> {
        let outline = self.shape.outline()?;
        let limits = Limits {
            outline,
            radius: outline.smallest(),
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
            speeds: self.speeds_tried,
            turns: self.turns_tried,
            ahead: self.look_ahead.get::<second>(),
        };
        for (number, what) in [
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
            (limits.ahead, "time to look ahead"),
        ] {
            check_positive(number, what)?;
        }
        if !TRIED.contains(&limits.speeds) || !TRIED.contains(&limits.turns) {
            return Err(NavError::Invalid {
                what: "number of speeds or turn rates to try: from 3 to 100",
            });
        }
        if !limits.can_be_checked() {
            return Err(NavError::Invalid {
                what: "speed for the size of the robot",
            });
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
    /// The least time that was left to turn at the goal.
    least_turn: f64,
    /// How often a much longer way had to be taken.
    detours: u32,
}

impl Trip {
    /// Takes the new way as it is if it is so much longer that the robot couldn't come nearer to the goal in time. It has still to
    /// come nearer on that one soon.
    fn notice_detour(&mut self, left: Option<f64>, patience: f64) {
        let is_much_longer = |left: &f64| self.least.is_finite() && *left > self.least + patience / 2.0;
        if let Some(left) = left.filter(is_much_longer)
            && self.detours < MOST_DETOURS
        {
            self.least = left;
            self.detours = self.detours.saturating_add(1);
        }
    }

    /// Notices if less time is left than ever before, to get to the goal or to turn there.
    fn notice_progress(&mut self, left: Option<f64>, turn: Option<f64>) {
        if let Some(left) = left.filter(|left| *left < self.least - NEARER) {
            (self.least, self.since) = (left, 0.0);
        }
        if let Some(turn) = turn.filter(|turn| *turn < self.least_turn - NEARER) {
            (self.least_turn, self.since) = (turn, 0.0);
        }
    }
}

/// By this many seconds it has to come nearer, or else it isn't getting anywhere.
const NEARER: f64 = 0.5;
/// After so many detours, longer ways count as no progress. Else a robot could go back and forth between two ways forever.
const MOST_DETOURS: u32 = 10;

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
    layers: Vec<Arc<dyn Layer>>,
    lanes: Vec<Lane>,
    /// The same, for each cell of the map.
    lane_map: Arc<LaneMap>,
    /// What the layers said when the robot last looked for a way.
    rules: Rules,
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
            layers: Vec::new(),
            lanes: Vec::new(),
            lane_map: Arc::default(),
            rules: Ground::new(map, &[]).rules().clone(),
            driver: Driver::new(limits),
            trip: None,
            gave_up: None,
        })
    }

    /// Keeps to these [layers](Layer), such as [zones](crate::Zone) of the floor.
    ///
    /// The robot stands still if the place where it is gets closed, and then gives up. Somebody has to bring it out, or open the
    /// place again.
    ///
    /// # Examples
    ///
    /// ```
    /// use std::sync::Arc;
    ///
    /// use brant_route::brant_map::OccupancyGrid;
    /// use brant_route::strapdown::nalgebra::Vector2;
    /// use brant_route::strapdown::uom::si::{f64::Length, length::centimeter};
    /// use brant_route::{Guide, GuideConfig, RouteError, Rule, Zone};
    ///
    /// /// A robot that never goes into the kitchen.
    /// fn guide(map: &OccupancyGrid) -> Result<Guide, RouteError> {
    ///     let corners = [[6.6, 0.1], [6.6, 5.9], [10.9, 5.9], [10.9, 0.1]].map(Vector2::from);
    ///     let kitchen = Zone::new(corners.to_vec(), Rule::Closed)?;
    ///     let config = GuideConfig::new(Length::new::<centimeter>(12.0));
    ///     Ok(Guide::new(map, config)?.with_layers(vec![Arc::new(kitchen)]))
    /// }
    /// ```
    #[must_use]
    pub fn with_layers(mut self, layers: Vec<Arc<dyn Layer>>) -> Self {
        self.rules = Ground::new(&self.map, &layers).rules().clone();
        self.layers = layers;
        self
    }

    /// Keeps to these lanes where there are any.
    ///
    /// The robot leaves a lane to get to a goal beside it, and around something that is in the way, but else only if the way along the
    /// lanes is several times as long. It may enter and leave a lane from the side anywhere, and turns where lanes cross. **It never
    /// plans a way against a one-way lane**, not even around something. If that is the only way to a goal, it gives up with [`Reason::NoWay`].
    /// A [`Job`](crate::Job) doesn't back up against one either.
    #[must_use]
    pub fn with_lanes(mut self, lanes: Vec<Lane>) -> Self {
        self.lane_map = Arc::new(LaneMap::of(&lanes, &Frame::of(&self.map)));
        self.lanes = lanes;
        self
    }

    /// Whether it keeps to lanes.
    pub(crate) const fn has_lanes(&self) -> bool {
        !self.lanes.is_empty()
    }

    /// Where it can drive by the map and the layers, and what the robot can do.
    pub(crate) fn ground_and_limits(&self) -> (Ground, Limits) {
        (Ground::new(&self.map, &self.layers), self.limits)
    }

    /// Takes a new map, after the old one was corrected or grew. What the lidar saw before is forgotten, and the goal stays.
    ///
    /// # Errors
    ///
    /// Returns [`RouteError::Number`] if the cells of the map can't be used.
    pub fn renew_map(&mut self, map: &OccupancyGrid) -> Result<(), RouteError> {
        self.seen = nothing_seen(map)?;
        self.map = map.clone();
        let ground = Ground::new(map, &self.layers);
        if !self.lane_map.is_for(ground.frame()) {
            self.lane_map = Arc::new(LaneMap::of(&self.lanes, ground.frame()));
        }
        self.rules = ground.rules().clone();
        if let Some(trip) = &mut self.trip {
            trip.planned = f64::INFINITY;
        }
        Ok(())
    }

    /// Goes to a place on the map, north and east in metres. With a `heading`, the robot turns to it there.
    ///
    /// # Errors
    ///
    /// Returns [`RouteError::GoalTaken`] if the robot doesn't fit there, by the map and the layers alone, and [`RouteError::Number`] if the
    /// heading isn't finite. It keeps its old goal then.
    pub fn go_to(&mut self, goal: Vector2<f64>, heading: Option<Angle>) -> Result<(), RouteError> {
        if heading.is_some_and(|heading| !heading.is_finite()) {
            return Err(NavError::NonFinite { what: "heading" }.into());
        }
        let ground = Ground::new(&self.map, &self.layers);
        let ways = Ways::on_lanes(goal, &ground, &self.limits, &self.lane_map).ok_or(RouteError::GoalTaken)?;
        self.gave_up = None;
        self.driver.renew_goal();
        self.trip = Some(Trip {
            goal,
            heading,
            ways: Some(ways),
            planned: f64::INFINITY,
            least: f64::INFINITY,
            since: 0.0,
            least_turn: f64::INFINITY,
            detours: 0,
        });
        Ok(())
    }

    /// Moves the goal a little, once the robot knows better where it is. The time without progress goes on, so that a goal that never
    /// comes to rest doesn't keep the robot from giving up.
    ///
    /// Returns [`RouteError::GoalTaken`] if the robot doesn't fit there. It keeps its old goal then.
    pub(crate) fn move_goal(&mut self, goal: Vector2<f64>, heading: Option<Angle>) -> Result<(), RouteError> {
        let Some(trip) = &mut self.trip else {
            return self.go_to(goal, heading);
        };
        let ground = Ground::new(&self.map, &self.layers).without(&self.seen);
        // Something that was seen there lately may be gone soon. So only the map refuses a goal, as for any other.
        let ways = Ways::on_lanes(goal, &ground, &self.limits, &self.lane_map);
        if ways.is_none() {
            let ground = Ground::new(&self.map, &self.layers);
            Ways::to(goal, &ground, &self.limits).ok_or(RouteError::GoalTaken)?;
        }
        (trip.goal, trip.heading, trip.ways) = (goal, heading, ways);
        self.driver.renew_goal();
        Ok(())
    }

    /// Forgets what the lidar saw so far, but not the map. What is still there, it sees again in the next scan.
    ///
    /// # Errors
    ///
    /// Returns [`RouteError::Number`] if the cells of the map can't be used.
    pub fn forget_seen(&mut self) -> Result<(), RouteError> {
        self.seen = nothing_seen(&self.map)?;
        if let Some(trip) = &mut self.trip {
            trip.planned = f64::INFINITY;
        }
        Ok(())
    }

    /// Moves the robot without a goal, and still takes what the lidar sees. `next` gets the fastest speed that is allowed there, and
    /// the points that are in the way.
    pub(crate) fn manoeuvre(
        &mut self,
        scan: &ScanPoints,
        pose: &PlanarPose,
        next: impl FnOnce(&mut Driver, f64, &[Vector2<f64>]) -> Drive,
    ) -> Result<Drive, RouteError> {
        if let Err(error) = self.seen.add(scan, pose) {
            self.driver.stop();
            return Err(error.into());
        }
        let fastest = self.rules.fastest_at(position(pose));
        let points = self.in_the_way(scan, pose);
        Ok(next(&mut self.driver, fastest, &points))
    }

    /// What the lidar sees, and the edges of closed places beside the robot: forward and to its right, in metres.
    fn in_the_way<'a>(&self, scan: &'a ScanPoints, pose: &PlanarPose) -> Cow<'a, [Vector2<f64>]> {
        if self.rules.are_none() {
            return Cow::Borrowed(scan.points());
        }
        let place = position(pose);
        let turned = Rotation2::new(-pose.heading.get::<radian>());
        let edges = self.rules.edges_near(place, self.limits.view());
        let edges = edges.map(|edge| turned * (edge - place));
        Cow::Owned(scan.points().iter().copied().chain(edges).collect())
    }

    /// Whether the robot wouldn't drive against a lane if it backed up.
    pub(crate) fn may_back_up(&self, pose: &PlanarPose) -> bool {
        let ahead = Rotation2::new(pose.heading.get::<radian>()) * Vector2::x();
        self.lane_map.allows(position(pose), -ahead)
    }

    /// The time from one scan to the next.
    pub(crate) const fn interval(&self) -> Time {
        self.config.interval
    }

    /// How long the robot may go without getting any closer.
    pub(crate) const fn patience(&self) -> Time {
        self.config.patience
    }

    /// How long a full turn takes.
    pub(crate) const fn seconds_for_a_turn(&self) -> f64 {
        std::f64::consts::TAU / self.limits.turn
    }

    /// The way that it has in mind from a place to its goal, north and east in metres, as places a few cells of the map apart. It is
    /// there to be drawn: the robot drives around what comes in between, and may leave it. Empty without a goal, and where no way leads
    /// there.
    pub fn way_from(&self, place: Vector2<f64>) -> Vec<Vector2<f64>> {
        let ways = self.trip.as_ref().and_then(|trip| trip.ways.as_ref());
        ways.map_or_else(Vec::new, |ways| ways.way_from(place))
    }

    /// Its settings.
    pub const fn config(&self) -> &GuideConfig {
        &self.config
    }

    /// Stops, and forgets the goal.
    pub fn stop(&mut self) {
        self.trip = None;
        self.gave_up = None;
        self.driver.stop();
    }

    /// What to do until the next scan. `pose` is where the robot was on the map at the end of this one.
    ///
    /// # Errors
    ///
    /// Returns [`RouteError::Map`] if the pose isn't finite, or so far off that the map would get too large. The robot should stop
    /// then.
    pub fn step(&mut self, scan: &ScanPoints, pose: &PlanarPose) -> Result<Progress, RouteError> {
        if let Err(error) = self.seen.add(scan, pose) {
            self.driver.stop();
            return Err(error.into());
        }
        let Some(mut trip) = self.trip.take() else {
            return Ok(self.gave_up.map_or(Progress::Arrived, Progress::GaveUp));
        };
        let patience = self.config.patience.get::<second>();
        trip.planned += self.limits.interval;
        trip.since += self.limits.interval;
        let is_new = trip.planned >= self.config.replan.get::<second>();
        if is_new {
            trip.planned = 0.0;
            let ground = Ground::new(&self.map, &self.layers).without(&self.seen);
            trip.ways = Ways::on_lanes(trip.goal, &ground, &self.limits, &self.lane_map);
            self.rules = ground.rules().clone();
        }
        let place = position(pose);
        let is_open = self.rules.fastest_at(place) > 0.0;
        let left = trip.ways.as_ref().and_then(|ways| ways.seconds_from(place));
        if is_new {
            trip.notice_detour(left, patience);
        }
        let points = self.in_the_way(scan, pose);
        let drive = if let Some(ways) = trip.ways.as_ref().filter(|_| is_open) {
            self.driver.step(ways, trip.heading, pose, &self.rules, &points)
        } else {
            self.driver.stop();
            Drive::Waiting
        };
        trip.notice_progress(left, self.driver.seconds_to_turn(trip.heading, pose));
        let progress = match drive {
            Drive::Moving(speeds) => Progress::Driving(speeds),
            Drive::Waiting => Progress::Waiting,
            Drive::Arrived => return Ok(Progress::Arrived),
        };
        if trip.since > patience {
            let reason = if left.is_some() { Reason::Blocked } else { Reason::NoWay };
            self.gave_up = Some(reason);
            self.driver = Driver::new(self.limits);
            return Ok(Progress::GaveUp(reason));
        }
        self.trip = Some(trip);
        Ok(progress)
    }
}

/// North and east in metres.
fn position(pose: &PlanarPose) -> Vector2<f64> {
    Vector2::new(pose.north.get::<meter>(), pose.east.get::<meter>())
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

#[cfg(test)]
mod tests {
    use super::{MOST_DETOURS, Trip};
    use strapdown::nalgebra::Vector2;

    fn trip() -> Trip {
        Trip {
            goal: Vector2::zeros(),
            heading: None,
            ways: None,
            planned: 0.0,
            least: f64::INFINITY,
            since: 0.0,
            least_turn: f64::INFINITY,
            detours: 0,
        }
    }

    #[test]
    fn a_robot_on_a_detour_comes_nearer_to_the_goal() {
        let mut trip = trip();
        trip.notice_progress(Some(10.0), None);
        trip.since = 3.0;
        trip.notice_detour(Some(25.0), 10.0);
        // That alone is no progress, but the first half second on the new way is.
        assert_eq!((trip.least, trip.since), (25.0, 3.0));
        trip.notice_progress(Some(24.4), None);
        assert_eq!((trip.least, trip.since), (24.4, 0.0));
        // A little longer isn't a detour.
        trip.notice_detour(Some(29.0), 10.0);
        assert_eq!(trip.least, 24.4);
    }

    #[test]
    fn going_back_and_forth_between_two_ways_ends() {
        let mut trip = trip();
        let mut resets = 0_u32;
        for _ in 0..100 {
            for left in [10.0, 25.0] {
                trip.since = 1.0;
                trip.notice_detour(Some(left), 10.0);
                trip.notice_progress(Some(left), None);
                resets += u32::from(trip.since == 0.0);
            }
        }
        assert_eq!(resets, MOST_DETOURS + 1);
    }
}

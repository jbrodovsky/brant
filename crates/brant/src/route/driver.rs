//! Follows a way, and drives around what the lidar sees.

use std::f64::consts::{SQRT_2, TAU};

use strapdown::PlanarPose;
use strapdown::nalgebra::{Rotation2, Vector2, try_convert};
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{Angle, AngularVelocity, Velocity};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::velocity::meter_per_second;

use crate::route::layer::Rules;
use crate::route::shape::Outline;
use crate::route::ways::Ways;

/// The numbers of a [`GuideConfig`](crate::route::GuideConfig) in metres, radians and seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Limits {
    pub(super) outline: Outline,
    /// The robot reaches at least this far to every side.
    pub(super) radius: f64,
    pub(super) speed: f64,
    pub(super) turn: f64,
    pub(super) faster: f64,
    pub(super) slower: f64,
    pub(super) turning: f64,
    pub(super) margin: f64,
    pub(super) room: f64,
    pub(super) nearness: f64,
    pub(super) alignment: f64,
    pub(super) interval: f64,
    /// How many speeds and how many turn rates are tried in each step.
    pub(super) speeds: u32,
    pub(super) turns: u32,
    /// How far ahead each is followed, in seconds.
    pub(super) ahead: f64,
}

/// How a robot should move.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Speeds {
    /// The speed ahead.
    pub forward: Velocity,
    /// How fast it turns, positive to the right.
    pub turn_rate: AngularVelocity,
}

impl Limits {
    /// How long it takes to stand still at this speed, from the last scan on.
    fn stopping(&self, speed: f64) -> f64 {
        self.interval + speed / self.slower
    }

    /// How long it would drive at full speed to get as far as in this time, if it brakes from the next scan on.
    fn worth(&self, speed: f64, time: f64) -> f64 {
        let slowed = (time - self.interval).max(0.0);
        time - self.slower * slowed * slowed / (2.0 * speed.max(f64::MIN_POSITIVE))
    }

    /// Whether it can be checked in few enough parts that the robot gets past everything.
    pub(super) fn can_be_checked(&self) -> bool {
        let longest = self
            .stopping(self.speed)
            .max(self.stopping_turn(self.turn))
            .max(self.ahead);
        self.parts(self.speed * longest, self.turn * longest) < MOST_PARTS
    }

    /// How long it takes to stop turning on the spot, from the last scan on. For a round robot nothing gets nearer by that, so
    /// only the time to the next scan counts.
    fn stopping_turn(&self, turn: f64) -> f64 {
        match self.outline {
            Outline::Round(_) => self.interval,
            Outline::Box { .. } => self.interval + turn.abs() / self.turning,
        }
    }

    /// As far from the robot as this, something can matter to it in the next moment.
    pub(super) fn view(&self) -> f64 {
        self.outline.largest() + self.speed * self.stopping(self.speed).max(self.ahead) + self.room.max(PLENTY)
    }

    /// Into how many parts a way of this many metres, with a turn by this many radians, is divided to see if anything is too close to it.
    ///
    /// Something that is far enough from both ends of a part must not touch the robot in the middle of it. This counts on half of
    /// the room, as that is all that is left where it is tight.
    fn parts(&self, way: f64, turn: f64) -> u32 {
        let room = self.room / 2.0;
        let (way, longest) = match self.outline {
            Outline::Round(radius) => {
                let longest = 2.0 * libm::sqrt(room * (2.0 * radius + room));
                (way, longest.min(radius))
            }
            // No corner may move further than twice that room.
            Outline::Box { .. } => (way + turn.abs() * self.outline.largest(), self.room),
        };
        let parts = libm::ceil(way / longest).clamp(f64::from(PARTS), f64::from(MOST_PARTS));
        try_convert(parts).unwrap_or(MOST_PARTS)
    }
}

/// What a [`Driver`] does.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Drive {
    /// The robot is on its way.
    Moving(Speeds),
    /// It can't go on without getting too close to something, so it should stand still for now.
    Waiting,
    /// It is at the goal, and points where it should.
    Arrived,
}

/// Each way ahead is followed in so many parts at least.
const PARTS: u32 = 10;
/// A robot that needs more parts than this is refused. It drives more than a hundred times its own size in each step.
const MOST_PARTS: u32 = 1000;
/// How many seconds one radian off the way counts.
const OFF_THE_WAY: f64 = 0.6;
/// More room than this around the robot makes no difference to it, in metres.
const PLENTY: f64 = 0.4;
/// This near to the goal, the direction doesn't matter any more, in metres.
const BESIDE_GOAL: f64 = 0.01;
/// The robot gets slower at the goal: this many times its distance for each second.
const SLOWING: f64 = 1.5;

/// Drives a robot that can turn on the spot along the fastest way to a goal.
///
/// In each step, it tries many ways to go on for the next moment, 147 by default, each a short arc that the robot can really drive. It leaves
/// out all on which it couldn't stop before the next obstacle, and takes the one that ends nearest to the goal along the
/// [`Ways`]. This is the dynamic window approach (Fox, Burgard and Thrun, 1997).
///
/// Each step takes the same time but for how many points the lidar saw.
#[derive(Clone, Debug)]
pub(super) struct Driver {
    limits: Limits,
    /// What was told to the wheels last: speed and turn rate.
    last: (f64, f64),
    is_there: bool,
}

/// A point that the lidar saw, forward and to the right of the robot in metres.
#[derive(Clone, Copy, Debug)]
struct Seen {
    point: Vector2<f64>,
    /// How far it is from the outline of the robot now.
    distance: f64,
    /// It is at least this far from it, however the robot turns.
    least: f64,
}

/// The points that can be nearer than `distance` once the robot has moved so far, from points in the order of `least`.
fn within(near: &[Seen], distance: f64, moved: f64) -> impl Iterator<Item = &Seen> {
    near.iter().take_while(move |seen| seen.least < distance + moved)
}

impl Driver {
    /// A robot that stands still.
    pub(super) const fn new(limits: Limits) -> Self {
        Self {
            limits,
            last: (0.0, 0.0),
            is_there: false,
        }
    }

    /// The robot stands still now, whatever it was told.
    pub(super) const fn stop(&mut self) {
        self.last = (0.0, 0.0);
    }

    /// The next step is for another goal.
    pub(super) const fn renew_goal(&mut self) {
        self.is_there = false;
    }

    /// How many seconds it takes at least to turn to the heading, once the robot is at the goal. `None` before.
    pub(super) fn seconds_to_turn(&self, heading: Option<Angle>, pose: &PlanarPose) -> Option<f64> {
        self.is_there
            .then(|| off_heading(heading, &Robot::new(pose)).abs() / self.limits.turn)
    }

    /// What to do next.
    ///
    /// `ways` lead to the goal, and `heading` is where the robot should point there, if that matters. `pose` is where it is on the
    /// map now, and `seen` what the lidar sees now, forward and to the right of the robot in metres.
    pub(super) fn step(
        &mut self,
        ways: &Ways,
        heading: Option<Angle>,
        pose: &PlanarPose,
        rules: &Rules,
        seen: &[Vector2<f64>],
    ) -> Drive {
        let robot = Robot::new(pose);
        let near = self.near(seen);
        let to_goal = (ways.goal() - robot.position).norm();
        // Once it is there, it may be off a little more while it turns.
        self.is_there = to_goal < self.limits.nearness * if self.is_there { 2.0 } else { 1.0 };
        let drive = if self.is_there {
            self.turn_to(heading, &robot, &near)
        } else {
            self.go(ways, &robot, rules, &near, to_goal)
        };
        self.last = match drive {
            Drive::Moving(speeds) => (
                speeds.forward.get::<meter_per_second>(),
                speeds.turn_rate.get::<radian_per_second>(),
            ),
            Drive::Waiting | Drive::Arrived => (0.0, 0.0),
        };
        drive
    }

    /// Backs up in a straight line at half the speed of driving, or at the `fastest` that is allowed there. It waits if something behind it is too close for that.
    pub(super) fn back_up(&mut self, fastest: f64, seen: &[Vector2<f64>]) -> Drive {
        let limits = &self.limits;
        let faster = limits.faster.mul_add(limits.interval, (-self.last.0).max(0.0));
        let speed = faster.min(limits.speed / 2.0).min(fastest);
        // Seen from its rear, it drives ahead.
        let behind: Vec<_> = seen.iter().map(|point| -point).collect();
        let backwards = Self {
            limits: Limits {
                outline: limits.outline.backwards(),
                ..*limits
            },
            ..self.clone()
        };
        if backwards.can_stop((speed, 0.0), &backwards.near(&behind)) {
            self.last = (-speed, 0.0);
            moving(-speed, 0.0)
        } else {
            self.stop();
            Drive::Waiting
        }
    }

    /// Turns to the right on the spot. A box waits if something is in the way of its corners.
    pub(super) fn turn(&mut self, seen: &[Vector2<f64>]) -> Drive {
        let limits = &self.limits;
        let turn = limits.turning.mul_add(limits.interval, self.last.1).min(limits.turn);
        if !self.can_turn(turn, &self.near(seen)) {
            self.stop();
            return Drive::Waiting;
        }
        self.last = (0.0, turn);
        moving(0.0, turn)
    }

    /// Whether the robot can turn on the spot like this until the next step, and then stop. Around a round one, nothing can be in
    /// the way.
    fn can_turn(&self, turn: f64, near: &[Seen]) -> bool {
        matches!(self.limits.outline, Outline::Round(_)) || self.can_stop((0.0, turn), near)
    }

    /// Turns on the spot at the goal.
    fn turn_to(&self, heading: Option<Angle>, robot: &Robot, near: &[Seen]) -> Drive {
        let limits = &self.limits;
        let (speed, turn) = self.last;
        let slowest = (speed - limits.slower * limits.interval).max(0.0);
        if slowest > 0.0 {
            // It brakes on the arc that it is on, as it has checked that one.
            return moving(slowest, turn);
        }
        let off = off_heading(heading, robot);
        if off.abs() < limits.alignment {
            return Drive::Arrived;
        }
        // Slowly enough that it can stop turning in time.
        let fastest = (2.0 * off.abs())
            .min(libm::sqrt(limits.turning * off.abs()))
            .min(limits.turn);
        let change = limits.turning * limits.interval;
        let turn = fastest.copysign(off).clamp(turn - change, turn + change);
        if self.can_turn(turn, near) {
            moving(0.0, turn)
        } else {
            Drive::Waiting
        }
    }

    /// The points that the robot could get to in the next moment, the nearest first.
    fn near(&self, seen: &[Vector2<f64>]) -> Vec<Seen> {
        let limits = &self.limits;
        let reach = limits.speed * limits.stopping(limits.speed).max(limits.ahead) + limits.room.max(PLENTY);
        let largest = limits.outline.largest();
        let near = seen.iter().map(|point| Seen {
            point: *point,
            distance: limits.outline.distance(*point),
            least: point.norm() - largest,
        });
        let mut near: Vec<_> = near.filter(|seen| seen.least < reach).collect();
        near.sort_unstable_by(|one, other| one.least.total_cmp(&other.least));
        near
    }

    /// How far a point is from the outline of the robot.
    fn distance(&self, robot: &Robot, seen: &Seen) -> f64 {
        let away = seen.point - robot.position;
        match self.limits.outline {
            Outline::Round(radius) => away.norm() - radius,
            Outline::Box { .. } => self.limits.outline.distance(robot.turned.inverse() * away),
        }
    }

    fn go(&self, ways: &Ways, robot: &Robot, rules: &Rules, near: &[Seen], to_goal: f64) -> Drive {
        let limits = &self.limits;
        let most = limits.speed.min(SLOWING * to_goal);
        let (speed, turn) = self.last;
        let slowest = (speed - limits.slower * limits.interval).max(0.0);
        let fastest = (speed + limits.faster * limits.interval).min(most).max(slowest);
        let change = limits.turning * limits.interval;
        let (left, right) = ((turn - change).max(-limits.turn), (turn + change).min(limits.turn));
        let turns = limits.turns;
        let speeds = (0..limits.speeds).map(|step| between(slowest, fastest, step, limits.speeds));
        let choices = speeds.flat_map(|speed| (0..turns).map(move |step| (speed, between(left, right, step, turns))));
        let good = choices.filter(|choice| {
            // It may always get slower.
            let is_slow_enough = choice.0 <= slowest || self.keeps_to(rules, *choice, robot);
            is_slow_enough && self.can_stop(*choice, near)
        });
        let is_too_close = !ways.fits_at(robot.position);
        let scored = good.filter_map(|choice| {
            let score = if is_too_close {
                Some(-self.room_after(choice, near))
            } else {
                self.score(choice, ways, robot, near)
            };
            Some((score?, choice))
        });
        let best = scored.min_by(|(one, _), (other, _)| one.total_cmp(other));
        match best {
            Some((_, (speed, turn))) if speed > 0.0 || turn != 0.0 => moving(speed, turn),
            _ => Drive::Waiting,
        }
    }

    /// Whether the robot can drive like this until the next step, and get slower then where it has to.
    fn keeps_to(&self, rules: &Rules, (speed, turn): (f64, f64), robot: &Robot) -> bool {
        if rules.are_none() {
            return true;
        }
        let limits = &self.limits;
        let stopping = limits.stopping(speed);
        let parts = limits.parts(speed * stopping, turn * stopping);
        (0..=parts).all(|part| {
            let time = stopping * f64::from(part) / f64::from(parts);
            let slowed = (time - limits.interval).max(0.0);
            let way = Robot::after(speed, turn, limits.worth(speed, time));
            speed - limits.slower * slowed <= rules.fastest_at(robot.out_of(way.position))
        })
    }

    /// Whether the robot can drive like this until the next step, and then stand still before it gets too close to anything.
    fn can_stop(&self, (speed, turn): (f64, f64), near: &[Seen]) -> bool {
        let limits = &self.limits;
        let is_driving = speed > 0.0;
        let stopping = if is_driving {
            limits.stopping(speed)
        } else {
            limits.stopping_turn(turn)
        };
        let closest = self.closest(near);
        let parts = limits.parts(speed * stopping, turn * stopping);
        (1..=parts).all(|part| {
            let time = stopping * f64::from(part) / f64::from(parts);
            let worth = if is_driving { limits.worth(speed, time) } else { time };
            let robot = Robot::after(speed, turn, worth);
            within(near, limits.room, speed * worth)
                .all(|seen| self.distance(&robot, seen) >= limits.room.min(closest).min(seen.distance))
        })
    }

    /// How close the robot may get to anything at all if it is too close to something already, so that it gets out of there. Else
    /// there is no such exception.
    fn closest(&self, near: &[Seen]) -> f64 {
        let nearest = near.iter().map(|seen| seen.distance).fold(f64::INFINITY, f64::min);
        let least = self.limits.room / 2.0;
        if nearest < self.limits.room {
            nearest.max(least)
        } else {
            f64::INFINITY
        }
    }

    /// How much room there is around the robot if it goes on like this for a moment, in metres.
    fn room_after(&self, (speed, turn): (f64, f64), near: &[Seen]) -> f64 {
        let robot = Robot::after(speed, turn, self.limits.ahead);
        let distances = near.iter().map(|seen| self.distance(&robot, seen));
        distances.fold(PLENTY, f64::min)
    }

    /// How many seconds it is to the goal if the robot goes on like this, with something added if it points elsewhere or
    /// can't go on for long. `None` if no way leads on from there.
    fn score(&self, (speed, turn): (f64, f64), ways: &Ways, robot: &Robot, near: &[Seen]) -> Option<f64> {
        let mut last = Robot::after(0.0, 0.0, 0.0);
        let mut free = 0_u32;
        let room = self.limits.room.min(self.closest(near));
        let ahead = self.limits.ahead;
        let parts = self.limits.parts(speed * ahead, turn * ahead);
        for part in 1..=parts {
            let time = ahead * f64::from(part) / f64::from(parts);
            let next = Robot::after(speed, turn, time);
            let mut within = within(near, self.limits.room, speed * time);
            if within.any(|seen| self.distance(&next, seen) < room.min(seen.distance)) {
                break;
            }
            last = next;
            free = part;
        }
        let end = robot.out_of(last.position);
        let to_goal = ways.goal() - end;
        // The cells of the map are too coarse to say which way leads on right beside the goal. In the same cell, they say that the robot is there.
        let across = ways.frame().cell * SQRT_2;
        let (seconds, way) = if to_goal.norm() < across.max(2.0 * self.limits.radius) {
            // The times of the cells lead to the middle of the goal's cell, and so may be too short by this much. They must not be less than
            // here, or the robot would stay where it is.
            let straight = to_goal.norm() - across / 2.0;
            (straight / self.limits.speed, to_goal.try_normalize(BESIDE_GOAL))
        } else {
            (ways.cost_from(end, robot.position)?, ways.direction_at(end))
        };
        let off = way.map_or(0.0, |way| {
            let way = last.turned.inverse() * (robot.turned.inverse() * way);
            libm::atan2(way.y, way.x).abs()
        });
        let cut_short = ahead * f64::from(parts.saturating_sub(free)) / f64::from(parts);
        Some(seconds + OFF_THE_WAY * off + cut_short)
    }
}

/// How far the robot has to turn to the right to point where it should, in radians, at most half a turn.
fn off_heading(heading: Option<Angle>, robot: &Robot) -> f64 {
    heading.map_or(0.0, |heading| {
        libm::remainder(heading.get::<radian>() - robot.heading, TAU)
    })
}

fn moving(speed: f64, turn: f64) -> Drive {
    Drive::Moving(Speeds {
        forward: Velocity::new::<meter_per_second>(speed),
        turn_rate: AngularVelocity::new::<radian_per_second>(turn),
    })
}

/// One of `count` numbers from `low` to `high`.
fn between(low: f64, high: f64, step: u32, count: u32) -> f64 {
    low + (high - low) * f64::from(step) / f64::from(count.saturating_sub(1).max(1))
}

/// Where the robot is, in metres and radians.
#[derive(Clone, Copy, Debug)]
struct Robot {
    position: Vector2<f64>,
    heading: f64,
    turned: Rotation2<f64>,
}

impl Robot {
    fn new(pose: &PlanarPose) -> Self {
        let heading = pose.heading.get::<radian>();
        Self {
            position: Vector2::new(pose.north.get::<meter>(), pose.east.get::<meter>()),
            heading,
            turned: Rotation2::new(heading),
        }
    }

    /// Where it is after so many seconds on an arc, as seen from where it was.
    fn after(speed: f64, turn: f64, seconds: f64) -> Self {
        let heading = turn * seconds;
        // The straight line to there points halfway.
        let half = heading / 2.0;
        let part = if half.abs() < 1e-9 { 1.0 } else { libm::sin(half) / half };
        Self {
            position: Vector2::new(libm::cos(half), libm::sin(half)) * (speed * seconds * part),
            heading,
            turned: Rotation2::new(heading),
        }
    }

    fn out_of(&self, point: Vector2<f64>) -> Vector2<f64> {
        self.position + self.turned * point
    }
}

#[cfg(test)]
mod tests {
    use super::{Driver, Limits};
    use crate::route::GuideConfig;
    use strapdown::nalgebra::Vector2;
    use strapdown::uom::si::f64::Length;
    use strapdown::uom::si::length::centimeter;

    fn limits() -> Limits {
        GuideConfig::new(Length::new::<centimeter>(12.0)).limits().unwrap()
    }

    /// Whether the robot may drive straight ahead at full speed when the lidar sees one point.
    fn can_go(limits: Limits, ahead: f64, right: f64) -> bool {
        let driver = Driver::new(limits);
        let near = driver.near(&[Vector2::new(ahead, right)]);
        driver.can_stop((limits.speed, 0.0), &near)
    }

    #[test]
    fn a_fast_robot_does_not_jump_over_anything() {
        // It needs 2.2 m to stop.
        let limits = Limits { speed: 2.0, ..limits() };
        for step in 0..200 {
            let ahead = 0.01_f64.mul_add(f64::from(step), 0.18);
            for right in [0.0, 0.11, -0.119] {
                assert!(!can_go(limits, ahead, right), "{ahead} {right}");
            }
        }
        assert!(can_go(limits, 2.4, 0.0));
        assert!(can_go(limits, 1.0, 0.18));
    }

    #[test]
    fn everything_within_the_room_and_the_way_to_stop_is_seen() {
        let slow = Limits {
            speed: 0.2,
            room: 0.8,
            ..limits()
        };
        // It gets within 80 cm of this one.
        assert!(!can_go(slow, 0.93, 0.0));
        let seldom = Limits {
            interval: 3.0,
            ..limits()
        };
        // It drives 1.5 m to the next scan, and 12.5 cm more until it stands.
        assert!(!can_go(seldom, 1.75, 0.0));
        assert!(can_go(seldom, 1.85, 0.0));
    }

    #[test]
    fn a_robot_that_is_too_fast_to_check_is_refused() {
        assert!(limits().can_be_checked());
        let bullet = Limits {
            speed: 300.0,
            ..limits()
        };
        assert!(!bullet.can_be_checked());
    }
}

//! Follows a way, and drives around what the lidar sees.

use strapdown::PlanarPose;
use strapdown::nalgebra::{Rotation2, Vector2};
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{Angle, AngularVelocity, Velocity};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::velocity::meter_per_second;

use crate::ways::Ways;

/// The numbers of a [`GuideConfig`](crate::GuideConfig) in metres, radians and seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Limits {
    pub(crate) radius: f64,
    pub(crate) speed: f64,
    pub(crate) turn: f64,
    pub(crate) faster: f64,
    pub(crate) slower: f64,
    pub(crate) turning: f64,
    pub(crate) margin: f64,
    pub(crate) room: f64,
    pub(crate) nearness: f64,
    pub(crate) alignment: f64,
    pub(crate) interval: f64,
}

/// How a robot should move.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Speeds {
    /// The speed ahead.
    pub forward: Velocity,
    /// How fast it turns, positive to the right.
    pub turn_rate: AngularVelocity,
}

/// What a [`Driver`] does.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Drive {
    /// The robot is on its way.
    Moving(Speeds),
    /// It can't go on without getting too close to something, so it should stand still for now.
    Waiting,
    /// It is at the goal, and points where it should.
    Arrived,
}

/// How many speeds and how many turn rates are tried in each step.
const SPEEDS: u32 = 7;
const TURNS: u32 = 21;
/// How far ahead each is followed, in seconds, and in how many parts.
const AHEAD: f64 = 1.5;
const PARTS: u32 = 10;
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
/// In each step, it tries some 150 ways to go on for the next moment, each a short arc that the robot can really drive. It leaves
/// out all on which it couldn't stop before the next obstacle, and takes the one that ends nearest to the goal along the
/// [`Ways`]. This is the dynamic window approach (Fox, Burgard and Thrun, 1997).
///
/// Each step takes the same time but for how many points the lidar saw.
#[derive(Clone, Debug)]
pub(crate) struct Driver {
    limits: Limits,
    /// What was told to the wheels last: speed and turn rate.
    last: (f64, f64),
    is_there: bool,
}

/// A point that the lidar saw, forward and to the right of the robot in metres.
#[derive(Clone, Copy, Debug)]
struct Seen {
    point: Vector2<f64>,
    /// How far it is from the robot now.
    distance: f64,
}

/// The points that can be nearer than `distance` once the robot has moved so far, from points in the order of their distances.
fn within(near: &[Seen], distance: f64, moved: f64) -> impl Iterator<Item = &Seen> {
    near.iter().take_while(move |seen| seen.distance < distance + moved)
}

impl Driver {
    /// A robot that stands still.
    pub(crate) const fn new(limits: Limits) -> Self {
        Self {
            limits,
            last: (0.0, 0.0),
            is_there: false,
        }
    }

    /// What to do next.
    ///
    /// `ways` lead to the goal, and `heading` is where the robot should point there, if that matters. `pose` is where it is on the
    /// map now, and `seen` what the lidar sees now, forward and to the right of the robot in metres.
    pub(crate) fn step(
        &mut self,
        ways: &Ways,
        heading: Option<Angle>,
        pose: &PlanarPose,
        seen: &[Vector2<f64>],
    ) -> Drive {
        let robot = Robot::new(pose);
        let to_goal = (ways.goal() - robot.position).norm();
        // Once it is there, it may be off a little more while it turns.
        self.is_there = to_goal < self.limits.nearness * if self.is_there { 2.0 } else { 1.0 };
        let drive = if self.is_there {
            self.turn_to(heading, &robot)
        } else {
            self.go(ways, &robot, &self.near(seen), to_goal)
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

    /// Turns on the spot at the goal.
    fn turn_to(&self, heading: Option<Angle>, robot: &Robot) -> Drive {
        let off = heading.map_or(0.0, |heading| {
            libm::remainder(heading.get::<radian>() - robot.heading, std::f64::consts::TAU)
        });
        if off.abs() < self.limits.alignment {
            return Drive::Arrived;
        }
        moving(0.0, (2.0 * off).clamp(-self.limits.turn, self.limits.turn))
    }

    /// The points that the robot could get to in the next moment, the nearest first.
    fn near(&self, seen: &[Vector2<f64>]) -> Vec<Seen> {
        let reach = self.limits.speed * (AHEAD + self.limits.speed / self.limits.slower) + PLENTY;
        let near = seen.iter().map(|point| Seen {
            point: *point,
            distance: point.norm() - self.limits.radius,
        });
        let mut near: Vec<_> = near.filter(|seen| seen.distance < reach).collect();
        near.sort_unstable_by(|one, other| one.distance.total_cmp(&other.distance));
        near
    }

    /// How far a point is from the outline of the robot.
    fn distance(&self, robot: &Robot, seen: &Seen) -> f64 {
        (seen.point - robot.position).norm() - self.limits.radius
    }

    fn go(&self, ways: &Ways, robot: &Robot, near: &[Seen], to_goal: f64) -> Drive {
        let limits = &self.limits;
        let most = limits.speed.min(SLOWING * to_goal);
        let (speed, turn) = self.last;
        let slowest = (speed - limits.slower * limits.interval).max(0.0);
        let fastest = (speed + limits.faster * limits.interval).min(most).max(slowest);
        let change = limits.turning * limits.interval;
        let (left, right) = ((turn - change).max(-limits.turn), (turn + change).min(limits.turn));
        let speeds = (0..SPEEDS).map(|step| between(slowest, fastest, step, SPEEDS));
        let choices = speeds.flat_map(|speed| (0..TURNS).map(move |step| (speed, between(left, right, step, TURNS))));
        let good = choices.filter(|choice| self.can_stop(*choice, near));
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

    /// Whether the robot can drive like this until the next step, and then stand still before it gets too close to anything.
    fn can_stop(&self, (speed, turn): (f64, f64), near: &[Seen]) -> bool {
        let limits = &self.limits;
        let braking = speed / limits.slower;
        let closest = self.closest(near);
        (1..=PARTS).all(|part| {
            let time = (limits.interval + braking) * f64::from(part) / f64::from(PARTS);
            // As if it had driven at full speed for a shorter time.
            let slowed = (time - limits.interval).max(0.0);
            let worth = time - limits.slower * slowed * slowed / (2.0 * speed.max(f64::MIN_POSITIVE));
            let worth = if speed > 0.0 { worth } else { time };
            let robot = Robot::after(speed, turn, worth);
            within(near, limits.room, speed * worth)
                .all(|seen| self.distance(&robot, seen) >= limits.room.min(closest).min(seen.distance))
        })
    }

    /// How close the robot may get to anything at all if it is too close to something already, so that it gets out of there. Else
    /// there is no such exception.
    fn closest(&self, near: &[Seen]) -> f64 {
        let nearest = near.first().map_or(f64::INFINITY, |seen| seen.distance);
        let least = self.limits.room / 2.0;
        if nearest < self.limits.room {
            nearest.max(least)
        } else {
            f64::INFINITY
        }
    }

    /// How much room there is around the robot if it goes on like this for a moment, in metres.
    fn room_after(&self, (speed, turn): (f64, f64), near: &[Seen]) -> f64 {
        let robot = Robot::after(speed, turn, AHEAD);
        let distances = near.iter().map(|seen| self.distance(&robot, seen));
        distances.fold(PLENTY, f64::min)
    }

    /// How many seconds it is to the goal if the robot goes on like this, with something added if it points elsewhere or
    /// can't go on for long. `None` if no way leads on from there.
    fn score(&self, (speed, turn): (f64, f64), ways: &Ways, robot: &Robot, near: &[Seen]) -> Option<f64> {
        let mut last = Robot::after(0.0, 0.0, 0.0);
        let mut free = 0_u32;
        let room = self.limits.room.min(self.closest(near));
        for part in 1..=PARTS {
            let time = AHEAD * f64::from(part) / f64::from(PARTS);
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
        // The cells of the map are too coarse to say which way leads on right beside the goal.
        let (seconds, way) = if to_goal.norm() < 2.0 * self.limits.radius {
            (to_goal.norm() / self.limits.speed, to_goal.try_normalize(BESIDE_GOAL))
        } else {
            (ways.seconds_from(end)?, ways.direction_at(end))
        };
        let off = way.map_or(0.0, |way| {
            let way = last.turned.inverse() * (robot.turned.inverse() * way);
            libm::atan2(way.y, way.x).abs()
        });
        let cut_short = AHEAD * f64::from(PARTS.saturating_sub(free)) / f64::from(PARTS);
        Some(seconds + OFF_THE_WAY * off + cut_short)
    }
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

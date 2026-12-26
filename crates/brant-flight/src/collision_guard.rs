//! Stops a robot on wheels before it runs into something, whatever tells it to drive.
//!
//! A [`CollisionGuard`] is the last check before the motors. It takes a lidar and what the wheels say, and nothing else: no
//! map, no position and no estimate. So a mistake in any of those doesn't end in a wall.
//!
//! # How it works
//!
//! It allows a command only if the robot could still stop in time after it. For that it looks at the way that the robot would
//! drive until the next command, and from there until it stands. The wheels don't do at once what they are told, so it looks at
//! two ways: one if they answer at once, and one if they take as long as [`reaction`](CollisionGuardConfig::reaction) says. If
//! either gets too close to something, it tries the same arc with less speed, and at last it stops the robot. That is always
//! possible, as it was checked for the command before.
//!
//! What the lidar saw is as old as its scan. So the guard remembers how the wheels have rolled since, beam by beam.
//!
//! # What it doesn't do
//!
//! **It is no certified safety device.** It knows only what its sensor sees: nothing above, below or behind it, no glass, and
//! nothing behind a corner. And it is for what stands still. Somebody can still walk into the robot.

mod shape;
mod trail;

use strapdown::nalgebra::{Rotation2, Vector2, try_convert};
use strapdown::uom::si::acceleration::meter_per_second_squared;
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::angular_acceleration::radian_per_second_squared;
use strapdown::uom::si::f64::{Acceleration, Angle, AngularAcceleration, Length, Time};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::uom::si::time::{millisecond, second};
use strapdown::{Micros, PlanarPose};

use crate::{ControlFault, SpeedTurn};

pub use shape::RobotShape;
use trail::{Place, Rolling, Trail};

/// The settings of a [`CollisionGuard`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CollisionGuardConfig {
    /// The outline of the robot.
    pub shape: RobotShape,
    /// Where the lidar sits: ahead of the middle of the driven wheels as `north`, to the right of it as `east`, and turned.
    pub lidar: PlanarPose,
    /// The lidar sees nothing nearer than this. The robot stops before anything gets that near to it.
    pub smallest_range: Length,
    /// How far from everything the robot stops, at least. Take three times the noise of the lidar or more.
    pub room: Length,
    /// How fast it can get slower. **The guard counts on it**, so measure it on your floor and take less.
    pub braking: Acceleration,
    /// How fast it can stop turning. The guard counts on this one, too.
    pub turn_braking: AngularAcceleration,
    /// How long the wheels take to do what they are told, together with the time from one [`check`](CollisionGuard::check) to
    /// the next.
    pub reaction: Time,
    /// When the last scan has begun longer ago than this, or the wheels have said nothing for so long, the robot stops. Half a
    /// second at most.
    pub longest_silence: Time,
}

impl CollisionGuardConfig {
    /// For a small robot with a lidar in its middle that turns ten times a second and sees everything from 2 cm on. It has 3 cm of
    /// room, 1 m/s² to stop, 3 rad/s² to stop turning and 0.1 s to react, and may miss one scan.
    pub fn new(shape: RobotShape) -> Self {
        Self {
            shape,
            lidar: PlanarPose::default(),
            smallest_range: Length::new::<centimeter>(2.0),
            room: Length::new::<centimeter>(3.0),
            braking: Acceleration::new::<meter_per_second_squared>(1.0),
            turn_braking: AngularAcceleration::new::<radian_per_second_squared>(3.0),
            reaction: Time::new::<millisecond>(100.0),
            longest_silence: Time::new::<millisecond>(350.0),
        }
    }

    fn check(&self) -> Result<(), ControlFault> {
        let is_good = |number: f64| number.is_finite() && number > 0.0;
        let lidar = [self.lidar.north.value, self.lidar.east.value, self.lidar.heading.value];
        let checks = [
            (self.shape.is_good(), "a side of the robot isn't a positive number"),
            (
                lidar.iter().all(|number| number.is_finite()),
                "the place of the lidar isn't a number",
            ),
            (
                self.smallest_range.is_finite() && self.smallest_range >= Length::default(),
                "smallest_range is negative or no number",
            ),
            (is_good(self.room.value), "room isn't a positive number"),
            (is_good(self.braking.value), "braking isn't a positive number"),
            (is_good(self.turn_braking.value), "turn_braking isn't a positive number"),
            (is_good(self.reaction.value), "reaction isn't a positive number"),
            (
                is_good(self.longest_silence.value) && self.longest_silence <= Time::new::<second>(LONGEST_SILENCE),
                "longest_silence isn't between zero and half a second",
            ),
        ];
        let wrong = checks.into_iter().find(|(is_good, _)| !is_good);
        wrong.map_or(Ok(()), |(_, what)| Err(ControlFault::Setting(what)))
    }
}

/// One beam of a lidar, or one reading of a distance sensor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Echo {
    /// When it was measured.
    pub time: Micros,
    /// Where it points, from the forward axis of the sensor towards the right.
    pub angle: Angle,
    /// How far it went, or `None` if nothing came back.
    pub range: Option<Length>,
}

/// Why a [`CollisionGuard`] stepped in.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GuardReason {
    /// The robot is getting near something. It goes the same way, but slower.
    Slowed,
    /// It couldn't stop before something, not even at a quarter of the speed. It stands still.
    Blocked,
    /// No scan has come for too long, or none at all. It stands still.
    LidarQuiet,
    /// The wheels haven't said for too long how they roll, or never. It stands still.
    WheelsQuiet,
    /// What it was told isn't a number. It stands still.
    NotANumber,
}

/// What the wheels may do.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Guarded {
    /// How to roll.
    pub speeds: SpeedTurn,
    /// Why this isn't what was asked for, or `None` if it is.
    pub reason: Option<GuardReason>,
}

/// In seconds. The trail is longer by a turn of a lidar.
const LONGEST_SILENCE: f64 = 0.5;
/// Only the nearest point in each of so many directions is kept: one for each degree.
const DIRECTIONS: usize = 360;
/// At how many places on its way the robot is looked at.
const PLACES: u32 = 20;
/// Which parts of its speed are tried, the fastest first.
const PARTS_OF_SPEED: [f64; 4] = [1.0, 0.75, 0.5, 0.25];
/// Something that is nearly too close for the sensor to see it is too close, by this many metres.
const ALMOST_BLIND: f64 = 0.01;
/// By this many metres the distance to something may shrink, although the robot is already too close. It is the noise of rounding.
const NO_CLOSER: f64 = 1e-6;

/// The last check between whatever controls a robot on wheels and its motors. See the [module](self) for how it works.
///
/// Give it each turn of the lidar with [`see`](Self::see), what the wheels measure with [`roll`](Self::roll), and every command with
/// [`check`](Self::check). It allocates nothing, and there is a limit to how long each call takes. It is 14 kB large.
///
/// A distance sensor is a lidar with a single beam. For more than one sensor, take a guard for each, and hand the speeds from
/// one to the next.
///
/// # Examples
///
/// ```
/// use brant_flight::strapdown::Micros;
/// use brant_flight::strapdown::uom::si::f64::{Angle, AngularVelocity, Length, Velocity};
/// use brant_flight::strapdown::uom::si::{length::meter, velocity::meter_per_second};
/// use brant_flight::{CollisionGuard, CollisionGuardConfig, Echo, GuardReason, RobotShape, SpeedTurn};
///
/// let metres = Length::new::<meter>;
/// let shape = RobotShape::Round { radius: metres(0.12) };
/// let mut guard = CollisionGuard::new(&CollisionGuardConfig::new(shape))?;
///
/// let ahead = SpeedTurn { speed: Velocity::new::<meter_per_second>(0.5), turn_rate: AngularVelocity::default() };
/// // The robot stands, and has seen nothing yet.
/// guard.roll(Micros(0), &SpeedTurn::default());
/// assert_eq!(guard.check(Micros(0), &ahead).reason, Some(GuardReason::LidarQuiet));
///
/// // One beam straight ahead, which ends at a wall.
/// let mut see = |range| {
///     guard.see([Echo { time: Micros(0), angle: Angle::default(), range: Some(metres(range)) }]);
///     guard.check(Micros(20_000), &ahead).reason
/// };
/// assert_eq!(see(2.0), None);
/// assert_eq!(see(0.25), Some(GuardReason::Slowed));
/// assert_eq!(see(0.16), Some(GuardReason::Blocked));
/// # Ok::<(), brant_flight::ControlFault>(())
/// ```
#[derive(Debug, Clone, PartialEq)]
pub struct CollisionGuard {
    config: CollisionGuardConfig,
    /// The nearest point in each direction, on the trail in metres.
    seen: [Option<Vector2<f64>>; DIRECTIONS],
    /// When the last scan began.
    seen_at: Option<Micros>,
    /// Where the robot has been. `None` before its wheels have said anything.
    trail: Option<Trail>,
}

impl CollisionGuard {
    /// A guard that hasn't seen anything yet. Until it has, the robot stands still.
    ///
    /// # Errors
    ///
    /// Returns a [`ControlFault::Setting`] if one of the numbers can't be used.
    pub fn new(config: &CollisionGuardConfig) -> Result<Self, ControlFault> {
        config.check()?;
        Ok(Self {
            config: *config,
            seen: [None; DIRECTIONS],
            seen_at: None,
            trail: None,
        })
    }

    /// Takes how the wheels have rolled since the last call, as their encoders measured it.
    ///
    /// What isn't a number, or is older than the last one, is left out. After a gap that is longer than
    /// [`longest_silence`](CollisionGuardConfig::longest_silence), nobody knows any more where the points of the last scan are, so
    /// it waits for a new one.
    pub fn roll(&mut self, time: Micros, rolled: &SpeedTurn) {
        let rolling = Rolling::from(rolled);
        if !rolling.is_finite() {
            return;
        }
        let silence = self.config.longest_silence.get::<second>();
        let newest = self.trail.as_ref().map(|trail| trail.newest().0);
        let is_too_late = |newest: Micros| time.since(newest).is_some_and(|gap| gap.as_seconds() > silence);
        match &mut self.trail {
            Some(trail) if !newest.is_some_and(is_too_late) => trail.go_on(time, rolling),
            trail => {
                *trail = Some(Trail::new(time, rolling));
                self.seen_at = None;
            }
        }
    }

    /// Takes a whole turn of the lidar in the order in which it was measured, and forgets the one before.
    ///
    /// A beam that didn't come back counts as free. Points inside the outline are parts of the robot. A scan that began before
    /// the wheels first said something can't be used, and neither can one without beams.
    pub fn see(&mut self, echoes: impl IntoIterator<Item = Echo>) {
        self.seen = [None; DIRECTIONS];
        self.seen_at = None;
        let Some(trail) = &self.trail else { return };
        let mut rooms = [f64::INFINITY; DIRECTIONS];
        let mut began_at = None;
        for echo in echoes {
            let Some(place) = trail.at(echo.time) else { return };
            began_at.get_or_insert(echo.time);
            let Some(point) = self.point(&echo) else { continue };
            let room = self.room_to(point);
            let direction = direction(point);
            if let (Some(seen), Some(least)) = (self.seen.get_mut(direction), rooms.get_mut(direction))
                && self.config.shape.distance(point) > 0.0
                && room < *least
            {
                (*seen, *least) = (Some(place.out_of(point)), room);
            }
        }
        self.seen_at = began_at;
    }

    /// Checks what the robot is about to do. Call it for each command to the wheels, however often scans come.
    pub fn check(&self, now: Micros, wanted: &SpeedTurn) -> Guarded {
        let stopped = |reason| Guarded {
            speeds: SpeedTurn::default(),
            reason: Some(reason),
        };
        let next = Rolling::from(wanted);
        if !next.is_finite() {
            return stopped(GuardReason::NotANumber);
        }
        let silence = self.config.longest_silence.get::<second>();
        let is_fresh = |time: &Micros| Micros(now.0.saturating_sub(time.0)).as_seconds() <= silence;
        let Some(trail) = self.trail.as_ref().filter(|trail| is_fresh(&trail.newest().0)) else {
            return stopped(GuardReason::WheelsQuiet);
        };
        let here = trail.at(now).filter(|_| self.seen_at.as_ref().is_some_and(is_fresh));
        let Some(here) = here else {
            return stopped(GuardReason::LidarQuiet);
        };
        let (_, rolling) = trail.newest();
        let around = Around::new(self, &here, self.reach(&rolling, &next));
        let part = PARTS_OF_SPEED
            .into_iter()
            .find(|part| self.can_stop_after(&rolling, &next.times(*part), &around));
        part.map_or_else(
            || stopped(GuardReason::Blocked),
            |part| Guarded {
                speeds: SpeedTurn {
                    speed: wanted.speed * part,
                    turn_rate: wanted.turn_rate * part,
                },
                reason: (part < 1.0).then_some(GuardReason::Slowed),
            },
        )
    }

    /// Whether the robot can do what comes next and still stop in time, both if its wheels answer at once and if they answer late.
    fn can_stop_after(&self, rolling: &Rolling, next: &Rolling, around: &Around) -> bool {
        let reaction = self.config.reaction.get::<second>();
        let changing = self.seconds_between(rolling, next);
        // How far the wheels have got when they are told to stop.
        let changed = if changing > reaction { reaction / changing } else { 1.0 };
        let late = rolling.towards(next, changed);
        let is_free = |first: &Rolling, last: &Rolling| {
            let braking = self.seconds_between(last, &Rolling::default());
            let whole = 2.0 * reaction + braking;
            let speeds = |time: f64| {
                if time < reaction {
                    *first
                } else if time < 2.0 * reaction {
                    first.towards(last, ((time - reaction) / changing.min(reaction)).min(1.0))
                } else {
                    last.times(((whole - time) / braking).clamp(0.0, 1.0))
                }
            };
            self.is_free(speeds, whole / f64::from(PLACES), around)
        };
        is_free(next, next) && is_free(rolling, &late)
    }

    /// How far from the wheels something may be at most, in metres, that the robot could get too close to until it stands.
    fn reach(&self, rolling: &Rolling, next: &Rolling) -> f64 {
        let seconds = [rolling, next].map(|motion| {
            let braking = self.seconds_between(motion, &Rolling::default());
            2.0 * self.config.reaction.get::<second>() + braking
        });
        let way = rolling.speed.abs().max(next.speed.abs()) * seconds.into_iter().fold(0.0, f64::max);
        let edge = self.config.shape.largest() + self.config.room.get::<meter>();
        way + edge.max(self.lidar_place().norm() + self.blind())
    }

    /// How many seconds the wheels need at least from one motion to another.
    fn seconds_between(&self, from: &Rolling, to: &Rolling) -> f64 {
        let speed = (to.speed - from.speed).abs() / self.config.braking.get::<meter_per_second_squared>();
        let turn = (to.turn - from.turn).abs() / self.config.turn_braking.get::<radian_per_second_squared>();
        speed.max(turn)
    }

    /// Whether the robot gets too close to nothing at any of the [`PLACES`] on its way, which are `step` seconds apart.
    ///
    /// If it is too close to something already, it may go wherever it gets no closer to that, and not too close to anything else. If the places are so
    /// far apart that it could have touched something in between, the answer is no.
    fn is_free(&self, speeds: impl Fn(f64) -> Rolling, step: f64, around: &Around) -> bool {
        let shape = &self.config.shape;
        let room = self.config.room.get::<meter>();
        // On a way of this length, the middle of an arc is by half of the room nearer to a point beside it than its ends are.
        let farthest = (2.0 * libm::sqrt(shape.smallest() * room)).min(shape.smallest());
        let mut place = Place::default();
        (0..PLACES).all(|number| {
            let speeds = speeds((f64::from(number) + 0.5) * step);
            place = place.after(&speeds, step);
            let way = (speeds.speed.abs() + speeds.turn.abs() * shape.largest()) * step;
            way <= farthest
                && around.points().all(|point| {
                    let room = self.room_to(place.look_at(point));
                    room >= 0.0 || room >= self.room_to(point) - NO_CLOSER
                })
        })
    }

    /// Where a beam ended, forward and to the right of the wheels in metres, if it came back.
    fn point(&self, echo: &Echo) -> Option<Vector2<f64>> {
        let range = echo.range?.get::<meter>();
        let lidar = &self.config.lidar;
        let angle = (lidar.heading + echo.angle).get::<radian>();
        let point = self.lidar_place() + Rotation2::new(angle) * Vector2::new(range, 0.0);
        point.iter().all(|number| number.is_finite()).then_some(point)
    }

    fn lidar_place(&self) -> Vector2<f64> {
        let lidar = &self.config.lidar;
        Vector2::new(lidar.north.get::<meter>(), lidar.east.get::<meter>())
    }

    /// The distance in metres at which the lidar hardly sees anything any more.
    fn blind(&self) -> f64 {
        self.config.smallest_range.get::<meter>() + ALMOST_BLIND
    }

    /// How far something is from where it is too close, forward and to the right in metres. Negative if it is.
    fn room_to(&self, point: Vector2<f64>) -> f64 {
        let from_edge = self.config.shape.distance(point) - self.config.room.get::<meter>();
        from_edge.min((point - self.lidar_place()).norm() - self.blind())
    }
}

/// In which of the [`DIRECTIONS`] a point is.
fn direction(point: Vector2<f64>) -> usize {
    let turns = libm::atan2(point.y, point.x) / core::f64::consts::TAU + 0.5;
    let direction = try_convert::<f64, usize>(turns * DIRECTIONS as f64).unwrap_or(0);
    direction.min(DIRECTIONS.saturating_sub(1))
}

/// What is around the robot now.
struct Around {
    /// Forward and to the right in metres.
    points: [Option<Vector2<f64>>; DIRECTIONS],
}

impl Around {
    /// All within `reach` metres.
    fn new(guard: &CollisionGuard, here: &Place, reach: f64) -> Self {
        let look_at = |point| Some(here.look_at(point)).filter(|point| point.norm() <= reach);
        Self {
            points: guard.seen.map(|seen| seen.and_then(look_at)),
        }
    }

    fn points(&self) -> impl Iterator<Item = Vector2<f64>> + '_ {
        self.points.iter().flatten().copied()
    }
}

#[cfg(test)]
mod tests {
    use super::{CollisionGuard, CollisionGuardConfig, Echo, GuardReason, Guarded, RobotShape};
    use crate::{ControlFault, SpeedTurn};
    use strapdown::uom::si::angle::degree;
    use strapdown::uom::si::angular_velocity::radian_per_second;
    use strapdown::uom::si::f64::{Angle, AngularVelocity, Length, Time, Velocity};
    use strapdown::uom::si::length::meter;
    use strapdown::uom::si::time::second;
    use strapdown::uom::si::velocity::meter_per_second;
    use strapdown::{Micros, PlanarPose};

    const STILL: [f64; 2] = [0.0, 0.0];

    fn meters(number: f64) -> Length {
        Length::new::<meter>(number)
    }

    fn drive([speed, turn]: [f64; 2]) -> SpeedTurn {
        SpeedTurn {
            speed: Velocity::new::<meter_per_second>(speed),
            turn_rate: AngularVelocity::new::<radian_per_second>(turn),
        }
    }

    fn round() -> CollisionGuardConfig {
        CollisionGuardConfig::new(RobotShape::Round { radius: meters(0.12) })
    }

    /// 30 cm long ahead and 10 cm behind, and 30 cm wide.
    fn long() -> CollisionGuardConfig {
        CollisionGuardConfig::new(RobotShape::Box {
            front: meters(0.3),
            rear: meters(0.1),
            side: meters(0.15),
        })
    }

    fn echo(time: u64, degrees: f64, range: f64) -> Echo {
        Echo {
            time: Micros(time),
            angle: Angle::new::<degree>(degrees),
            range: Some(meters(range)),
        }
    }

    /// Something is at an angle and a distance from the middle of a robot that rolls as `rolling`, and now gets a command.
    fn check(config: &CollisionGuardConfig, at: [f64; 2], rolling: [f64; 2], wanted: [f64; 2]) -> Guarded {
        let mut guard = CollisionGuard::new(config).unwrap();
        guard.roll(Micros(0), &drive(rolling));
        guard.see([echo(0, at[0], at[1])]);
        guard.check(Micros(0), &drive(wanted))
    }

    fn reason(config: &CollisionGuardConfig, at: [f64; 2], wanted: [f64; 2]) -> Option<GuardReason> {
        check(config, at, wanted, wanted).reason
    }

    #[test]
    fn it_lets_the_robot_stop_just_in_time() {
        // From 0.5 m/s: 0.2 s at full speed, 12.5 cm to brake, and 3 cm of room.
        let needed = 0.12 + 0.1 + 0.125 + 0.03;
        let ahead = [0.5, 0.0];
        assert_eq!(reason(&round(), [0.0, needed + 0.001], ahead), None);
        assert_eq!(
            reason(&round(), [0.0, needed - 0.002], ahead),
            Some(GuardReason::Slowed)
        );
        let slowed = check(&round(), [0.0, needed - 0.002], STILL, ahead);
        assert_eq!(slowed.reason, Some(GuardReason::Slowed));
        assert_eq!(slowed.speeds, drive([0.375, 0.0]));
        assert_eq!(
            check(&round(), [0.0, 0.16], STILL, ahead).reason,
            Some(GuardReason::Blocked)
        );
    }

    #[test]
    fn it_minds_only_what_is_on_the_way() {
        assert_eq!(reason(&round(), [90.0, 0.16], [0.5, 0.0]), None);
        assert_eq!(reason(&round(), [180.0, 0.16], [0.5, 0.0]), None);
        assert_eq!(reason(&round(), [180.0, 0.16], [-0.5, 0.0]), Some(GuardReason::Blocked));
        // Ahead and to the right: only on the way of a turn to the right.
        assert_eq!(reason(&round(), [45.0, 0.25], [0.5, 0.0]), None);
        assert_eq!(reason(&round(), [45.0, 0.25], [0.5, 1.5]), Some(GuardReason::Blocked));
        assert_eq!(reason(&round(), [45.0, 0.25], [0.5, -1.5]), None);
    }

    #[test]
    fn it_minds_what_the_wheels_do_before_they_obey() {
        // It still rolls ahead, whatever it is told now.
        let backwards = [-0.1, 0.0];
        assert_eq!(check(&round(), [0.0, 0.25], STILL, backwards).reason, None);
        assert_eq!(
            check(&round(), [0.0, 0.25], [0.5, 0.0], backwards).reason,
            Some(GuardReason::Blocked)
        );
    }

    #[test]
    fn a_slowed_robot_stays_on_its_arc() {
        let slowed = check(&round(), [0.0, 0.3], STILL, [0.5, 0.2]);
        assert_eq!(slowed.reason, Some(GuardReason::Slowed));
        let ratio = slowed.speeds.turn_rate.value / slowed.speeds.speed.value;
        assert!((ratio - 0.4).abs() < 1e-12, "{slowed:?}");
    }

    #[test]
    fn a_robot_that_is_too_close_can_only_get_away() {
        let near = [0.0, 0.13];
        assert_eq!(
            check(&round(), near, STILL, [0.1, 0.0]).reason,
            Some(GuardReason::Blocked)
        );
        assert_eq!(check(&round(), near, STILL, [-0.1, 0.0]).reason, None);
        assert_eq!(check(&round(), near, STILL, [0.0, 1.0]).reason, None);
    }

    /// That it is too close to one thing allows it nothing with another.
    #[test]
    fn a_robot_that_is_too_close_backs_up_only_as_far_as_it_may() {
        let mut guard = CollisionGuard::new(&round()).unwrap();
        let back = drive([-0.06, 0.0]);
        guard.roll(Micros(0), &back);
        guard.see([echo(0, 0.0, 0.125)]);
        assert_eq!(guard.check(Micros(0), &back).reason, None);
        guard.see([echo(0, 180.0, 0.151)]);
        assert_eq!(guard.check(Micros(0), &back).reason, Some(GuardReason::Blocked));
    }

    #[test]
    fn it_stops_before_the_lidar_gets_blind() {
        let config = CollisionGuardConfig {
            smallest_range: meters(0.3),
            ..round()
        };
        assert_eq!(
            check(&config, [0.0, 0.312], STILL, [0.1, 0.0]).reason,
            Some(GuardReason::Blocked)
        );
        assert_eq!(check(&round(), [0.0, 0.312], STILL, [0.1, 0.0]).reason, None);
    }

    #[test]
    fn a_long_robot_minds_its_corners_when_it_turns() {
        // Beside its front corner, 40 cm from the middle. The corner is 33.5 cm out.
        assert_eq!(reason(&long(), [45.0, 0.4], [0.0, 1.0]), None);
        assert_eq!(reason(&long(), [45.0, 0.3], [0.0, 1.0]), Some(GuardReason::Blocked));
        assert_eq!(reason(&long(), [45.0, 0.3], [0.0, -1.0]), None);
        // Something inside of it is a part of it.
        assert_eq!(reason(&long(), [0.0, 0.2], [0.5, 0.0]), None);
    }

    #[test]
    fn the_lidar_can_sit_anywhere() {
        // Behind the wheels, and it looks to the right.
        let config = CollisionGuardConfig {
            lidar: PlanarPose {
                north: meters(-0.1),
                east: meters(0.0),
                heading: Angle::new::<degree>(90.0),
            },
            ..round()
        };
        assert_eq!(reason(&config, [-90.0, 0.47], [0.5, 0.0]), Some(GuardReason::Slowed));
        assert_eq!(reason(&config, [-90.0, 0.48], [0.5, 0.0]), None);
        assert_eq!(reason(&config, [0.0, 0.47], [0.5, 0.0]), None);
    }

    #[test]
    fn it_knows_how_far_the_robot_has_rolled_since_a_beam() {
        let mut guard = CollisionGuard::new(&round()).unwrap();
        let ahead = drive([0.5, 0.0]);
        for time in (0..=200_000).step_by(20_000) {
            guard.roll(Micros(time), &ahead);
        }
        // They are from the beginning and the end of the turn, and of the same wall.
        guard.see([echo(0, 0.0, 0.5), echo(100_000, 0.0, 0.45)]);
        // Now it is 40 cm away. The robot needs 37.5 cm.
        assert_eq!(guard.check(Micros(200_000), &ahead).reason, None);
        assert_eq!(guard.check(Micros(240_000), &ahead).reason, None);
        assert_eq!(guard.check(Micros(260_000), &ahead).reason, Some(GuardReason::Slowed));
    }

    #[test]
    fn it_stops_when_a_sensor_goes_quiet() {
        let ahead = drive([0.5, 0.0]);
        let mut guard = CollisionGuard::new(&round()).unwrap();
        let nothing = Echo {
            range: None,
            ..echo(1_000_000, 0.0, 0.0)
        };
        guard.see([nothing]);
        assert_eq!(
            guard.check(Micros(1_000_000), &ahead).reason,
            Some(GuardReason::WheelsQuiet)
        );
        guard.roll(Micros(1_000_000), &ahead);
        assert_eq!(
            guard.check(Micros(1_000_000), &ahead).reason,
            Some(GuardReason::LidarQuiet)
        );
        guard.see([nothing]);
        assert_eq!(guard.check(Micros(1_350_000), &ahead).reason, None);
        let stopped = guard.check(Micros(1_350_001), &ahead);
        assert_eq!(stopped.reason, Some(GuardReason::WheelsQuiet));
        assert_eq!(stopped.speeds, SpeedTurn::default());
        guard.roll(Micros(1_340_000), &ahead);
        assert_eq!(
            guard.check(Micros(1_350_001), &ahead).reason,
            Some(GuardReason::LidarQuiet)
        );
        // Beams from before the wheels were heard can't be placed.
        guard.roll(Micros(2_000_000), &ahead);
        guard.see([nothing]);
        assert_eq!(
            guard.check(Micros(2_000_000), &ahead).reason,
            Some(GuardReason::LidarQuiet)
        );
    }

    #[test]
    fn a_robot_that_is_too_fast_to_be_checked_is_slowed_even_where_nothing_is() {
        assert_eq!(reason(&round(), [0.0, 11.0], [1.2, 0.0]), None);
        let fast = check(&round(), [0.0, 11.0], STILL, [3.0, 0.0]);
        assert_eq!(fast.reason, Some(GuardReason::Slowed));
    }

    #[test]
    fn what_is_not_a_number_moves_nothing() {
        for wanted in [[f64::NAN, 0.0], [0.1, f64::INFINITY]] {
            let stopped = check(&round(), [0.0, 5.0], STILL, wanted);
            assert_eq!(stopped.reason, Some(GuardReason::NotANumber));
            assert_eq!(stopped.speeds, SpeedTurn::default());
        }
        let mut guard = CollisionGuard::new(&round()).unwrap();
        guard.roll(Micros(0), &drive([f64::NAN, 0.0]));
        guard.see([echo(0, 0.0, 5.0)]);
        let ahead = drive([0.5, 0.0]);
        assert_eq!(guard.check(Micros(0), &ahead).reason, Some(GuardReason::WheelsQuiet));
    }

    #[test]
    fn settings_that_can_not_be_right_are_refused() {
        let seconds = Time::new::<second>;
        for config in [
            CollisionGuardConfig::new(RobotShape::Round { radius: meters(0.0) }),
            CollisionGuardConfig {
                room: meters(f64::NAN),
                ..round()
            },
            CollisionGuardConfig {
                smallest_range: meters(-0.1),
                ..round()
            },
            CollisionGuardConfig {
                reaction: seconds(0.0),
                ..round()
            },
            CollisionGuardConfig {
                longest_silence: seconds(0.6),
                ..round()
            },
        ] {
            let refused = CollisionGuard::new(&config);
            assert!(matches!(refused, Err(ControlFault::Setting(_))), "{config:?}");
        }
    }
}

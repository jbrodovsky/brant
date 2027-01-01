//! Compares how a source of positions moves with what the IMU measures.
//!
//! Odometry that misses a part of the way, as that of a lidar does in a bare corridor, seems to slow down when it gets
//! there. The IMU has felt nothing of that. So each source is asked every time: how much further did it come in the last
//! second than in the one before? The IMU knows the answer without knowing the velocity or the place.
//!
//! Only the way along the ground counts, so gravity has no part in it as long as the attitude is right.

use strapdown::nalgebra::{Matrix3, Vector2, Vector3};
use strapdown::{Ecef, ImuIncrement, Micros, NavSolution, Ned, Position, Rot, SourceId, Vec3};

/// How many sources are watched. Any further one is believed without this check.
const MOST_WATCHED: usize = 3;

/// The way in a time as long as this is compared with that in the same time before. Longer would let the errors of the
/// IMU grow with the square of it, and shorter those of the source.
const HALF: Micros = Micros(1_000_000);
/// The shortest time between two marks. Messages that come faster are left out.
const MARK_INTERVAL: Micros = Micros(80_000);
/// Enough for twice [`HALF`] and the one before.
const MARKS: usize = 28;
/// After a longer silence, the watch begins anew.
const LONGEST_GAP: Micros = Micros(600_000);

/// The time from one remembered moment of the IMU to the next.
const PACE_INTERVAL: Micros = Micros(40_000);
/// Enough for messages that are a second old.
const PACES: usize = 27;

/// A difference of the ways that never counts, in metres. On a recording of a car, a good lidar odometry stays below 0.15 m.
const SMALLEST_DIFFERENCE: f64 = 0.3;
/// How many standard deviations of its errors a difference has to be.
const SIGMAS: f64 = 4.0;
/// How many bends it takes to know how strong the errors from message to message are.
const FEWEST_FOR_NOISE: f64 = 5.0;
/// How much of a change of speed can be missing without a contradiction: for the scale of the source, and for a stamp that
/// is a little off.
const SHARE_OF_CHANGE: f64 = 0.1;
/// About how strong gravity is, in m/s^2.
const GRAVITY: f64 = 9.81;

/// How long a source has to move as the IMU says again, until it is believed.
const PROVING_TIME: Micros = Micros(1_500_000);
/// About how fast the velocity from the IMU alone goes wrong, in m/s^2. A consumer IMU whose attitude is off by a degree makes this.
const IMU_DRIFT: f64 = 0.15;
/// The IMU alone is never trusted for longer than this, in seconds.
const LONGEST_ALONE: f64 = 30.0;

/// What the check says of a source.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Verdict {
    /// Nothing speaks against it.
    Agrees,
    /// It moves in another way than the IMU has measured.
    Contradicts,
    /// It has done so, and hasn't agreed for long enough since.
    Proving,
    /// It is believed again from now on.
    Cleared,
}

/// The motion along the ground since the start, to the north and to the east, from the IMU alone.
#[derive(Debug, Clone, Copy, Default)]
struct Pace {
    time: Micros,
    velocity: Vector2<f64>,
    way: Vector2<f64>,
}

impl Pace {
    fn between(&self, later: &Self, time: Micros) -> Self {
        let share = share(self.time, later.time, time);
        Self {
            time,
            velocity: self.velocity.lerp(&later.velocity, share),
            way: self.way.lerp(&later.way, share),
        }
    }
}

/// Which part of the time from `start` to `end` is over at `time`.
fn share(start: Micros, end: Micros, time: Micros) -> f64 {
    let whole = end.since(start).unwrap_or_default().as_seconds();
    let part = time.since(start).unwrap_or_default().as_seconds();
    if whole > 0.0 { part / whole } else { 0.0 }
}

/// What one source has said, beside what the IMU says.
#[derive(Debug, Clone, Copy)]
struct Mark {
    time: Micros,
    /// How much further the source has come than the IMU says. It grows evenly with an unknown velocity at the start.
    lead: Vector2<f64>,
    /// How far the source has come.
    way: Vector2<f64>,
    /// From the IMU.
    velocity: Vector2<f64>,
}

impl Mark {
    fn between(&self, later: &Self, time: Micros) -> Self {
        let share = share(self.time, later.time, time);
        Self {
            time,
            lead: self.lead.lerp(&later.lead, share),
            way: self.way.lerp(&later.way, share),
            velocity: self.velocity.lerp(&later.velocity, share),
        }
    }

    /// How fast the lead grows until `later`, in m/s.
    fn rate_until(&self, later: &Self) -> Option<Vector2<f64>> {
        let time = later.time.since(self.time)?.as_seconds();
        (time > 0.0).then(|| (later.lead - self.lead) / time)
    }
}

/// How much further the source has come than the IMU says, from `middle` to `end` and not yet from `start` to `middle`.
fn bend(start: &Mark, middle: &Mark, end: &Mark) -> Vector2<f64> {
    end.lead - middle.lead * 2.0 + start.lead
}

/// How sure the attitude is with which the IMU was read, in radians.
#[derive(Debug, Clone, Copy)]
struct Lean {
    tilt: f64,
    heading: f64,
}

impl Lean {
    fn of(solution: &NavSolution) -> Self {
        let variances = solution.attitude_covariance.si().diagonal();
        Self {
            tilt: libm::sqrt(variances.x.max(variances.y).max(0.0)),
            heading: libm::sqrt(variances.z.max(0.0)),
        }
    }
}

/// A source that has contradicted the IMU.
#[derive(Debug, Clone, Copy)]
struct Doubt {
    since: Micros,
    /// How fast its lead grew before.
    usual_rate: Vector2<f64>,
    /// By how much that has changed within [`HALF`], which is about the speed that it misses.
    missed: Vector2<f64>,
    /// Since when it moves as the IMU says again.
    agrees_since: Option<Micros>,
}

impl Doubt {
    /// After how many seconds the IMU alone is further off than a source that misses this much. The error of the one grows with
    /// the time, and that of the other with its square.
    fn longest(&self) -> f64 {
        (2.0 * self.missed.norm() / IMU_DRIFT).min(LONGEST_ALONE)
    }
}

/// Watches one source.
#[derive(Debug, Clone)]
struct Watch {
    source: SourceId,
    /// The last position that has become a mark.
    last: Vec3<Ecef, Position>,
    way: Vector2<f64>,
    /// The newest first.
    marks: [Option<Mark>; MARKS],
    /// The mean square of the source's errors along one axis that differ from message to message, and of how many messages.
    noise: f64,
    noise_count: f64,
    /// Whether the last mark was too far off.
    was_off: bool,
    doubt: Option<Doubt>,
}

impl Watch {
    const fn new(source: SourceId, place: Vec3<Ecef, Position>) -> Self {
        Self {
            source,
            last: place,
            way: Vector2::new(0.0, 0.0),
            marks: [None; MARKS],
            noise: 0.0,
            noise_count: 0.0,
            was_off: false,
            doubt: None,
        }
    }

    const fn newest(&self) -> Option<&Mark> {
        self.marks[0].as_ref()
    }

    /// Takes in a position, whose moment of the IMU is `pace`.
    fn hear(&mut self, place: Vec3<Ecef, Position>, to_ned: Rot<Ecef, Ned>, pace: &Pace, lean: Lean) -> Verdict {
        let age = self.newest().and_then(|newest| pace.time.since(newest.time));
        if self.newest().is_some() && age.is_none_or(|age| age < MARK_INTERVAL) {
            return self.verdict(pace.time);
        }
        if age.is_some_and(|age| age > LONGEST_GAP) {
            *self = Self::new(self.source, place);
        }
        self.way += (to_ned * (place - self.last)).si().xy();
        self.last = place;
        self.marks.rotate_right(1);
        self.marks[0] = Some(Mark {
            time: pace.time,
            lead: self.way - pace.way,
            way: self.way,
            velocity: pace.velocity,
        });
        self.take_out_a_jump();
        self.learn_noise();
        self.judge(lean);
        self.verdict(pace.time)
    }

    /// A source that corrects itself, or that is lined up anew, jumps once and moves on as before. One that goes on in another way
    /// doesn't. The mark after the jump shows which it is.
    fn take_out_a_jump(&mut self) {
        let [Some(newest), Some(jumped), Some(before), Some(first), ..] = self.marks else {
            return;
        };
        let rates = first
            .rate_until(&before)
            .zip(before.rate_until(&jumped))
            .zip(jumped.rate_until(&newest));
        let Some(((usual, during), after)) = rates else {
            return;
        };
        let time = jumped.time.since(before.time).unwrap_or_default().as_seconds();
        let jump = (during - usual) * time;
        // Without this, errors from message to message would be taken for jumps, and would add up.
        let smallest = SMALLEST_DIFFERENCE + self.explained_by_noise();
        if self.noise_count < FEWEST_FOR_NOISE
            || jump.norm() < smallest
            || (after - usual).norm() > 0.5 * (during - usual).norm()
        {
            return;
        }
        self.way -= jump;
        for mark in self.marks.iter_mut().take(2).flatten() {
            mark.lead -= jump;
            mark.way -= jump;
        }
    }

    /// Errors from message to message bend the lead at each mark, and a contradiction only at one.
    fn learn_noise(&mut self) {
        const MOST: f64 = 20.0;
        let [_, Some(newest), Some(middle), Some(oldest), ..] = self.marks else {
            return;
        };
        let bend = newest.lead - middle.lead * 2.0 + oldest.lead;
        // The variances of the three add up to six times that of one, along each of two axes.
        let square = bend.norm_squared() / 12.0;
        let believable = if self.noise_count < FEWEST_FOR_NOISE {
            square
        } else {
            square.min(9.0 * self.noise + 1e-4)
        };
        self.noise_count = (self.noise_count + 1.0).min(MOST);
        self.noise += (believable - self.noise) / self.noise_count;
    }

    /// How large a bend can be by the errors from message to message, in metres.
    fn explained_by_noise(&self) -> f64 {
        SIGMAS * libm::sqrt(6.0 * self.noise)
    }

    /// The mark at `time` before the newest one.
    fn at(&self, time: Micros) -> Option<Mark> {
        let after = self
            .marks
            .iter()
            .flatten()
            .take_while(|mark| mark.time >= time)
            .last()?;
        let before = self.marks.iter().flatten().find(|mark| mark.time <= time)?;
        Some(before.between(after, time))
    }

    /// The marks now, a [`HALF`] ago and two ago. "Now" is the last mark but one, since the newest can be a jump.
    fn three(&self) -> Option<[Mark; 3]> {
        let end = self.marks[1]?;
        let middle = self.at(Micros(end.time.0.checked_sub(HALF.0)?))?;
        let start = self.at(Micros(middle.time.0.checked_sub(HALF.0)?))?;
        Some([start, middle, end])
    }

    fn judge(&mut self, lean: Lean) {
        if let Some(doubt) = self.doubt {
            self.doubt = Some(self.look_again(doubt, lean));
            return;
        }
        let Some([start, middle, end]) = self.three() else {
            return;
        };
        let difference = bend(&start, &middle, &end);
        let expected_way = end.way - middle.way - difference;
        // One that gets faster has left what misled it, and is right again.
        let falls_behind = difference.dot(&expected_way) < 0.0;
        let is_off = falls_behind && difference.norm() > self.largest_difference(&start, &middle, &end, lean);
        if is_off && self.was_off {
            self.doubt = start.rate_until(&middle).map(|usual_rate| Doubt {
                since: end.time,
                usual_rate,
                missed: difference / HALF.as_seconds(),
                agrees_since: None,
            });
        }
        self.was_off = is_off;
    }

    /// What the errors of both explain, in metres.
    fn largest_difference(&self, start: &Mark, middle: &Mark, end: &Mark, lean: Lean) -> f64 {
        let change = (end.velocity - middle.velocity).norm() + (middle.velocity - start.velocity).norm();
        let half = HALF.as_seconds();
        let of_source = self.explained_by_noise() / SIGMAS;
        let of_tilt = GRAVITY * lean.tilt * half * half;
        let of_heading = lean.heading * change * half;
        let sigma = libm::sqrt(of_source * of_source + of_tilt * of_tilt + of_heading * of_heading);
        SMALLEST_DIFFERENCE + SIGMAS * sigma + SHARE_OF_CHANGE * change * half
    }

    /// Whether the source moves as the IMU says again. Either it goes as fast as before the contradiction, or it has got back the
    /// speed that it missed. The first is certain only as long as the velocity of the IMU has hardly drifted.
    fn look_again(&self, doubt: Doubt, lean: Lean) -> Doubt {
        let Some([start, middle, end]) = self.three() else {
            return doubt;
        };
        let half = HALF.as_seconds();
        let elapsed = end.time.since(doubt.since).unwrap_or_default().as_seconds();
        let of_source = SIGMAS * libm::sqrt(2.0 * self.noise) / half;
        let largest = SMALLEST_DIFFERENCE + of_source + GRAVITY * lean.tilt * elapsed;
        let rate = middle.rate_until(&end);
        let is_as_before = rate.is_some_and(|rate| (rate - doubt.usual_rate).norm() <= largest);

        let change = bend(&start, &middle, &end) / half;
        let share = change.dot(&doubt.missed) / doubt.missed.norm_squared();
        let missed = if share > 1.0 { change } else { doubt.missed };
        let is_back = share < -0.6;
        let goes_on = doubt.agrees_since.is_some() && share < 0.5;
        Doubt {
            missed,
            agrees_since: (is_as_before || is_back || goes_on).then(|| doubt.agrees_since.unwrap_or(end.time)),
            ..doubt
        }
    }

    /// What follows `now`. A doubt that is over is forgotten.
    fn verdict(&mut self, now: Micros) -> Verdict {
        let Some(doubt) = self.doubt else {
            return Verdict::Agrees;
        };
        let lasted = |since| now.since(since).unwrap_or_default();
        let is_proven = doubt.agrees_since.is_some_and(|since| lasted(since) >= PROVING_TIME);
        if is_proven || lasted(doubt.since).as_seconds() > doubt.longest() {
            *self = Self::new(self.source, self.last);
            return Verdict::Cleared;
        }
        if doubt.agrees_since.is_some() {
            Verdict::Proving
        } else {
            Verdict::Contradicts
        }
    }
}

/// Watches the sources of positions beside the IMU.
#[derive(Debug, Clone, Default)]
pub(crate) struct MotionCheck {
    now: Pace,
    /// The newest first.
    paces: [Option<Pace>; PACES],
    watches: [Option<Watch>; MOST_WATCHED],
}

impl MotionCheck {
    /// Goes on by an IMU sample that ends at `end`, for which `solution` is.
    pub(crate) fn follow(
        &mut self,
        end: Micros,
        sample: &ImuIncrement,
        solution: &NavSolution,
        to_ned: Rot<Ecef, Ned>,
    ) {
        let start = end.since(sample.interval).unwrap_or_default();
        let has_hole = self.now.time < start;
        if has_hole {
            self.forget();
        }
        let interval = sample.interval.as_seconds();
        let gained = to_ned * (solution.attitude * (sample.velocity - solution.accel_bias * sample.interval.as_time()));
        let gained: Vector3<f64> = *gained.si();
        let velocity = self.now.velocity + gained.xy();
        self.now = Pace {
            time: end,
            velocity,
            way: self.now.way + (self.now.velocity + velocity) * (0.5 * interval),
        };
        let kept = self.paces[0].and_then(|kept| end.since(kept.time));
        if kept.is_none_or(|age| age >= PACE_INTERVAL) {
            self.paces.rotate_right(1);
            self.paces[0] = Some(self.now);
        }
    }

    #[cfg(test)]
    pub(crate) fn latest(&self) -> std::string::String {
        std::format!("{:?}", self.now)
    }

    /// Without the IMU there is nothing to compare with.
    const fn forget(&mut self) {
        self.paces = [None; PACES];
        self.watches = [None, None, None];
    }

    fn at(&self, time: Micros) -> Option<Pace> {
        if time > self.now.time {
            return None;
        }
        let kept = || self.paces.iter().flatten();
        let before = kept().find(|pace| pace.time <= time)?;
        let after = kept().take_while(|pace| pace.time > time).last().unwrap_or(&self.now);
        Some(before.between(after, time))
    }

    /// Judges a position of the vehicle that `source` has measured at `time`.
    pub(crate) fn hear(
        &mut self,
        source: SourceId,
        time: Micros,
        place: Vec3<Ecef, Position>,
        solution: &NavSolution,
        to_ned: Rot<Ecef, Ned>,
    ) -> Verdict {
        // An estimator on a plane doesn't know how the ground leans, so gravity would count as motion.
        let known: &Matrix3<f64> = solution.position_covariance.si();
        let Some(pace) = self.at(time).filter(|_| known.m33 > 0.0) else {
            return Verdict::Agrees;
        };
        let Some(watch) = self.watch(source, time, place) else {
            return Verdict::Agrees;
        };
        watch.hear(place, to_ned, &pace, Lean::of(solution))
    }

    /// The watch of `source`. A new one takes the place of one whose source has been silent.
    fn watch(&mut self, source: SourceId, now: Micros, place: Vec3<Ecef, Position>) -> Option<&mut Watch> {
        let is_its = |watch: &Option<Watch>| watch.as_ref().is_some_and(|watch| watch.source == source);
        let is_silent = |watch: &Option<Watch>| {
            let newest = watch.as_ref().and_then(Watch::newest);
            newest.is_none_or(|newest| now.since(newest.time).is_some_and(|age| age > LONGEST_GAP))
        };
        let index = self.watches.iter().position(is_its);
        if index.is_none() {
            let free = self.watches.iter_mut().find(|watch| is_silent(watch))?;
            return Some(free.insert(Watch::new(source, place)));
        }
        self.watches.get_mut(index?)?.as_mut()
    }

    /// What was last said of `source`, for what else it measures.
    pub(crate) fn last_verdict(&self, source: SourceId) -> Verdict {
        let watch = self.watches.iter().flatten().find(|watch| watch.source == source);
        match watch.and_then(|watch| watch.doubt) {
            None => Verdict::Agrees,
            Some(doubt) if doubt.agrees_since.is_some() => Verdict::Proving,
            Some(_) => Verdict::Contradicts,
        }
    }
}

#[cfg(test)]
mod tests {
    use std::vec::Vec;

    use strapdown::uom::si::f64::{Angle, Length};
    use strapdown::uom::si::{angle, length};
    use strapdown::{Covariance, Geodetic, LatitudeLongitude, RollPitchHeading};

    use super::*;

    const SOURCE: SourceId = SourceId(4);
    const IMU_INTERVAL: Micros = Micros(5_000);
    const G: f64 = 9.81;

    /// A drive to the north, and what the source makes of it.
    #[derive(Clone, Copy)]
    struct Drive {
        speed: fn(f64) -> f64,
        /// Which share of the speed the source misses.
        misses: fn(f64) -> f64,
        /// By how much the source is off to the north, in metres, apart from that.
        is_off: fn(f64) -> f64,
        /// What the accelerometer shows too much to the north, in m/s^2.
        bias: f64,
        /// The time between two positions.
        interval: Micros,
        tilt_deg: f64,
        knows_height: bool,
    }

    impl Default for Drive {
        fn default() -> Self {
            Self {
                speed: |_| 5.0,
                misses: |_| 0.0,
                is_off: |_| 0.0,
                bias: 0.02,
                interval: Micros(100_000),
                tilt_deg: 0.2,
                knows_height: true,
            }
        }
    }

    fn place() -> Geodetic {
        let below = LatitudeLongitude {
            latitude: Angle::new::<angle::degree>(40.0),
            longitude: Angle::new::<angle::degree>(-75.0),
        };
        Geodetic::new(below, Length::new::<length::meter>(100.0)).unwrap()
    }

    /// It heads east while it drives north, so that a mistake in the axes shows.
    fn heading() -> Rot<strapdown::Body, Ned> {
        Rot::from_roll_pitch_heading(RollPitchHeading {
            heading: Angle::new::<angle::degree>(90.0),
            ..RollPitchHeading::default()
        })
    }

    impl Drive {
        fn solution(&self, time: Micros) -> NavSolution {
            let height = if self.knows_height { 1.0 } else { 0.0 };
            NavSolution {
                time,
                position: place().to_ecef(),
                velocity: Vec3::zeros(),
                attitude: place().ned_to_ecef() * heading(),
                accel_bias: Vec3::zeros(),
                gyro_bias: Vec3::zeros(),
                position_covariance: Covariance::from_standard_deviations::<length::meter>([1.0, 1.0, height]),
                velocity_covariance: Covariance::from_si(Matrix3::identity()),
                attitude_covariance: Covariance::from_standard_deviations::<angle::degree>([
                    self.tilt_deg,
                    self.tilt_deg,
                    1.0,
                ]),
            }
        }

        /// What the check says of each position until `end`, in seconds.
        fn verdicts(&self, end: f64) -> Vec<(f64, Verdict)> {
            let mut check = MotionCheck::default();
            let to_ned = place().ned_to_ecef().inverse();
            let (mut way, mut verdicts) = (0.0, Vec::new());
            let step = IMU_INTERVAL.as_seconds();
            let end = Micros::from_seconds(end).unwrap();
            for start in (0..end.0).step_by(5_000) {
                let before = Micros(start).as_seconds();
                let now = Micros(start.saturating_add(IMU_INTERVAL.0));
                let time = now.as_seconds();
                let gained = (self.speed)(time) - (self.speed)(before) + self.bias * step;
                let sample = ImuIncrement {
                    angle: Vec3::zeros(),
                    velocity: heading().inverse() * Vec3::from_si(Vector3::new(gained, 0.0, -G * step)),
                    interval: IMU_INTERVAL,
                };
                let solution = self.solution(now);
                check.follow(now, &sample, &solution, to_ned);
                way += (self.speed)(time) * (1.0 - (self.misses)(time)) * step;
                if now.0.is_multiple_of(self.interval.0) {
                    let seen = Vec3::from_si(Vector3::new(way + (self.is_off)(time), 0.0, 0.0));
                    let position = place().to_ecef() + place().ned_to_ecef() * seen;
                    verdicts.push((time, check.hear(SOURCE, now, position, &solution, to_ned)));
                }
            }
            verdicts
        }

        /// When the check says something for the first time.
        fn first(&self, verdict: Verdict) -> Option<f64> {
            let verdicts = self.verdicts(40.0);
            verdicts
                .iter()
                .find(|(_, said)| *said == verdict)
                .map(|(time, _)| *time)
        }
    }

    /// A corridor from 10 to 18 s.
    fn corridor(time: f64) -> bool {
        (10.0..18.0).contains(&time)
    }

    #[test]
    fn a_source_that_misses_half_of_the_way_contradicts_the_imu_until_it_is_through() {
        let drive = Drive {
            misses: |time| if corridor(time) { 0.5 } else { 0.0 },
            ..Drive::default()
        };
        let noticed = drive.first(Verdict::Contradicts).unwrap();
        assert!((10.0..10.8).contains(&noticed), "{noticed}");
        let agrees = drive.first(Verdict::Proving).unwrap();
        assert!((18.0..19.2).contains(&agrees), "{agrees}");
        let cleared = drive.first(Verdict::Cleared).unwrap();
        assert!((agrees + 1.3..agrees + 1.8).contains(&cleared), "{cleared}");
        let verdicts = drive.verdicts(40.0);
        let mut after = verdicts.iter().filter(|(time, _)| *time > cleared);
        assert!(after.all(|(_, said)| *said == Verdict::Agrees));
    }

    #[test]
    fn slow_positions_are_enough() {
        let drive = Drive {
            misses: |time| if corridor(time) { 0.5 } else { 0.0 },
            interval: Micros(500_000),
            ..Drive::default()
        };
        let noticed = drive.first(Verdict::Contradicts).unwrap();
        assert!((10.0..12.1).contains(&noticed), "{noticed}");
    }

    #[test]
    fn a_source_that_is_right_never_contradicts_the_imu() {
        let rough: fn(f64) -> f64 = |time| 5.0 + 5.0 * (0.7 * time).sin();
        // A metre is what a source with an error of 0.3 m in each position can be off.
        let noise: fn(f64) -> f64 = |time| 0.3 * (977.0 * time).sin();
        for (name, drive) in [
            (
                "it speeds up and brakes",
                Drive {
                    speed: rough,
                    ..Drive::default()
                },
            ),
            (
                "each position is a little off",
                Drive {
                    is_off: noise,
                    ..Drive::default()
                },
            ),
            (
                "it is 3 % too short",
                Drive {
                    speed: rough,
                    misses: |_| 0.03,
                    ..Drive::default()
                },
            ),
            (
                "it drifts",
                Drive {
                    is_off: |time| 0.02 * time * time,
                    ..Drive::default()
                },
            ),
        ] {
            assert_eq!(drive.first(Verdict::Contradicts), None, "{name}");
        }
    }

    /// Such as odometry that is lined up anew, or a map that is put right.
    #[test]
    fn a_jump_is_no_contradiction() {
        for jump in [(|time| if time > 10.0 { 7.0 } else { 0.0 }) as fn(f64) -> f64, |time| {
            if time > 10.0 { -7.0 } else { 0.0 }
        }] {
            let drive = Drive {
                is_off: jump,
                ..Drive::default()
            };
            assert_eq!(drive.first(Verdict::Contradicts), None);
        }
    }

    /// It isn't noticed when it begins, and it is right when it ends.
    #[test]
    fn a_source_that_gets_better_is_not_doubted() {
        let drive = Drive {
            misses: |time| (0.05 * (time - 5.0)).clamp(0.0, 0.5) * if time < 15.0 { 1.0 } else { 0.0 },
            ..Drive::default()
        };
        assert_eq!(drive.first(Verdict::Contradicts), None);
    }

    /// The error of the IMU alone grows, so a small miss is the lesser evil after a while.
    #[test]
    fn the_imu_is_not_trusted_for_longer_the_less_is_missed() {
        let forever = |misses| Drive {
            misses,
            ..Drive::default()
        };
        let lasted = |drive: Drive| {
            let end = drive.first(Verdict::Cleared).or_else(|| drive.first(Verdict::Proving));
            end.unwrap() - drive.first(Verdict::Contradicts).unwrap()
        };
        let little = lasted(forever(|time| if time > 5.0 { 0.2 } else { 0.0 }));
        let much = lasted(forever(|time| if time > 5.0 { 0.9 } else { 0.0 }));
        assert!(little < 15.0, "{little}");
        assert!(much > 2.0 * little && much < 31.0, "{much}, {little}");
    }

    /// With a bad attitude, gravity looks like a contradiction. On a plane, nobody knows how the ground leans.
    #[test]
    fn without_a_good_attitude_nothing_is_said() {
        let drive = Drive {
            misses: |time| if corridor(time) { 0.3 } else { 0.0 },
            ..Drive::default()
        };
        assert!(drive.first(Verdict::Contradicts).is_some());
        let leans = Drive { tilt_deg: 3.0, ..drive };
        assert_eq!(leans.first(Verdict::Contradicts), None);
        let on_a_plane = Drive {
            knows_height: false,
            ..drive
        };
        assert_eq!(on_a_plane.first(Verdict::Contradicts), None);
    }

    #[test]
    fn a_fourth_source_is_believed_and_takes_the_place_of_a_silent_one() {
        let drive = Drive::default();
        let mut check = MotionCheck::default();
        let mut hear = |number: u8, seconds: f64| {
            let time = Micros::from_seconds(seconds).unwrap();
            check
                .watch(SourceId(number), time, place().to_ecef())
                .is_some_and(|watch| {
                    let pace = Pace {
                        time,
                        ..Pace::default()
                    };
                    let to_ned = place().ned_to_ecef().inverse();
                    let _ = watch.hear(place().to_ecef(), to_ned, &pace, Lean::of(&drive.solution(time)));
                    true
                })
        };
        assert!([1, 2, 3].into_iter().all(|number| hear(number, 1.0)));
        assert!(!hear(4, 1.1));
        assert!(hear(4, 2.0));
    }
}

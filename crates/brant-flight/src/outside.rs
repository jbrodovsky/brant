//! Positions and velocities from outside of the autopilot: a listener that can do without them.
//!
//! Whoever knows where the vehicle is or how fast it moves can tell the autopilot, as a
//! [`PositionFix`] or a [`VelocityFix`] among the events of a [step](crate::Autopilot::step). That can be a program on a
//! companion computer or a driver on the microcontroller. The autopilot doesn't know how the source works, and it needs
//! none: **without such messages it flies just as if there were no listener.**
//!
//! Each source has a number of its own, a [`SourceId`], and is judged by itself.
//!
//! # What a message goes through
//!
//! 1. **Its time.** One from the future is refused, and so is one that is older than [`OLDEST_FIX`], or no newer than the
//!    last one of its kind from this source.
//! 2. **Its uncertainty.** Nobody is believed to be better than the [`OutsideLimits`] say. A source that claims more counts
//!    as this good. Lower them for a vehicle that has motion capture and no GNSS.
//! 3. **Its way to the present.** It takes a while to work out a position and to send it. Meanwhile the vehicle moves on,
//!    so the message is moved on as well, by what the estimator says of the motion since then. This makes a position more
//!    uncertain by the deviation of the estimator's velocity, for each second that it is late.
//! 4. **GNSS.** While there is GNSS, a source stays in reserve: its message is only compared with the solution, and the
//!    status says whether it fits. Sources take over once no fix has come for [`LONGEST_WITHOUT_GNSS`] that is good to
//!    [`LARGEST_GNSS_DEVIATION`], and step back with the next one. An estimator that needs
//!    [no IMU](crate::autopilot#without-an-imu) uses them from the start until there is GNSS.
//! 5. **The estimator.** It refuses numbers that can't be, and an [`Ins`](strapdown::Ins) has a gate for them. A message
//!    that doesn't fit what it knows is rejected, however often it comes.
//!
//! What became of them is in the [`Status::outside`](crate::Status::outside). **A source that is wrong or silent never
//! fails a part of the autopilot,** and no failsafe looks at it. Those look at the navigation as a whole.
//!
//! # Why GNSS goes first
//!
//! An estimator that fuses both can't tell which one is wrong. In simulated flights, a source that drifted by 0.3 m/s
//! pulled an x500 32 m away in two minutes, although its GNSS was good all the time: each message fitted the last ones,
//! until the fixes were what no longer fitted. In reserve, a source can't do any harm.
//!
//! A fix that the estimator rejects counts as well. When GNSS comes back and the source was wrong, the first fixes don't
//! fit, and the source would go on proving them wrong. So GNSS is believed when it says that it is good. **If it is
//! wrong and says that, no source helps.**
//!
//! This needs an estimator that [reports](MeasurementReport) what became of the positions of GNSS. Beside one that
//! doesn't, sources are used all the time.
//!
//! # What it can't see
//!
//! **A source that is wrong in a believable way while there is no GNSS.** If it is slowly led astray, it takes the vehicle
//! with it. Nor does the estimator know that the errors of a source stay the same from one message to the next: it takes
//! them for noise. So state a deviation that has these errors in it, and send no more messages than there is news.

use core::fmt;

use strapdown::nalgebra::{Matrix3, UnitQuaternion, Vector3};
use strapdown::uom::si::f64::{Length, Velocity};
use strapdown::uom::si::{length, velocity};
use strapdown::{
    Covariance, Ecef, Geodetic, GnssFix, LinearVelocity, MeasurementKind, MeasurementReport, Micros, NavError,
    NavSolution, Ned, Outcome, Position, PositionFix, Quantity, Rot, SensorEvent, SensorSample, SourceId, Vec3,
    VelocityFix,
};

use crate::ControlFault;

/// How late a message may be. The autopilot remembers for this long how the vehicle has moved.
pub const OLDEST_FIX: Micros = Micros(1_000_000);

/// After which time without a message a source counts as [silent](OutsideTrouble::Silent).
pub const LONGEST_SILENCE: Micros = Micros(2_000_000);

/// How long after the last good position of GNSS the sources take over.
pub const LONGEST_WITHOUT_GNSS: Micros = Micros(3_000_000);

/// The largest standard deviation, in metres, with which a position of GNSS keeps the sources in reserve.
///
/// It is that to the north or to the east. A receiver that is jammed may go on for a while, with positions that it says are bad. The estimator then
/// uses both.
pub const LARGEST_GNSS_DEVIATION: f64 = 10.0;

/// How far a message in reserve may be from the solution: the squared distance over the uncertainty of both. One good
/// message in 1,000 is further off. The gates of an [`Ins`](strapdown::Ins) have the same limit.
const LARGEST_DISTANCE: f64 = 16.27;

/// The smallest standard deviation of a position that is believed, along each axis, in metres.
///
/// A source that claims less would make the filter so sure of itself that it rejects good fixes of GNSS.
pub const SMALLEST_POSITION_DEVIATION: f64 = 0.5;

/// The smallest standard deviation of a velocity that is believed, along each axis, in m/s.
pub const SMALLEST_VELOCITY_DEVIATION: f64 = 0.1;

/// The smallest standard deviations that are believed, along each axis.
///
/// The defaults are [`SMALLEST_POSITION_DEVIATION`] and [`SMALLEST_VELOCITY_DEVIATION`], which are for a vehicle with GNSS.
/// Motion capture is good to millimetres, and a robot in a room needs that. There, choose about how far the source can be
/// off all the time, such as by the place of its markers.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OutsideLimits {
    /// Of a position.
    pub position: Length,
    /// Of a velocity.
    pub velocity: Velocity,
}

impl Default for OutsideLimits {
    fn default() -> Self {
        Self {
            position: Length::new::<length::meter>(SMALLEST_POSITION_DEVIATION),
            velocity: Velocity::new::<velocity::meter_per_second>(SMALLEST_VELOCITY_DEVIATION),
        }
    }
}

impl OutsideLimits {
    /// Checks that both are positive numbers.
    pub(crate) fn check(&self) -> Result<(), ControlFault> {
        let position = self.position.get::<length::meter>();
        let velocity = self.velocity.get::<velocity::meter_per_second>();
        if [position, velocity]
            .iter()
            .all(|limit| limit.is_finite() && *limit > 0.0)
        {
            return Ok(());
        }
        Err(ControlFault::Setting("a limit of outside isn't a positive number"))
    }
}

/// How many aids are kept track of. A source that sends positions and velocities counts as two.
pub const MOST_AIDS: usize = 6;

/// The time from one remembered moment to the next. With 10 m/s^2, the way in between is good to 2 mm.
const MEMORY_INTERVAL: Micros = Micros(40_000);
/// One more than [`OLDEST_FIX`] needs, and one for the moment before that.
const MEMORY_LENGTH: usize = 27;

/// What a source measures.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Aid {
    /// Where the vehicle is.
    Position,
    /// How fast it moves over the ground.
    Velocity,
}

impl fmt::Display for Aid {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Position => "position",
            Self::Velocity => "velocity",
        })
    }
}

/// Why a source isn't of use at the moment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OutsideTrouble {
    /// Nothing has come for [`LONGEST_SILENCE`].
    Silent,
    /// The last message was measured in the future. The clocks don't fit.
    FromTheFuture,
    /// The last message was older than [`OLDEST_FIX`], or from before the vehicle was armed.
    TooOld,
    /// The last message was no newer than the one before.
    OutOfOrder,
    /// The last message can't be true, or the estimator failed on it.
    Refused(NavError),
    /// The last message didn't fit the rest of the navigation.
    Rejected,
    /// The estimator hasn't used the last message, for another reason. It may not know how.
    Unused,
}

impl fmt::Display for OutsideTrouble {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Silent => write!(f, "nothing comes any more"),
            Self::FromTheFuture => write!(f, "it is stamped later than now"),
            Self::TooOld => write!(f, "it comes too late"),
            Self::OutOfOrder => write!(f, "it is no newer than the one before"),
            Self::Refused(error) => write!(f, "it can't be used: {error}"),
            Self::Rejected => write!(f, "it doesn't fit the rest of the navigation"),
            Self::Unused => write!(f, "the estimator doesn't use it"),
        }
    }
}

/// How one kind of message from one source is getting on. It prints as a sentence.
///
/// One good message in 1,000 is rejected by chance, so whoever reacts to a trouble should wait until it has lasted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OutsideAid {
    /// Which source it is.
    pub source: SourceId,
    /// What it measures.
    pub aid: Aid,
    /// When the last message came.
    pub heard_at: Micros,
    /// When the newest message was measured that came in time. `None` if none has.
    pub measured_at: Option<Micros>,
    /// Whether the last message was only compared with the solution, because GNSS is in use.
    pub is_in_reserve: bool,
    /// When the estimator has used one last. `None` if it never has.
    pub used_at: Option<Micros>,
    /// Why the source isn't of use at the moment, or `None` if it is.
    pub trouble: Option<OutsideTrouble>,
    /// Since when it has been of use without a break, or of none.
    pub since: Micros,
}

impl OutsideAid {
    /// Checks the stamp of a message that comes `now`, and keeps it if it is good.
    fn check_time(&mut self, now: Micros, measured_at: Micros) -> Result<(), OutsideTrouble> {
        let age = now.since(measured_at).ok_or(OutsideTrouble::FromTheFuture)?;
        if age > OLDEST_FIX {
            return Err(OutsideTrouble::TooOld);
        }
        if self.measured_at.is_some_and(|newest| measured_at <= newest) {
            return Err(OutsideTrouble::OutOfOrder);
        }
        self.measured_at = Some(measured_at);
        Ok(())
    }

    /// Notes whether it is of use.
    const fn note(&mut self, now: Micros, trouble: Option<OutsideTrouble>) {
        if trouble.is_some() != self.trouble.is_some() {
            self.since = now;
        }
        self.trouble = trouble;
    }
}

impl fmt::Display for OutsideAid {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "the {} of source {}: ", self.aid, self.source.0)?;
        match self.trouble {
            Some(trouble) => write!(f, "{trouble}"),
            None if self.is_in_reserve => write!(f, "in reserve while there is GNSS"),
            None => write!(f, "in use"),
        }
    }
}

/// Every source that has been heard since the vehicle was armed. Empty if none has.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct OutsideAids([Option<OutsideAid>; MOST_AIDS]);

impl OutsideAids {
    /// Each kind of message of each source.
    pub fn iter(&self) -> impl Iterator<Item = &OutsideAid> {
        self.0.iter().flatten()
    }

    /// How this kind of message from this source is getting on. `None` if none has come.
    pub fn get(&self, source: SourceId, aid: Aid) -> Option<&OutsideAid> {
        self.iter().find(|entry| entry.source == source && entry.aid == aid)
    }

    fn get_mut(&mut self, source: SourceId, aid: Aid) -> Option<&mut OutsideAid> {
        let mut entries = self.0.iter_mut().flatten();
        entries.find(|entry| entry.source == source && entry.aid == aid)
    }

    /// The entry of a message that comes `now`. A new source takes the place of one that is silent if there is no other.
    /// `None` if there is no place at all.
    fn hear(&mut self, now: Micros, source: SourceId, aid: Aid) -> Option<&mut OutsideAid> {
        if self.get(source, aid).is_none() {
            let is_silent = |entry: &OutsideAid| entry.trouble == Some(OutsideTrouble::Silent);
            let free = self.0.iter().position(Option::is_none);
            let place = free.or_else(|| self.0.iter().position(|entry| entry.as_ref().is_some_and(is_silent)))?;
            *self.0.get_mut(place)? = Some(OutsideAid {
                source,
                aid,
                heard_at: now,
                measured_at: None,
                is_in_reserve: false,
                used_at: None,
                trouble: Some(OutsideTrouble::Unused),
                since: now,
            });
        }
        let entry = self.get_mut(source, aid)?;
        entry.heard_at = now;
        Some(entry)
    }
}

/// Where the vehicle was at one moment, for whoever only wants to know how far it has come since.
#[derive(Debug, Clone, Copy)]
struct Moment {
    time: Micros,
    /// The way that the velocity has made since the estimator started. The estimated position also jumps with each fix
    /// that corrects it, and this doesn't.
    way: Vec3<Ecef, Position>,
    velocity: Vec3<Ecef, LinearVelocity>,
    attitude: UnitQuaternion<f64>,
}

impl Moment {
    /// What was between this moment and a later one.
    fn between(&self, later: &Self, time: Micros) -> Option<Self> {
        let whole = later.time.since(self.time)?;
        let part = time.since(self.time)?;
        if whole == Micros(0) {
            return Some(*self);
        }
        let share = part.as_seconds() / whole.as_seconds();
        Some(Self {
            time,
            way: self.way + (later.way - self.way) * share,
            velocity: self.velocity + (later.velocity - self.velocity) * share,
            attitude: self.attitude.nlerp(&later.attitude, share),
        })
    }
}

/// How the vehicle has moved in the last second.
#[derive(Debug, Clone)]
struct Memory {
    moments: [Option<Moment>; MEMORY_LENGTH],
    /// Where the next moment goes, in the place of the oldest.
    next: usize,
    newest: Moment,
}

impl Memory {
    fn new(solution: &NavSolution) -> Self {
        let newest = Moment {
            time: solution.time,
            way: Vec3::zeros(),
            velocity: solution.velocity,
            attitude: *solution.attitude.raw(),
        };
        let mut memory = Self {
            moments: [None; MEMORY_LENGTH],
            next: 0,
            newest,
        };
        memory.keep();
        memory
    }

    fn keep(&mut self) {
        if let Some(place) = self.moments.get_mut(self.next) {
            *place = Some(self.newest);
        }
        self.next = self.next.saturating_add(1) % MEMORY_LENGTH;
    }

    /// Goes on to the time of `solution`.
    fn follow(&mut self, solution: &NavSolution) {
        let elapsed = solution.time.since(self.newest.time).unwrap_or_default();
        self.newest = Moment {
            time: solution.time.max(self.newest.time),
            way: self.newest.way + solution.velocity * elapsed.as_time(),
            velocity: solution.velocity,
            attitude: *solution.attitude.raw(),
        };
        let kept = self.moments.iter().flatten().map(|moment| moment.time).max();
        let age = kept.and_then(|kept| self.newest.time.since(kept));
        if age.is_none_or(|age| age >= MEMORY_INTERVAL) {
            self.keep();
        }
    }

    /// The moment at `time`, if it isn't too long ago.
    fn at(&self, time: Micros) -> Option<Moment> {
        let kept = || self.moments.iter().flatten();
        let before = kept()
            .filter(|moment| moment.time <= time)
            .max_by_key(|moment| moment.time)?;
        let after = kept()
            .filter(|moment| moment.time > time)
            .min_by_key(|moment| moment.time)
            .unwrap_or(&self.newest);
        before.between(after, time)
    }
}

/// Listens to all sources: looks at each message before the estimator gets it, and at what becomes of it.
#[derive(Debug, Clone)]
pub(crate) struct Listener {
    aids: OutsideAids,
    limits: OutsideLimits,
    memory: Memory,
    /// When a good position of GNSS came last, or when the estimator started, unless sources are used at once. `None` if
    /// there was neither.
    gnss_at: Option<Micros>,
    /// Whether the last fix says that its position is good.
    gnss_is_good: bool,
}

impl Listener {
    /// One that hasn't heard anything yet, beside an estimator that starts with `solution`. With
    /// `uses_sources_at_once`, sources don't have to wait until GNSS has been silent for [`LONGEST_WITHOUT_GNSS`].
    pub(crate) fn new(solution: &NavSolution, limits: OutsideLimits, uses_sources_at_once: bool) -> Self {
        Self {
            aids: OutsideAids::default(),
            limits,
            memory: Memory::new(solution),
            gnss_at: (!uses_sources_at_once).then_some(solution.time),
            gnss_is_good: false,
        }
    }

    pub(crate) const fn aids(&self) -> &OutsideAids {
        &self.aids
    }

    /// Remembers the motion up to `solution`, and finds the sources that are silent `now`.
    pub(crate) fn go_on(&mut self, now: Micros, solution: &NavSolution) {
        self.memory.follow(solution);
        for entry in self.aids.0.iter_mut().flatten() {
            if now
                .since(entry.heard_at)
                .is_some_and(|silence| silence > LONGEST_SILENCE)
            {
                entry.note(now, Some(OutsideTrouble::Silent));
            }
        }
    }

    /// Notes how good a fix says it is, before the estimator gets it.
    pub(crate) fn look_at_gnss(&mut self, fix: &GnssFix) {
        let [north, east, _] = fix.position_covariance.standard_deviations::<length::meter>();
        self.gnss_is_good = north.max(east) <= LARGEST_GNSS_DEVIATION;
    }

    /// Looks at a message that comes `now`, and gives what the estimator should get, whose present solution is
    /// `solution`. That is `None` if the message is of no use or stays in reserve, and the entry of its source then says
    /// so. An event that isn't from outside stays as it is.
    ///
    /// # Errors
    ///
    /// Returns a [`NavError::Invalid`] if there is no room for another source.
    pub(crate) fn hear(
        &mut self,
        now: Micros,
        event: &SensorEvent,
        solution: &NavSolution,
    ) -> Result<Option<SensorEvent>, NavError> {
        let Some((source, aid)) = sender(&event.sample) else {
            return Ok(Some(*event));
        };
        let entry = self.aids.hear(now, source, aid).ok_or(NavError::Invalid {
            what: "outside source: there are too many",
        })?;
        self.memory.follow(solution);
        entry.is_in_reserve = self
            .gnss_at
            .is_some_and(|gnss_at| now.since(gnss_at).is_none_or(|age| age <= LONGEST_WITHOUT_GNSS));
        let usable = entry
            .check_time(now, event.measured_at)
            .and_then(|()| self.memory.bring_forward(event, solution, &self.limits));
        let checked = usable.and_then(|event| {
            if entry.is_in_reserve {
                compare(&event.sample, solution).map(|()| None)
            } else {
                Ok(Some(event))
            }
        });
        match checked {
            // The estimator will say what becomes of it.
            Ok(Some(event)) => return Ok(Some(event)),
            Ok(None) => entry.note(now, None),
            Err(trouble) => entry.note(now, Some(trouble)),
        }
        Ok(None)
    }

    /// Notes that the estimator has refused a message from outside.
    pub(crate) fn note_refusal(&mut self, now: Micros, sample: &SensorSample, error: NavError) {
        let entry = sender(sample).and_then(|(source, aid)| self.aids.get_mut(source, aid));
        if let Some(entry) = entry {
            entry.note(now, Some(OutsideTrouble::Refused(error)));
        }
    }

    /// Notes what became of a measurement, if it is one from outside or a position of GNSS.
    pub(crate) fn note_report(&mut self, now: Micros, report: &MeasurementReport) {
        let (source, aid) = match report.kind {
            MeasurementKind::GnssPosition => {
                if self.gnss_is_good && report.outcome != Outcome::Unused {
                    self.gnss_at = Some(now);
                }
                return;
            }
            MeasurementKind::Position(source) => (source, Aid::Position),
            MeasurementKind::Velocity(source) => (source, Aid::Velocity),
            _ => return,
        };
        let Some(entry) = self.aids.get_mut(source, aid) else {
            return;
        };
        let trouble = match report.outcome {
            Outcome::Accepted | Outcome::Forced => {
                entry.used_at = Some(now);
                None
            }
            Outcome::Rejected => Some(OutsideTrouble::Rejected),
            Outcome::Unused => Some(OutsideTrouble::Unused),
        };
        entry.note(now, trouble);
    }
}

/// Who sent a sample from outside, and what it is.
const fn sender(sample: &SensorSample) -> Option<(SourceId, Aid)> {
    match sample {
        SensorSample::Position(fix) => Some((fix.source, Aid::Position)),
        SensorSample::Velocity(fix) => Some((fix.source, Aid::Velocity)),
        _ => None,
    }
}

/// Refuses a covariance that can't be one. This comes first, because what is added to it on the way could hide that.
fn check_covariance(sample: &SensorSample) -> Result<(), OutsideTrouble> {
    let covariance = match sample {
        SensorSample::Position(fix) => *fix.covariance.si(),
        SensorSample::Velocity(fix) => *fix.covariance.si(),
        _ => return Ok(()),
    };
    if covariance.cholesky().is_some() {
        return Ok(());
    }
    Err(OutsideTrouble::Refused(NavError::Invalid {
        what: "covariance of an outside message",
    }))
}

/// Checks a message for the time of `solution` as an estimator would, without using it.
fn compare(sample: &SensorSample, solution: &NavSolution) -> Result<(), OutsideTrouble> {
    let to_ned = Geodetic::from_ecef(&solution.position).map(|place| place.ned_to_ecef().inverse());
    let to_ned = to_ned.map_err(OutsideTrouble::Refused)?;
    let (difference, uncertainty, known) = match sample {
        SensorSample::Position(fix) => {
            let vehicle = fix.position - solution.attitude * fix.lever_arm;
            let difference = to_ned * (vehicle - solution.position);
            (
                *difference.si(),
                *fix.covariance.si(),
                *solution.position_covariance.si(),
            )
        }
        // How fast a sensor goes around the vehicle isn't worth the trouble here.
        SensorSample::Velocity(fix) => {
            let difference = fix.velocity - to_ned * solution.velocity;
            (
                *difference.si(),
                *fix.covariance.si(),
                *solution.velocity_covariance.si(),
            )
        }
        _ => return Err(OutsideTrouble::Unused),
    };
    let both = (uncertainty + known).cholesky().ok_or(OutsideTrouble::Rejected)?;
    let distance = difference.dot(&both.solve(&difference));
    if !distance.is_finite() {
        return Err(OutsideTrouble::Refused(NavError::NonFinite {
            what: "outside message",
        }));
    }
    if distance > LARGEST_DISTANCE {
        return Err(OutsideTrouble::Rejected);
    }
    Ok(())
}

impl Memory {
    /// The same message as if it had been measured at the time of `solution`, unless it is for that time or a later one
    /// already. Either way, its deviation is one that can be believed.
    fn bring_forward(
        &self,
        event: &SensorEvent,
        solution: &NavSolution,
        limits: &OutsideLimits,
    ) -> Result<SensorEvent, OutsideTrouble> {
        check_covariance(&event.sample)?;
        let late_by = solution.time.since(event.measured_at).filter(|age| *age > Micros(0));
        let then = late_by.map(|_| self.at(event.measured_at).ok_or(OutsideTrouble::TooOld));
        let late = late_by.zip(then.transpose()?);
        let measured_at = event.measured_at.max(solution.time);
        let sample = match event.sample {
            SensorSample::Position(fix) => {
                let fix = late.map_or(fix, |(age, then)| self.move_position(fix, age, &then, solution));
                SensorSample::Position(PositionFix {
                    covariance: at_least(fix.covariance, limits.position.get::<length::meter>()),
                    ..fix
                })
            }
            SensorSample::Velocity(fix) => {
                let fix = late.map_or(Ok(fix), |(_, then)| self.move_velocity(fix, &then, solution));
                let fix = fix.map_err(OutsideTrouble::Refused)?;
                SensorSample::Velocity(VelocityFix {
                    covariance: at_least(fix.covariance, limits.velocity.get::<velocity::meter_per_second>()),
                    ..fix
                })
            }
            other => other,
        };
        Ok(SensorEvent {
            measured_at,
            sample,
            ..*event
        })
    }

    /// Adds the way since `then`, also that of the sensor around the vehicle.
    fn move_position(&self, fix: PositionFix, age: Micros, then: &Moment, solution: &NavSolution) -> PositionFix {
        let arm = |attitude| Rot::from_raw(attitude) * fix.lever_arm;
        let turned = arm(self.newest.attitude) - arm(then.attitude);
        let way = self.newest.way - then.way;
        let growth = solution.velocity_covariance.si() * (age.as_seconds() * age.as_seconds());
        PositionFix {
            position: fix.position + way + turned,
            covariance: Covariance::from_si(fix.covariance.si() + growth),
            ..fix
        }
    }

    /// Adds what the velocity has changed since `then`.
    fn move_velocity(&self, fix: VelocityFix, then: &Moment, solution: &NavSolution) -> Result<VelocityFix, NavError> {
        let to_ned = Geodetic::from_ecef(&solution.position)?.ned_to_ecef().inverse();
        Ok(VelocityFix {
            velocity: fix.velocity + to_ned * (self.newest.velocity - then.velocity),
            ..fix
        })
    }
}

/// `covariance` with no variance below that of `deviation`, in the SI unit.
fn at_least<Q: Quantity>(covariance: Covariance<Ned, Q>, deviation: f64) -> Covariance<Ned, Q> {
    let variances: Vector3<f64> = covariance.si().diagonal();
    let missing = variances.map(|variance| (deviation * deviation - variance).max(0.0));
    Covariance::from_si(covariance.si() + Matrix3::from_diagonal(&missing))
}

#[cfg(test)]
mod tests {
    use std::string::ToString;
    use std::vec::Vec;

    use strapdown::nalgebra::Vector3;
    use strapdown::uom::si::f64::{Angle, Length};
    use strapdown::uom::si::{angle, velocity};
    use strapdown::{FixVelocity, LatitudeLongitude, RollPitchHeading};

    use super::*;

    const SOURCE: SourceId = SourceId(4);

    fn place() -> Geodetic {
        let below = LatitudeLongitude {
            latitude: Angle::new::<angle::degree>(40.0),
            longitude: Angle::new::<angle::degree>(-75.0),
        };
        Geodetic::new(below, Length::new::<length::meter>(100.0)).unwrap()
    }

    /// After so many seconds, a vehicle is as far to the north as it has flown at 10 m/s, and it turns by 90 degrees a
    /// second.
    fn solution(seconds: f64) -> NavSolution {
        let north = Vec3::north_east_down::<length::meter>(10.0 * seconds, 0.0, 0.0);
        let heading = Angle::new::<angle::degree>(90.0 * seconds);
        let attitude = RollPitchHeading {
            heading,
            ..RollPitchHeading::default()
        };
        NavSolution {
            time: Micros::from_seconds(seconds).unwrap(),
            position: place().to_ecef() + place().ned_to_ecef() * north,
            velocity: place().ned_to_ecef() * Vec3::north_east_down::<velocity::meter_per_second>(10.0, 0.0, 0.0),
            attitude: place().ned_to_ecef() * Rot::from_roll_pitch_heading(attitude),
            accel_bias: Vec3::zeros(),
            gyro_bias: Vec3::zeros(),
            position_covariance: Covariance::from_standard_deviations::<length::meter>([1.0; 3]),
            velocity_covariance: Covariance::from_standard_deviations::<velocity::meter_per_second>([2.0; 3]),
            attitude_covariance: Covariance::from_standard_deviations::<angle::degree>([1.0; 3]),
        }
    }

    /// What a good source says of the moment of `solution`, good to `deviation`.
    fn position(solution: &NavSolution, deviation: f64) -> SensorEvent {
        event(
            solution.time,
            SensorSample::Position(PositionFix {
                source: SOURCE,
                position: solution.position,
                covariance: Covariance::from_standard_deviations::<length::meter>([deviation; 3]),
                lever_arm: Vec3::zeros(),
            }),
        )
    }

    const fn event(measured_at: Micros, sample: SensorSample) -> SensorEvent {
        SensorEvent {
            measured_at,
            available_at: measured_at,
            sample,
        }
    }

    /// One that has listened from the start to 5 s, without GNSS.
    fn listener() -> Listener {
        let mut listener = Listener::new(&solution(0.0), OutsideLimits::default(), false);
        for step in 1..=1_250 {
            let solution = solution(f64::from(step) * 0.004);
            listener.go_on(solution.time, &solution);
        }
        listener
    }

    /// What the estimator gets of `event` at 5 s.
    fn hear(listener: &mut Listener, event: &SensorEvent) -> Option<SensorSample> {
        let now = solution(5.0);
        let usable = listener.hear(now.time, event, &now).unwrap();
        usable.map(|event| {
            assert_eq!(event.measured_at, now.time);
            event.sample
        })
    }

    fn heard_position(listener: &mut Listener, event: &SensorEvent) -> PositionFix {
        match hear(listener, event) {
            Some(SensorSample::Position(fix)) => fix,
            other => panic!("{other:?}"),
        }
    }

    fn trouble(listener: &Listener) -> Option<OutsideTrouble> {
        listener.aids().get(SOURCE, Aid::Position).unwrap().trouble
    }

    fn report(kind: MeasurementKind, outcome: Outcome) -> MeasurementReport {
        MeasurementReport {
            measured_at: Micros(0),
            kind,
            nis: None,
            degrees_of_freedom: 3,
            outcome,
        }
    }

    #[test]
    fn a_late_position_is_moved_on_and_less_certain() {
        let mut listener = listener();
        let late = position(&solution(4.49), 3.0);
        let fix = heard_position(&mut listener, &late);
        let error = (fix.position - solution(5.0).position).si().norm();
        assert!(error < 1e-3, "{error}");
        // 3 m, and 2 m/s for 0.51 s.
        let expected = 3.0_f64.hypot(1.02);
        for deviation in fix.covariance.standard_deviations::<length::meter>() {
            assert!((deviation - expected).abs() < 1e-9, "{deviation}");
        }
    }

    /// The sensor was in front of the vehicle, which pointed to the north-east then and points to the east now.
    #[test]
    fn a_late_position_turns_with_the_vehicle() {
        let mut listener = listener();
        let then = solution(4.5);
        let lever_arm = Vec3::forward_right_down::<length::meter>(2.0, 0.0, 0.0);
        let mut late = position(&then, 3.0);
        if let SensorSample::Position(fix) = &mut late.sample {
            fix.lever_arm = lever_arm;
            fix.position = fix.position + then.attitude * lever_arm;
        }
        let fix = heard_position(&mut listener, &late);
        let now = solution(5.0);
        let error = (fix.position - now.attitude * lever_arm - now.position).si().norm();
        assert!(error < 1e-3, "{error}");
    }

    #[test]
    fn a_late_velocity_gets_what_the_vehicle_has_gained() {
        let mut listener = Listener::new(&solution(0.0), OutsideLimits::default(), false);
        let accelerating = |seconds: f64| {
            let mut solution = solution(seconds);
            solution.velocity = solution.velocity * seconds;
            solution
        };
        for step in 1..=1_250 {
            let solution = accelerating(f64::from(step) * 0.004);
            listener.go_on(solution.time, &solution);
        }
        let late = event(
            Micros(4_500_000),
            SensorSample::Velocity(VelocityFix {
                source: SOURCE,
                velocity: Vec3::north_east_down::<velocity::meter_per_second>(44.0, 1.0, 0.0),
                covariance: Covariance::from_standard_deviations::<velocity::meter_per_second>([0.3; 3]),
                lever_arm: Vec3::zeros(),
            }),
        );
        let now = accelerating(5.0);
        let Some(SensorEvent {
            sample: SensorSample::Velocity(fix),
            ..
        }) = listener.hear(now.time, &late, &now).unwrap()
        else {
            panic!("{listener:?}");
        };
        let error = (fix.velocity.si() - Vector3::new(49.0, 1.0, 0.0)).norm();
        assert!(error < 1e-3, "{error}");
    }

    #[test]
    fn nobody_is_believed_to_be_perfect() {
        let fix = heard_position(&mut listener(), &position(&solution(5.0), 1e-3));
        let deviations = fix.covariance.standard_deviations::<length::meter>();
        for deviation in deviations {
            assert!((deviation - SMALLEST_POSITION_DEVIATION).abs() < 1e-9, "{deviations:?}");
        }
    }

    #[test]
    fn a_stamp_must_be_new_and_not_too_old() {
        let mut listener = listener();
        let mut heard = |seconds| {
            let is_used = hear(&mut listener, &position(&solution(seconds), 1.0)).is_some();
            (is_used, trouble(&listener))
        };
        assert_eq!(heard(5.1), (false, Some(OutsideTrouble::FromTheFuture)));
        assert_eq!(heard(3.99), (false, Some(OutsideTrouble::TooOld)));
        assert!(heard(4.0).0);
        assert_eq!(heard(4.0), (false, Some(OutsideTrouble::OutOfOrder)));
        assert!(heard(4.2).0);
        assert_eq!(heard(4.1), (false, Some(OutsideTrouble::OutOfOrder)));
    }

    #[test]
    fn the_status_says_what_became_of_a_message_and_since_when() {
        let mut listener = listener();
        let kind = MeasurementKind::Position(SOURCE);
        assert!(hear(&mut listener, &position(&solution(5.0), 1.0)).is_some());
        // An estimator that doesn't know such messages says nothing.
        assert_eq!(trouble(&listener), Some(OutsideTrouble::Unused));
        listener.note_report(Micros(5_000_000), &report(kind, Outcome::Accepted));
        listener.note_report(Micros(6_000_000), &report(kind, Outcome::Accepted));
        let aid = *listener.aids().get(SOURCE, Aid::Position).unwrap();
        assert_eq!((aid.since, aid.used_at), (Micros(5_000_000), Some(Micros(6_000_000))));
        assert_eq!(aid.to_string(), "the position of source 4: in use");
        listener.note_report(Micros(6_500_000), &report(kind, Outcome::Rejected));
        assert_eq!(trouble(&listener), Some(OutsideTrouble::Rejected));
        listener.go_on(Micros(7_000_001), &solution(7.0));
        let aid = *listener.aids().get(SOURCE, Aid::Position).unwrap();
        assert_eq!(
            (aid.since, aid.trouble),
            (Micros(6_500_000), Some(OutsideTrouble::Silent))
        );
        assert_eq!(aid.to_string(), "the position of source 4: nothing comes any more");
    }

    #[test]
    fn a_new_source_only_takes_the_place_of_a_silent_one() {
        let mut listener = listener();
        let mut from = |now: f64, source| {
            let now = solution(now);
            let mut event = position(&now, 1.0);
            if let SensorSample::Position(fix) = &mut event.sample {
                fix.source = SourceId(source);
            }
            let heard = listener.hear(now.time, &event, &now);
            listener.go_on(now.time, &now);
            heard
        };
        for source in 1..=6 {
            assert!(from(5.0, source).unwrap().is_some());
        }
        let too_many = NavError::Invalid {
            what: "outside source: there are too many",
        };
        assert_eq!(from(5.0, 7), Err(too_many));
        for source in [1, 2, 4, 5, 6] {
            assert!(from(7.0, source).unwrap().is_some());
        }
        assert!(from(7.1, 1).unwrap().is_some());
        assert!(from(7.2, 7).unwrap().is_some());
        let sources: Vec<_> = listener.aids().iter().map(|aid| aid.source.0).collect();
        assert_eq!(sources, [1, 2, 7, 4, 5, 6]);
    }

    /// A fix of GNSS that is good to `deviation`, and what became of it.
    fn gnss(listener: &mut Listener, deviation: f64, outcome: Outcome) {
        listener.look_at_gnss(&GnssFix {
            position: solution(5.0).position,
            position_covariance: Covariance::from_standard_deviations::<length::meter>([deviation; 3]),
            velocity: FixVelocity::None,
        });
        listener.note_report(Micros(5_000_000), &report(MeasurementKind::GnssPosition, outcome));
    }

    #[test]
    fn with_good_gnss_a_source_is_only_compared() {
        for outcome in [Outcome::Accepted, Outcome::Forced, Outcome::Rejected] {
            let mut listener = listener();
            gnss(&mut listener, 3.0, outcome);
            assert_eq!(hear(&mut listener, &position(&solution(4.8), 1.0)), None);
            assert_eq!(trouble(&listener), None);
            let aid = listener.aids().get(SOURCE, Aid::Position).unwrap();
            assert!(aid.is_in_reserve && aid.used_at.is_none());
            assert_eq!(
                aid.to_string(),
                "the position of source 4: in reserve while there is GNSS"
            );
            // It is 10 m off, and both together are good to 1.4 m.
            let mut wrong = position(&solution(4.0), 1.0);
            wrong.measured_at = Micros(5_000_000);
            assert_eq!(hear(&mut listener, &wrong), None);
            assert_eq!(trouble(&listener), Some(OutsideTrouble::Rejected));
        }
    }

    #[test]
    fn with_gnss_that_is_of_no_use_a_source_is_used() {
        for (deviation, outcome) in [(30.0, Outcome::Accepted), (3.0, Outcome::Unused)] {
            let mut listener = listener();
            gnss(&mut listener, deviation, outcome);
            assert!(hear(&mut listener, &position(&solution(5.0), 1.0)).is_some());
        }
    }

    #[test]
    fn a_source_takes_over_when_gnss_has_been_silent() {
        let mut listener = listener();
        gnss(&mut listener, 3.0, Outcome::Accepted);
        let mut is_used = |seconds| {
            let now = solution(seconds);
            listener.hear(now.time, &position(&now, 1.0), &now).unwrap().is_some()
        };
        assert!(!is_used(8.0));
        assert!(is_used(8.1));
    }
}

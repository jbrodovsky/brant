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
//!    A position whose deviation along down is infinite [has no height](PositionFix::has_height), as from a lidar that scans
//!    level. It is judged by its place alone.
//! 3. **Its way to the present.** It takes a while to work out a position and to send it. Meanwhile the vehicle moves on,
//!    so the message is moved on as well, by what the estimator says of the motion since then. This makes a position more
//!    uncertain by the deviation of the estimator's velocity, for each second that it is late.
//! 4. **The ranking.** While a [better source](crate::ranking) leads, this one stays in reserve: its message is only
//!    compared with the solution, and the status says whether it fits. By default, GNSS is the best. An estimator that needs
//!    [no IMU](crate::autopilot#without-an-imu) uses the others from the start until there is GNSS.
//! 5. **The estimator.** It refuses numbers that can't be, and an [`Ins`](strapdown::Ins) has a gate for them. A message
//!    that doesn't fit what it knows is rejected, however often it comes. Only [a source that comes
//!    back](crate::ranking#a-source-that-comes-back) can correct the estimator. That is for the autopilot to say: whatever
//!    [`PositionFix::is_reference`] a message has makes no difference.
//!
//! What became of them is in the [`Status::outside`](crate::Status::outside). **A source that is wrong or silent never
//! fails a part of the autopilot,** and no failsafe looks at it. Those look at the navigation as a whole.
//!
//! GNSS takes part in that ranking as well. If another source leads, a fix stays in reserve like any other message: the
//! estimator doesn't get it, and there is no report of it. [`Status::gnss`](crate::Status::gnss) says so.
//!
//! This needs an estimator that [reports](MeasurementReport) what became of the positions. Beside one that doesn't, no
//! source ever leads, so all that have fitted the solution once are used all the time.
//!
//! # A source that misses a part of the way
//!
//! In a bare corridor or a tunnel, the odometry of a lidar or a camera can report too short a way, and doesn't know. It then
//! seems to slow down when it gets there, and the IMU has felt nothing of that. So the listener compares how much further a source
//! came in the last second than in the one before with what the IMU has measured. If the source falls behind by more than the
//! errors of both explain, it is [in trouble](OutsideTrouble::ContradictsImu), and neither its positions nor its velocities
//! are used. That goes on until it has the speed back that it was missing, and for another second and a half in reserve. Then it counts as a source that
//! comes back.
//!
//! - **The IMU has the last word only for a while,** because its own errors grow with the square of the time. The less a source
//!   misses, the sooner it is believed again although it still does, and after half a minute in any case.
//! - **A jump is no such contradiction.** Odometry that is lined up anew jumps, and goes on as before.
//! - **It takes an IMU, and an attitude that is good to about a degree,** or gravity looks like motion. An estimator on a plane, which doesn't
//!   know how the ground leans, has no such check. Nor has an estimator with several
//!   IMUs, a source of which only velocities come, or a fourth one.
//!
//! # More receivers
//!
//! A vehicle with several GNSS receivers sends the fixes of the first as a [`GnssFix`], and those of the others as a [`PositionFix`]
//! and a [`VelocityFix`] with the sources 1 and 2. [`OutsideLimits::more_receivers`] says how many there are. They are part of the
//! vehicle, so nothing of the above holds for them. **Together with the first they are GNSS:** the estimator gets the fixes of all
//! as long as GNSS isn't held back in the ranking, each of them as a [reference](PositionFix::is_reference). If the first one falls
//! silent, GNSS goes on leading with the others. It is for the estimator to weigh them, and to leave out one that goes wrong, as a
//! [`FederatedIns`](strapdown::FederatedIns) does. Something that is no receiver needs another source than these.
//!
//! # What it can't see
//!
//! **A source that is wrong in a believable way while no better one leads.** If it is slowly led astray, it takes the vehicle
//! with it. That includes one that begins to miss a part of the way little by little, and one that is wrong by less than about 1 m/s. Nor does the estimator know that the errors of a source stay the same from one message to the next: it takes
//! them for noise. So state a deviation that has these errors in it, and send no more messages than there is news.

use core::fmt;

use strapdown::nalgebra::{Matrix3, UnitQuaternion, Vector3};
use strapdown::uom::si::f64::{Length, Velocity};
use strapdown::uom::si::{length, velocity};
use strapdown::{
    Covariance, Ecef, GnssFix, ImuIncrement, LinearVelocity, MeasurementKind, MeasurementReport, Micros, NavError,
    NavSolution, Ned, Outcome, Position, PositionFix, Quantity, Rot, SensorEvent, SensorSample, SourceId, Vec3,
    VelocityFix,
};

use crate::motion_check::{MotionCheck, Verdict};
use crate::ranking::{PositionSource, SourceRanking, Standings};
use crate::{ControlFault, NavigationFrame};

/// How late a message may be. The autopilot remembers for this long how the vehicle has moved.
pub const OLDEST_FIX: Micros = Micros(1_000_000);

/// After which time without a message a source counts as [silent](OutsideTrouble::Silent).
pub const LONGEST_SILENCE: Micros = Micros(2_000_000);

/// How far a message in reserve may be from the solution: the squared distance over the uncertainty of both. One good
/// message in 1,000 is further off. The gates of an [`Ins`](strapdown::Ins) have the same limit.
pub(crate) const LARGEST_DISTANCE: f64 = 16.27;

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
    /// How many GNSS receivers the vehicle has beside the one that sends each [`GnssFix`]. Their positions and velocities have
    /// the sources from 1 to this number, and are [no messages from outside](self#more-receivers). The default is 0.
    pub more_receivers: u8,
}

impl Default for OutsideLimits {
    fn default() -> Self {
        Self {
            position: Length::new::<length::meter>(SMALLEST_POSITION_DEVIATION),
            velocity: Velocity::new::<velocity::meter_per_second>(SMALLEST_VELOCITY_DEVIATION),
            more_receivers: 0,
        }
    }
}

impl OutsideLimits {
    /// Whether `source` is a GNSS receiver of the vehicle.
    const fn is_receiver(&self, source: SourceId) -> bool {
        source.0 > 0 && source.0 <= self.more_receivers
    }

    /// The place of `source` in the [ranking](crate::ranking), where all receivers of the vehicle count as GNSS.
    pub(crate) const fn ranked(&self, source: PositionSource) -> PositionSource {
        match source {
            PositionSource::Outside(source) if self.is_receiver(source) => PositionSource::Gnss,
            other => other,
        }
    }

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
    /// The [ranking](crate::SourceRanking::only) leaves this source out.
    LeftOut,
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
    /// The source [moves in another way](self#a-source-that-misses-a-part-of-the-way) than the IMU has measured.
    ContradictsImu,
    /// The estimator hasn't used the last message, for another reason. It may not know how.
    Unused,
}

impl fmt::Display for OutsideTrouble {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Silent => write!(f, "nothing comes any more"),
            Self::LeftOut => write!(f, "the ranking leaves it out"),
            Self::FromTheFuture => write!(f, "it is stamped later than now"),
            Self::TooOld => write!(f, "it comes too late"),
            Self::OutOfOrder => write!(f, "it is no newer than the one before"),
            Self::Refused(error) => write!(f, "it can't be used: {error}"),
            Self::Rejected => write!(f, "it doesn't fit the rest of the navigation"),
            Self::ContradictsImu => write!(f, "it moves in another way than the IMU says"),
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
    /// Whether the last message was only compared with the solution: a [better source](crate::ranking) leads, or this one
    /// is doubted.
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
            None if self.is_in_reserve => write!(f, "in reserve"),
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

/// What became of the last fix of GNSS.
///
/// This can change from one fix to the next: one that is only a little off may fit by chance. So whoever reacts to
/// [`Doubted`](Self::Doubted) should wait until it has lasted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GnssUse {
    /// The estimator got it. Its [reports](MeasurementReport) say whether it accepted it.
    InUse,
    /// It was only compared with the solution, and fits. A [better source](crate::ranking) leads.
    InReserve,
    /// It was only compared with the solution, and doesn't fit. It contradicts a [better source](crate::ranking), or has
    /// done so and hasn't fitted since.
    Doubted,
    /// The [ranking](crate::SourceRanking::only) leaves GNSS out, as it always does in a
    /// [local frame](crate::ranking#in-a-local-frame).
    LeftOut,
}

impl fmt::Display for GnssUse {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::InUse => "in use",
            Self::InReserve => "in reserve",
            Self::Doubted => "it doesn't fit the rest of the navigation",
            Self::LeftOut => "the ranking leaves it out",
        })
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
    /// The one of the solutions and of the messages.
    frame: NavigationFrame,
    aids: OutsideAids,
    limits: OutsideLimits,
    memory: Memory,
    standings: Standings,
    motion: MotionCheck,
    gnss: Option<GnssUse>,
}

impl Listener {
    /// One that hasn't heard anything yet, beside an estimator that starts with `solution` in `frame`. With
    /// `uses_sources_at_once`, or in a frame without GNSS, sources don't have to wait until GNSS has been silent for
    /// [`LONGEST_WITHOUT_LEADER`](crate::ranking::LONGEST_WITHOUT_LEADER).
    pub(crate) fn new(
        solution: &NavSolution,
        limits: OutsideLimits,
        frame: NavigationFrame,
        uses_sources_at_once: bool,
    ) -> Self {
        let had_gnss = frame.has_gnss() && !uses_sources_at_once;
        let mut standings = Standings::new(solution.time, had_gnss);
        standings.rank(SourceRanking::default().in_frame(frame));
        Self {
            frame,
            aids: OutsideAids::default(),
            limits,
            memory: Memory::new(solution),
            standings,
            motion: MotionCheck::default(),
            gnss: None,
        }
    }

    pub(crate) const fn aids(&self) -> &OutsideAids {
        &self.aids
    }

    pub(crate) const fn gnss(&self) -> Option<GnssUse> {
        self.gnss
    }

    /// Whose positions lead `now`. That GNSS counts as good at the start is no news before the first fix.
    pub(crate) fn leader(&self, now: Micros) -> Option<PositionSource> {
        let leader = self.standings.leader(now);
        leader.filter(|leader| *leader != PositionSource::Gnss || self.gnss.is_some())
    }

    pub(crate) fn start_from(&mut self, start: Micros, source: PositionSource) {
        self.standings.start_from(start, self.limits.ranked(source));
    }

    pub(crate) fn rank_sources(&mut self, ranking: SourceRanking) {
        self.standings.rank(ranking.in_frame(self.frame));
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

    /// Remembers what the IMU has measured until `end`. `solution` is for that time.
    pub(crate) fn follow_imu(&mut self, end: Micros, sample: &ImuIncrement, solution: &NavSolution) {
        if let Ok(to_ned) = self.frame.ned_to_ecef(&solution.position).map(Rot::inverse) {
            self.motion.follow(end, sample, solution, to_ned);
        }
    }

    /// How far the vehicle has come by the IMU alone, and when that was.
    #[cfg(test)]
    pub(crate) fn imu_way(&self) -> std::string::String {
        self.motion.latest()
    }

    /// Looks at a fix of GNSS that comes `now`, and says whether the estimator should get it.
    pub(crate) fn hear_gnss(
        &mut self,
        now: Micros,
        measured_at: Micros,
        fix: &GnssFix,
        solution: &NavSolution,
    ) -> bool {
        self.is_gnss_in_use(now, measured_at, &position_of(fix), solution)
    }

    /// Looks at a position or a velocity of a further receiver that comes `now`, and gives what the estimator should get.
    fn hear_receiver(&mut self, now: Micros, event: &SensorEvent, solution: &NavSolution) -> Option<SensorEvent> {
        let is_in_use = match &event.sample {
            SensorSample::Position(fix) => self.is_gnss_in_use(now, event.measured_at, fix, solution),
            _ => self.standings.allows(PositionSource::Gnss) && !self.standings.is_held_back(now, PositionSource::Gnss),
        };
        is_in_use.then(|| SensorEvent {
            sample: as_reference(event.sample, true),
            ..*event
        })
    }

    fn is_gnss_in_use(&mut self, now: Micros, measured_at: Micros, fix: &PositionFix, solution: &NavSolution) -> bool {
        let gnss_use = self.judge_gnss(now, measured_at, fix, solution);
        self.gnss = Some(gnss_use);
        gnss_use == GnssUse::InUse
    }

    fn judge_gnss(&mut self, now: Micros, measured_at: Micros, fix: &PositionFix, solution: &NavSolution) -> GnssUse {
        const GNSS: PositionSource = PositionSource::Gnss;
        if !self.standings.allows(GNSS) {
            return GnssUse::LeftOut;
        }
        self.standings.hear(now, GNSS, deviation_along_ground(&fix.covariance));
        if self.standings.is_held_back(now, GNSS) {
            // One that can't be compared, such as one that is too old, says nothing for or against the receiver.
            if let Ok(distance) = self.distance_of_fix(now, measured_at, fix, solution) {
                let is_after_better = self.standings.is_after_leader(now, GNSS);
                self.standings.note_comparison(now, GNSS, distance, is_after_better);
            }
        }
        if self.standings.is_doubted(GNSS) {
            GnssUse::Doubted
        } else if self.standings.is_held_back(now, GNSS) {
            GnssUse::InReserve
        } else {
            GnssUse::InUse
        }
    }

    /// How far a fix of GNSS is from `solution`, as [`Difference::distance`].
    fn distance_of_fix(
        &mut self,
        now: Micros,
        measured_at: Micros,
        fix: &PositionFix,
        solution: &NavSolution,
    ) -> Result<f64, OutsideTrouble> {
        self.memory.follow(solution);
        let event = SensorEvent {
            measured_at,
            available_at: now,
            sample: SensorSample::Position(*fix),
        };
        let moved = self.memory.bring_forward(&event, solution, &self.limits, self.frame)?;
        Ok(Difference::between(&moved.sample, solution, self.frame)?.distance)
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
        if self.limits.is_receiver(source) {
            return Ok(self.hear_receiver(now, event, solution));
        }
        let entry = self.aids.hear(now, source, aid).ok_or(NavError::Invalid {
            what: "outside source: there are too many",
        })?;
        self.memory.follow(solution);
        let ranked = PositionSource::Outside(source);
        if !self.standings.allows(ranked) {
            entry.is_in_reserve = false;
            entry.note(now, Some(OutsideTrouble::LeftOut));
            return Ok(None);
        }
        let usable = entry
            .check_time(now, event.measured_at)
            .and_then(|()| self.memory.bring_forward(event, solution, &self.limits, self.frame));
        let verdict = if usable.is_ok() {
            self.memory
                .compare_motion(&mut self.motion, event, solution, self.frame)
        } else {
            Verdict::Agrees
        };
        match verdict {
            Verdict::Agrees => {}
            Verdict::Cleared => self.standings.believe_again(ranked),
            Verdict::Contradicts | Verdict::Proving => {
                self.standings.doubt(ranked);
                entry.is_in_reserve = true;
                let trouble = (verdict == Verdict::Contradicts).then_some(OutsideTrouble::ContradictsImu);
                entry.note(now, trouble);
                return Ok(None);
            }
        }
        let checked = usable.and_then(|event| {
            if let SensorSample::Position(fix) = &event.sample {
                self.standings
                    .hear(now, ranked, deviation_along_ground(&fix.covariance));
            }
            let is_after_better = self.standings.is_after_leader(now, ranked);
            entry.is_in_reserve = is_after_better || self.standings.is_doubted(ranked);
            if aid == Aid::Velocity && !entry.is_in_reserve {
                return Ok(Some(event));
            }
            let difference = Difference::between(&event.sample, solution, self.frame)?;
            if aid == Aid::Position {
                self.standings
                    .note_comparison(now, ranked, difference.distance, is_after_better);
                entry.is_in_reserve = self.standings.is_held_back(now, ranked);
            }
            if entry.is_in_reserve {
                return difference.check().map(|()| None);
            }
            Ok(Some(SensorEvent {
                sample: as_reference(event.sample, self.standings.may_correct(ranked)),
                ..event
            }))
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
                self.standings.note_judgement(now, PositionSource::Gnss, report.outcome);
                return;
            }
            MeasurementKind::Position(source) => (source, Aid::Position),
            MeasurementKind::Velocity(source) => (source, Aid::Velocity),
            _ => return,
        };
        if aid == Aid::Position {
            let ranked = self.limits.ranked(PositionSource::Outside(source));
            self.standings.note_judgement(now, ranked, report.outcome);
        }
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

/// The larger standard deviation of those to the north and to the east, in metres.
pub(crate) fn deviation_along_ground(covariance: &Covariance<Ned, Position>) -> f64 {
    let [north, east, _] = covariance.standard_deviations::<length::meter>();
    north.max(east)
}

/// The position of a fix of GNSS, only for a comparison: the estimator never gets it as this.
fn position_of(fix: &GnssFix) -> PositionFix {
    PositionFix {
        source: SourceId(0),
        position: fix.position,
        covariance: if fix.has_height {
            fix.position_covariance
        } else {
            without_height(&fix.position_covariance)
        },
        lever_arm: Vec3::zeros(),
        is_reference: false,
    }
}

/// The covariance of a fix of GNSS whose height is only a stand-in: so uncertain that it says nothing in a comparison.
fn without_height(covariance: &Covariance<Ned, Position>) -> Covariance<Ned, Position> {
    let mut matrix = *covariance.si();
    matrix.fill_row(2, 0.0);
    matrix.fill_column(2, 0.0);
    // 1000 km, which is far more than any stand-in is off.
    matrix.m33 = 1e12;
    Covariance::from_si(matrix)
}

/// The square of a difference over its `uncertainty`. Without a height, only the first two numbers of both count. `None` if the
/// uncertainty can't be one.
fn squared_distance(difference: &Vector3<f64>, uncertainty: &Matrix3<f64>, has_height: bool) -> Option<f64> {
    if has_height {
        let factors = uncertainty.cholesky()?;
        return Some(difference.dot(&factors.solve(difference)));
    }
    let along_ground = difference.xy();
    let factors = uncertainty.fixed_view::<2, 2>(0, 0).into_owned().cholesky()?;
    Some(along_ground.dot(&factors.solve(&along_ground)))
}

/// Whether a message from outside has all three numbers.
fn has_height(sample: &SensorSample) -> bool {
    !matches!(sample, SensorSample::Position(fix) if !fix.has_height())
}

/// A position with or without the right to correct an estimator that disagrees. Anything else stays as it is.
const fn as_reference(sample: SensorSample, is_reference: bool) -> SensorSample {
    match sample {
        SensorSample::Position(fix) => SensorSample::Position(PositionFix { is_reference, ..fix }),
        other => other,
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

/// A position from outside with a deviation that can be believed. Anything else stays as it is, and so does a covariance
/// that can't be one, so that whoever gets it can refuse it.
pub(crate) fn as_believed(sample: SensorSample, limits: &OutsideLimits) -> SensorSample {
    match sample {
        SensorSample::Position(fix) if check_covariance(&sample).is_ok() => SensorSample::Position(PositionFix {
            covariance: at_least(fix.covariance, limits.position.get::<length::meter>()),
            ..fix
        }),
        other => other,
    }
}

/// Refuses a covariance that can't be one. This comes first, because what is added to it on the way could hide that.
fn check_covariance(sample: &SensorSample) -> Result<(), OutsideTrouble> {
    let covariance = match sample {
        SensorSample::Position(fix) => *fix.covariance.si(),
        SensorSample::Velocity(fix) => *fix.covariance.si(),
        _ => return Ok(()),
    };
    if squared_distance(&Vector3::zeros(), &covariance, has_height(sample)).is_some() {
        return Ok(());
    }
    Err(OutsideTrouble::Refused(NavError::Invalid {
        what: "covariance of an outside message",
    }))
}

/// How far a message from outside is from a solution for the same time.
#[derive(Debug, Clone, Copy)]
struct Difference {
    /// The square of the difference over the uncertainty of both. An estimator's gate judges by the same number.
    distance: f64,
}

impl Difference {
    /// Both are in `frame`.
    fn between(sample: &SensorSample, solution: &NavSolution, frame: NavigationFrame) -> Result<Self, OutsideTrouble> {
        let to_ned = frame.ned_to_ecef(&solution.position).map(Rot::inverse);
        let to_ned = to_ned.map_err(OutsideTrouble::Refused)?;
        let (vector, uncertainty, known) = match sample {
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
        // An estimator on a plane takes its height for given, and doesn't look at that of a measurement. An `Estimator` can't be asked
        // whether it does. But it states a variance of exactly zero for a height that it takes for given, as `strapdown::health`
        // says, and one that estimates its height never does.
        let is_on_a_plane = frame == NavigationFrame::Local && known.m33 == 0.0;
        let has_height = has_height(sample) && !is_on_a_plane;
        let distance = squared_distance(&vector, &(uncertainty + known), has_height);
        let distance = distance.ok_or(OutsideTrouble::Rejected)?;
        if !distance.is_finite() {
            return Err(OutsideTrouble::Refused(NavError::NonFinite {
                what: "outside message",
            }));
        }
        Ok(Self { distance })
    }

    fn check(self) -> Result<(), OutsideTrouble> {
        if self.distance > LARGEST_DISTANCE {
            return Err(OutsideTrouble::Rejected);
        }
        Ok(())
    }
}

impl Memory {
    /// The same message as if it had been measured at the time of `solution`, unless it is for that time or a later one
    /// already. Either way, its deviation is one that can be believed.
    fn bring_forward(
        &self,
        event: &SensorEvent,
        solution: &NavSolution,
        limits: &OutsideLimits,
        frame: NavigationFrame,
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
                let fix = late.map_or(Ok(fix), |(_, then)| self.move_velocity(fix, &then, solution, frame));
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
            available_at: event.available_at.max(measured_at),
            sample,
        })
    }

    /// Whether the source of `event` moves as the IMU says. The memory has to reach until `solution`.
    fn compare_motion(
        &self,
        motion: &mut MotionCheck,
        event: &SensorEvent,
        solution: &NavSolution,
        frame: NavigationFrame,
    ) -> Verdict {
        let fix = match &event.sample {
            SensorSample::Position(fix) => fix,
            SensorSample::Velocity(fix) => return motion.last_verdict(fix.source),
            _ => return Verdict::Agrees,
        };
        let to_ned = frame.ned_to_ecef(&solution.position).map(Rot::inverse);
        let Some((then, to_ned)) = self.at(event.measured_at).zip(to_ned.ok()) else {
            return Verdict::Agrees;
        };
        let place = fix.position - Rot::from_raw(then.attitude) * fix.lever_arm;
        motion.hear(fix.source, event.measured_at, place, solution, to_ned)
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
    fn move_velocity(
        &self,
        fix: VelocityFix,
        then: &Moment,
        solution: &NavSolution,
        frame: NavigationFrame,
    ) -> Result<VelocityFix, NavError> {
        let to_ned = frame.ned_to_ecef(&solution.position)?.inverse();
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
    use strapdown::{Body, FixVelocity, Geodetic, LatitudeLongitude, RollPitchHeading};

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
                is_reference: false,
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
        let mut listener = Listener::new(
            &solution(0.0),
            OutsideLimits::default(),
            NavigationFrame::Geodetic,
            false,
        );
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

    /// Whoever calls the step every 10 ms brings some messages a little after they came, and other sensors are newer by then. An
    /// estimator refuses what is available before it was measured.
    #[test]
    fn a_message_that_waited_for_the_step_is_available_when_it_is_measured_for() {
        let mut listener = listener();
        let mut late = position(&solution(4.9), 3.0);
        late.available_at = Micros(4_995_000);
        let now = solution(5.0);
        let moved_on = listener.hear(now.time, &late, &now).unwrap().unwrap();
        assert_eq!((moved_on.measured_at, moved_on.available_at), (now.time, now.time));
        // One that comes in time stays as it is.
        let mut fresh = position(&now, 3.0);
        fresh.available_at = Micros(5_100_000);
        let kept = listener.hear(fresh.available_at, &fresh, &now).unwrap().unwrap();
        assert_eq!((kept.measured_at, kept.available_at), (now.time, fresh.available_at));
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
        let mut listener = Listener::new(
            &solution(0.0),
            OutsideLimits::default(),
            NavigationFrame::Geodetic,
            false,
        );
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
        let now = solution(5.0);
        let fix = GnssFix {
            position: now.position,
            position_covariance: Covariance::from_standard_deviations::<length::meter>([deviation; 3]),
            has_height: true,
            velocity: FixVelocity::None,
        };
        assert!(listener.hear_gnss(now.time, now.time, &fix, &now));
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
            assert_eq!(aid.to_string(), "the position of source 4: in reserve");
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

    /// A fix that is too old can't be compared, so it is no reason to doubt GNSS. One that is far off is.
    #[test]
    fn a_fix_that_cannot_be_compared_does_not_make_gnss_doubted() {
        let mut listener = listener();
        let ranking = SourceRanking::new(&[PositionSource::Outside(SOURCE), PositionSource::Gnss]).unwrap();
        listener.rank_sources(ranking);
        assert!(hear(&mut listener, &position(&solution(5.0), 1.0)).is_some());
        listener.note_report(
            Micros(5_000_000),
            &report(MeasurementKind::Position(SOURCE), Outcome::Accepted),
        );
        let now = solution(5.0);
        let far_off = GnssFix {
            position: solution(105.0).position,
            position_covariance: Covariance::from_standard_deviations::<length::meter>([3.0; 3]),
            has_height: true,
            velocity: FixVelocity::None,
        };
        for (measured_at, expected) in [(3.9, GnssUse::InReserve), (5.0, GnssUse::Doubted)] {
            let measured_at = Micros::from_seconds(measured_at).unwrap();
            assert!(!listener.hear_gnss(now.time, measured_at, &far_off, &now));
            assert_eq!(listener.gnss(), Some(expected));
        }
    }

    /// One with two further receivers, whose numbers are 1 and 2.
    fn listener_with_receivers() -> Listener {
        let mut listener = listener();
        listener.limits.more_receivers = 2;
        listener
    }

    /// How good the positions of a receiver with corrections are, in metres. Nobody else is believed to be that good.
    const RTK: f64 = 0.02;

    fn of_receiver(number: u8, solution: &NavSolution) -> [SensorEvent; 2] {
        let mut position = position(solution, RTK);
        if let SensorSample::Position(fix) = &mut position.sample {
            fix.source = SourceId(number);
        }
        let velocity = VelocityFix {
            source: SourceId(number),
            velocity: Vec3::north_east_down::<velocity::meter_per_second>(10.0, 0.0, 0.0),
            covariance: Covariance::from_standard_deviations::<velocity::meter_per_second>([0.01; 3]),
            lever_arm: Vec3::zeros(),
        };
        [position, event(solution.time, SensorSample::Velocity(velocity))]
    }

    /// They are as good as they say, and a reference as the first one is. No message from outside is.
    #[test]
    fn a_further_receiver_is_believed_as_the_first_is() {
        let mut listener = listener_with_receivers();
        for number in [1, 2] {
            let [position, velocity] = of_receiver(number, &solution(5.0));
            let fix = heard_position(&mut listener, &position);
            let SensorSample::Position(sent) = position.sample else {
                panic!("{position:?}");
            };
            assert_eq!(
                fix,
                PositionFix {
                    is_reference: true,
                    ..sent
                }
            );
            assert_eq!(hear(&mut listener, &velocity), Some(velocity.sample));
        }
        assert_eq!(listener.gnss(), Some(GnssUse::InUse));
        assert_eq!(listener.aids().iter().count(), 0);
        let [other, _] = of_receiver(3, &solution(5.0));
        assert_ne!(
            heard_position(&mut listener, &other).covariance,
            Covariance::from_standard_deviations::<length::meter>([RTK; 3])
        );
        assert_eq!(listener.aids().iter().count(), 1);
    }

    /// Without the first one, GNSS leads by what the estimator makes of the others.
    #[test]
    fn a_further_receiver_keeps_gnss_in_the_lead() {
        let mut listener = listener_with_receivers();
        let now = solution(5.0);
        let accepted = report(MeasurementKind::Position(SourceId(2)), Outcome::Accepted);
        assert!(hear(&mut listener, &of_receiver(2, &now)[0]).is_some());
        listener.note_report(now.time, &accepted);
        assert_eq!(listener.leader(now.time), Some(PositionSource::Gnss));
    }

    #[test]
    fn a_further_receiver_is_in_reserve_and_left_out_with_gnss() {
        let now = solution(5.0);
        let first = SourceRanking::new(&[PositionSource::Outside(SOURCE), PositionSource::Gnss]).unwrap();
        let only = SourceRanking::only(&[PositionSource::Outside(SOURCE)]).unwrap();
        for (ranking, expected) in [(first, GnssUse::InReserve), (only, GnssUse::LeftOut)] {
            let mut listener = listener_with_receivers();
            listener.rank_sources(ranking);
            assert!(hear(&mut listener, &position(&now, 1.0)).is_some());
            let accepted = report(MeasurementKind::Position(SOURCE), Outcome::Accepted);
            listener.note_report(now.time, &accepted);
            for event in of_receiver(1, &now) {
                assert_eq!(hear(&mut listener, &event), None);
            }
            assert_eq!(listener.gnss(), Some(expected));
        }
    }

    #[test]
    fn a_start_from_a_further_receiver_is_one_from_gnss() {
        let mut listener = listener_with_receivers();
        listener.start_from(Micros(5_000_000), PositionSource::Outside(SourceId(1)));
        listener.start_from(Micros(5_000_000), PositionSource::Outside(SourceId(2)));
        assert_eq!(listener.standings.leader(Micros(5_000_000)), Some(PositionSource::Gnss));
    }

    /// Its height says nothing, however wrong it is. Its place still counts.
    #[test]
    fn a_fix_without_a_height_is_compared_by_its_place() {
        let now = solution(5.0);
        let up = Geodetic::from_ecef(&now.position).unwrap().ned_to_ecef()
            * Vec3::north_east_down::<length::meter>(0.0, 0.0, -1_000.0);
        let fix = |position, has_height| GnssFix {
            position,
            position_covariance: Covariance::from_standard_deviations::<length::meter>([3.0; 3]),
            has_height,
            velocity: FixVelocity::None,
        };
        let mut listener = listener();
        let mut distance = |fix| {
            listener
                .distance_of_fix(now.time, now.time, &position_of(&fix), &now)
                .unwrap()
        };
        assert!(distance(fix(now.position + up, true)) > LARGEST_DISTANCE);
        assert!(distance(fix(now.position + up, false)) < 0.1);
        assert!(distance(fix(solution(105.0).position + up, false)) > LARGEST_DISTANCE);
    }

    /// A lidar that scans level says nothing about the height. The vehicle has climbed to 1000 m meanwhile.
    fn flat_position(at: &NavSolution, deviation: f64) -> SensorEvent {
        let mut event = position(at, deviation);
        if let SensorSample::Position(fix) = &mut event.sample {
            fix.position = fix.position + Vec3::from_si(Vector3::z() * 1_000.0);
            fix.covariance =
                Covariance::from_standard_deviations::<length::meter>([deviation, deviation, f64::INFINITY]);
        }
        event
    }

    #[test]
    fn a_position_without_a_height_is_judged_by_its_place() {
        let mut listener = listener_in_a_room();
        let now = in_a_room(5.0);
        // It is also moved on, and nobody believes that it is perfect.
        let SensorSample::Position(fix) = (listener.hear(now.time, &flat_position(&in_a_room(4.5), 1e-3), &now))
            .unwrap()
            .unwrap()
            .sample
        else {
            panic!("another sample came back");
        };
        assert!(!fix.has_height());
        assert!(
            (fix.position - now.position).si().xy().norm() < 1e-9,
            "{:?}",
            fix.position
        );
        // 2 m/s for half a second.
        let [north, east, _] = fix.covariance.standard_deviations::<length::meter>();
        assert!(
            (north - 1.0).abs() < 1e-3 && (east - 1.0).abs() < 1e-3,
            "{north} {east}"
        );

        // 20 m off, and both together are good to 1.4 m.
        let mut listener = listener_in_a_room();
        let mut wrong = flat_position(&in_a_room(3.0), 1.0);
        wrong.measured_at = Micros(4_900_000);
        assert_eq!(listener.hear(now.time, &wrong, &now), Ok(None));
        assert_eq!(trouble(&listener), Some(OutsideTrouble::Rejected));
    }

    /// A boat lies deeper than the plane of its navigation, and goes up and down with the waves. That is no reason to doubt motion
    /// capture.
    #[test]
    fn a_vehicle_on_a_plane_is_only_compared_along_it() {
        let mut now = in_a_room(5.0);
        let mut covariance = *now.position_covariance.si();
        covariance.m33 = 0.0;
        now.position_covariance = Covariance::from_si(covariance);
        let heard = |frame, north: f64| {
            let mut listener = Listener::new(&now, OutsideLimits::default(), frame, false);
            let mut fix = position(&now, 1e-3);
            if let SensorSample::Position(fix) = &mut fix.sample {
                fix.position = fix.position + Vec3::from_si(Vector3::new(north, 0.0, 5.0));
            }
            listener.hear(now.time, &fix, &now).unwrap().is_some()
        };
        assert!(heard(NavigationFrame::Local, 0.0));
        assert!(!heard(NavigationFrame::Local, 20.0));
        // It isn't on a plane if it isn't sure of its height.
        now.position_covariance = Covariance::from_standard_deviations::<length::meter>([1.0, 1.0, 0.1]);
        let mut listener = Listener::new(&now, OutsideLimits::default(), NavigationFrame::Local, false);
        let mut fix = position(&now, 1e-3);
        if let SensorSample::Position(fix) = &mut fix.sample {
            fix.position = fix.position + Vec3::from_si(Vector3::z() * 5.0);
        }
        assert_eq!(listener.hear(now.time, &fix, &now), Ok(None));
    }

    #[test]
    fn a_position_without_a_height_needs_a_covariance_along_the_ground() {
        let now = in_a_room(5.0);
        let mut impossible = flat_position(&now, 1.0);
        if let SensorSample::Position(fix) = &mut impossible.sample {
            let mut covariance = *fix.covariance.si();
            covariance.m11 = -1.0;
            fix.covariance = Covariance::from_si(covariance);
        }
        let mut listener = listener_in_a_room();
        assert_eq!(listener.hear(now.time, &impossible, &now), Ok(None));
        let found = trouble(&listener);
        assert!(
            matches!(found, Some(OutsideTrouble::Refused(NavError::Invalid { .. }))),
            "{found:?}"
        );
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

    /// The same vehicle as that of [`solution`], in a room. It starts at a place that somebody has assigned, 3 m north and 4 m
    /// west of the corner.
    fn in_a_room(seconds: f64) -> NavSolution {
        let heading = Angle::new::<angle::degree>(90.0 * seconds);
        let attitude = RollPitchHeading {
            heading,
            ..RollPitchHeading::default()
        };
        NavSolution {
            position: Vec3::from_si(Vector3::new(3.0 + 10.0 * seconds, -4.0, 0.0)),
            velocity: Vec3::from_si(Vector3::new(10.0, 0.0, 0.0)),
            attitude: Rot::from_raw(*Rot::<Body, Ned>::from_roll_pitch_heading(attitude).raw()),
            ..solution(seconds)
        }
    }

    fn listener_in_a_room() -> Listener {
        let mut listener = Listener::new(&in_a_room(0.0), OutsideLimits::default(), NavigationFrame::Local, false);
        for step in 1..=1_250 {
            let solution = in_a_room(f64::from(step) * 0.004);
            listener.go_on(solution.time, &solution);
        }
        listener
    }

    #[test]
    fn late_messages_are_moved_on_in_a_local_frame_too() {
        let mut listener = listener_in_a_room();
        let now = in_a_room(5.0);
        let mut heard = |sample| {
            let late = event(Micros(4_500_000), sample);
            listener.hear(now.time, &late, &now).unwrap().unwrap().sample
        };
        let SensorSample::Position(fix) = heard(position(&in_a_room(4.5), 1.0).sample) else {
            panic!("another sample came back");
        };
        assert!((fix.position - now.position).si().norm() < 1e-9, "{:?}", fix.position);
        let velocity = VelocityFix {
            source: SOURCE,
            velocity: Vec3::north_east_down::<velocity::meter_per_second>(9.0, 1.0, 0.0),
            covariance: Covariance::from_standard_deviations::<velocity::meter_per_second>([0.3; 3]),
            lever_arm: Vec3::zeros(),
        };
        let SensorSample::Velocity(fix) = heard(SensorSample::Velocity(velocity)) else {
            panic!("another sample came back");
        };
        assert!((fix.velocity - velocity.velocity).si().norm() < 1e-9);
    }

    /// Nobody waits for GNSS there, and no source counts as good because the vehicle started somewhere.
    #[test]
    fn in_a_local_frame_the_first_source_that_fits_leads() {
        let kind = MeasurementKind::Position(SOURCE);
        let now = in_a_room(5.0);
        let mut listener = listener_in_a_room();
        assert_eq!(listener.leader(now.time), None);
        // 20 m off, and both together are good to 1.4 m.
        let mut wrong = position(&in_a_room(3.0), 1.0);
        wrong.measured_at = Micros(4_900_000);
        assert_eq!(listener.hear(now.time, &wrong, &now), Ok(None));
        assert_eq!(trouble(&listener), Some(OutsideTrouble::Rejected));
        assert!(listener.hear(now.time, &position(&now, 1.0), &now).unwrap().is_some());
        listener.note_report(now.time, &report(kind, Outcome::Accepted));
        assert_eq!(listener.leader(now.time), Some(PositionSource::Outside(SOURCE)));
    }

    #[test]
    fn in_a_local_frame_no_ranking_brings_gnss_back() {
        let now = in_a_room(5.0);
        let fix = GnssFix {
            position: now.position,
            position_covariance: Covariance::from_standard_deviations::<length::meter>([3.0; 3]),
            has_height: true,
            velocity: FixVelocity::None,
        };
        let gnss_first = SourceRanking::new(&[PositionSource::Gnss, PositionSource::Outside(SOURCE)]).unwrap();
        for ranking in [SourceRanking::default(), gnss_first] {
            let mut listener = listener_in_a_room();
            listener.rank_sources(ranking);
            assert!(!listener.hear_gnss(now.time, now.time, &fix, &now));
            assert_eq!(listener.gnss(), Some(GnssUse::LeftOut));
            assert_eq!(listener.leader(now.time), None);
        }
    }
}

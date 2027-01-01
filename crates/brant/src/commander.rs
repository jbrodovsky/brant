//! The part that decides: when a vehicle may start, what it does next, and when it is down.
//!
//! A [`Commander`] is all that a program needs for whole flights. It is given sensor events with every IMU sample, like
//! an [`Autopilot`](crate::Autopilot), and a [`Request`] now and then.
//!
//! # The layers
//!
//! Each one knows only the one below it:
//!
//! ```text
//! Request       arm, disarm, hold, continue, return, land
//!    |          mode: what the vehicle says to that, as one table
//! Mode          take-off, mission, hold, return, land, descend
//!    |          route: which manoeuvre comes after which
//! Manoeuvre     wait, take off, line, loiter, climb, land, descend
//!    |          the vehicle: how to fly that from where it is, and whether it is over
//! Instruction   follow a leg, hold a command, set the actuators
//!    |          the autopilot
//! Actuators
//! ```
//!
//! The modules [`mode`](crate::mode), [`route`](crate::route) and [`manoeuvre`](crate::manoeuvre) have the details.
//!
//! # Disarmed
//!
//! The actuators are off. The events go to an [`Alignment`], which finds out where the vehicle is and how it stands. On a
//! vehicle with several IMUs, that is a [`RedundantAlignment`](strapdown::RedundantAlignment). It gives a start to the
//! estimator of each, and none as long as an IMU is silent or contradicts the others.
//! In a frame that is nowhere on the Earth, it is a [`LocalAlignment`](crate::LocalAlignment): the module
//! [`local_alignment`](crate::local_alignment) compares the two.
//! There is no estimator yet: one that stands for long grows sure of what nothing has measured. With every step,
//! [`Disarmed::ready`] says all that still keeps the vehicle from being armed.
//!
//! **A vehicle that doesn't stand** needs an alignment that can do without rest: a [`SelfAlignment`](strapdown::SelfAlignment) finds
//! the start from GNSS and the IMU once the vehicle has sped up or turned, and needs no magnetometer for that. Somebody has to move
//! the vehicle, since a disarmed one doesn't move itself. Call [`Commander::check_every`] with a second then.
//!
//! The position comes from GNSS or from [outside](crate::outside), whichever is the best source in the
//! [ranking](crate::ranking). A vehicle without GNSS needs one that also knows the height.
//!
//! # Without GNSS on the Earth
//!
//! No sensor is needed besides an IMU, only a state that is certain enough. A vehicle that nothing shows its place can be
//! [told](strapdown::PositionOrigin::Stated) it, and also its [heading](strapdown::HeadingOrigin::Stated). Then
//! [`Disarmed::starts_from`] is `None`, and no measurement of the position can be missing. What counts is how uncertain the
//! navigation is, against the [`health_limits`](CommanderConfig::health_limits) before the take-off and the
//! [`lost_limits`](CommanderConfig::lost_limits) in flight.
//!
//! - **If a source is heard before the vehicle is armed, that one shows the start.** From then on the vehicle waits for it if it is
//!   silent.
//! - **A heading that is too uncertain keeps it on the ground** ([`Obstacle::HeadingTooUncertain`]), unless the `health_limits` allow it.
//!   If they do, a vehicle whose heading is unknown sets out all the same, **in any direction**. With GNSS it usually finds its heading
//!   once it moves, but it can be tens of metres off its way until then.
//! - After a flight, the next one starts where that one ended, as uncertain as the estimator was.
//!
//! # In a local frame
//!
//! With [`NavigationFrame::Local`] as its [`frame`](CommanderConfig::frame), a vehicle needs no place on the Earth, from arming to
//! landing:
//!
//! - **It starts** from a [`LocalAlignment`](crate::LocalAlignment), at a pose that you assign or where a source sees it. An
//!   assigned pose has no source, so [`Disarmed::starts_from`] is `None`.
//! - **The places of the mission** count from where it is armed, as on the Earth, but along the axes of the frame: "north" is its
//!   first axis. The [`Fences`] are [local](Fences::local), and count from the origin of the frame.
//! - **GNSS is left out**, whatever the [ranking](crate::ranking) says.
//! - **The next flight starts where the last one ended**, as far as nothing measures the pose, and as uncertain as the estimator
//!   was. If that had no solution any more, the vehicle can't be armed again ([`Obstacle::StartUnknown`]). To assign another
//!   pose, make a new commander.
//!
//! **A robot or a boat with an assigned pose can go by its wheels or its log alone.** Nothing has measured that pose, so no
//! measurement can be missing. The [`silence`](HealthLimits::silence) and the
//! [`attitude_silence`](HealthLimits::attitude_silence) of the [`health_limits`](CommanderConfig::health_limits) only count while
//! it hears a source, so it can pass a tag and go on by its wheels. The limits on the uncertainty count all the time.
//!
//! - **Set the [`lost_limits`](CommanderConfig::lost_limits), which decide when it stops.** Those of
//!   [`lost_limits()`](crate::lost_limits) are for aircraft: a robot in a room would drive on until its position is uncertain by
//!   50 m. A vehicle goes on for the time [`lasting`](crate::LostLimits::lasting) after that.
//! - If all that a source says is rejected, the position is [doubted](Armed::doubts) after the `silence`. If the
//!   source comes and goes, so does the doubt. **That stops nothing.** The vehicle may have been somewhere else than you said, so look at the doubts and at
//!   [`Status::outside`](crate::Status::outside).
//! - A vehicle that started from a source is doubted whenever the source is silent for too long. If a robot starts at a tag
//!   and sees the next one much later, make both times as long as its wheels are good enough.
//!
//! **A multirotor should have something that sees it,** as every vehicle that [can lose height](Manoeuvres::can_lose_height).
//! A [`LocalNavigator`](strapdown::LocalNavigator) goes by its IMU, which loses the position within seconds:
//!
//! - It doesn't take off before a source has shown its position and something has shown its height, also from an assigned
//!   pose. After [`LASTING_DOUBT`](crate::LASTING_DOUBT) without that, it gives up. If it has no such source, allow that with
//!   [`Commander::go_without_sources`]. Then only the limits on the uncertainty count, and with an IMU alone it comes down
//!   after a few seconds.
//! - A position [without a height](strapdown::PositionFix::has_height), as from a lidar that scans level, needs a range finder
//!   or a barometer beside it. Motion capture and tags show the height themselves.
//! - **Heights count from the start, and a barometer only shows how they change.** Its first reading after the vehicle was armed
//!   counts as the height of the start, whatever the pressure is. What the weather changes from then on looks like a climb: some
//!   20 cm in a minute are usual. With a barometer alone, a simulated x500 lost its height after two and a half minutes.
//! - **A range finder needs a level floor, and a barometer beside it.** It takes the floor to be where the
//!   [`LocalConfig`](strapdown::LocalConfig::floor) has it. Over a table, the navigation first rejects its readings, and then takes the
//!   table for the floor: the vehicle climbs, and often no failsafe notices. Over a table 12 m long and 0.7 m high, a simulated x500 with
//!   a range finder alone was up to 1.4 m too high, and 15 cm with a barometer too. **That is no upper limit:** the descent of a
//!   failsafe goes by the same navigation, and after such a table a few simulated vehicles climbed on and on. So never fly by a
//!   range finder alone where the floor isn't level. Where there is furniture or are stairs, set
//!   `floor` to `None` and use another source of the height. The range finder then only finds the ground for the landing.
//! - The point that is navigated is above the floor while the vehicle stands. If the origin of the frame is where that point
//!   starts, the floor is lower than the origin by as much: -0.22 m for an x500.
//! - Use [`indoor_lost_limits`](crate::indoor_lost_limits) and [`indoor_health_limits`](crate::indoor_health_limits), and a
//!   [`return_height`](CommanderConfig::return_height) below the ceiling. [What happens when a sensor is
//!   lost](crate::failsafe#in-a-room-or-a-harbour) depends on them.
//!
//! All parts have to be for the same frame. What doesn't fit is refused:
//!
//! | What is in the other frame | What says so |
//! |---|---|
//! | The fences | [`Obstacle::FencesInOtherFrame`] |
//! | The start: more than 100 km from the origin of a local frame, or less than that from the centre of the Earth | [`Obstacle::StartInOtherFrame`] |
//! | The estimator, which begins more than 1 km from the start | a [`Setting`](ControlFault::Setting) when it is armed |
//!
//! So the coordinates of a national grid or of UTM need [an origin of their own](crate::navigation_frame). An estimator on
//! another local plane that is less than 1 km off isn't noticed.
//!
//! # Armed
//!
//! [`Request::Arm`] makes an estimator from what the alignment has found, and puts the autopilot around it. Then the
//! mission begins by itself:
//!
//! 1. The vehicle waits with its motors idle until the position and all else that a take-off needs can be trusted. With
//!    a fix every second, that takes 2 to 3 s.
//! 2. It flies one manoeuvre after the other.
//! 3. When it has landed, it disarms, and begins to align again.
//!
//! **As long as it hasn't left the ground, it can give up.** If something that a take-off needs has been doubted for
//! [`LASTING_DOUBT`](crate::LASTING_DOUBT), it disarms, and [`Disarmed::gave_up`] says why. That also holds for an
//! aircraft that stands on its launcher, ready for its launch.
//!
//! **If you launch an aircraft, look at its [`Armed`] first:** at the [`stage`](Armed::stage), which has to have come
//! to [`Manoeuvre::TakeOff`](crate::Manoeuvre::TakeOff), and at the [`doubts`](Armed::doubts), of which there should be
//! none. While it still waits, or once it has given up, its motor doesn't start.
//!
//! In each step, the commander decides first what to do, from what was known after the last step, and then the
//! autopilot does it. So a decision is one IMU sample old.
//!
//! In the air, the commander reports what can't be trusted ([`Armed::doubts`]) and which parts fail
//! ([`Armed::autopilot`]). Most of that changes nothing. When it gets serious, the vehicle returns, comes down or
//! switches its motors off, and [`Armed::failsafe`] says why. The module [`failsafe`](crate::failsafe) has the table.
//!
//! # When another program finds the way
//!
//! A [`Mission`] has all its places before the vehicle is armed. A robot that finds its way through rooms by a lidar can't know
//! them. Such a program steers the vehicle while it [holds](crate::Mode::Hold), with [`Commander::steer`]. If the program hangs,
//! the vehicle holds where it is.
//!
//! **Call the step from a clock, and not only when a sample comes.** Without a call, nobody notices that the IMU is
//! silent, and an x500 turns over within a tenth of a second.

use core::fmt;

use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length;
use strapdown::{
    Aligner, Alignment, Ecef, Estimator, ExcessNoise, HealthLimits, ImuId, MeasurementReport, Micros, NavError,
    Position, SensorEvent, SensorSample, StartState, Vec3,
};

use crate::fences::FencesFromStart;
use crate::flight::{End, Flight, Origin, Parts};
use crate::loops::each_loop_of;
use crate::mode::{Activity, Decision, answer, check_steerable};
use crate::outside::as_believed;
use crate::stages::Route;
use crate::start_source::{StartSources, source_of};
use crate::{
    Armed, ControlFault, ControlLoop, CourseLaw, Doubts, Failure, Fences, FromPath, LostLimits, Manoeuvres, Mission,
    MotionLaw, NavigationFrame, NotReady, Obstacle, OutsideLimits, PathFollower, PositionSource, Refusal, Request,
    SourceRanking, StickInput, arming,
};

/// How far a vehicle may be from where its fences were checked, in metres, until that is done again before it is armed.
const BESIDE: f64 = 1.0;
/// The share of the heading's limit that a vehicle has to come below if it [waits for that](Commander::wait_for_heading).
const WAITED_FOR: f64 = 0.9;

/// The settings of a [`Commander`]. `A` is what the vehicle's actuators are set to.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CommanderConfig<A> {
    /// Which frame the vehicle navigates in. The alignment, the estimator that is made from its start, and the [`Fences`] have to
    /// be for the same one. **[Below](self#in-a-local-frame) is what is refused if they aren't.**
    pub frame: NavigationFrame,
    /// What the actuators are set to while the vehicle is disarmed.
    pub actuators_off: A,
    /// The one of the autopilot: [`AutopilotConfig::samples_per_command`](crate::AutopilotConfig::samples_per_command).
    pub samples_per_command: u32,
    /// From when on the navigation isn't trusted, so that the vehicle doesn't take off. The default of [`HealthLimits`] is for GNSS,
    /// and [`indoor_health_limits`](crate::indoor_health_limits) are for a multirotor in a room.
    pub health_limits: HealthLimits,
    /// From when on it is lost, and the vehicle comes down. In between, it flies on. [`lost_limits`](crate::lost_limits) are for
    /// aircraft outdoors, [`indoor_lost_limits`](crate::indoor_lost_limits) for a multirotor in a room, and
    /// [`otter::harbour_lost`](crate::otter::harbour_lost) for a boat in a harbour.
    pub lost_limits: LostLimits,
    /// How high above the start a [return](crate::Mode::Return) is flown at least.
    pub return_height: Length,
    /// How exact a source [from outside](crate::outside) can be at best, for the start and in flight. The default is right
    /// outdoors. With motion capture, it can be much less: see
    /// [`AutopilotConfig::outside`](crate::AutopilotConfig::outside).
    pub outside: OutsideLimits,
}

/// What [`Commander::step`] gives.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CommanderOutput<A> {
    /// What the actuators should do until the next step.
    pub actuators: A,
    /// What the vehicle is doing.
    pub status: CommanderStatus,
}

/// What a vehicle is doing. This is all that someone at a screen, or a log, needs to know.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CommanderStatus {
    /// It is disarmed.
    Disarmed(Disarmed),
    /// It is armed.
    Armed(Armed),
}

/// How a disarmed vehicle is getting on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Disarmed {
    /// Whether it can be armed now, or all that keeps it from that.
    pub ready: Result<(), NotReady>,
    /// The source of positions that it would start from now. If none is heard, that is the first one of the
    /// [ranking](crate::ranking). `None` if it starts at a place that somebody has
    /// [stated](strapdown::PositionOrigin::Stated), or in a local frame [assigned](crate::LocalAlignmentConfig::position_from).
    pub starts_from: Option<PositionSource>,
    /// The first event of this step that the alignment refused. After an IMU sample that it refuses, it starts over.
    pub event: Option<NavError>,
    /// If an IMU is noisier than stated, which one and by how much. Of several, it is the noisiest. **Warn whoever flies the
    /// vehicle.** It is only allowed if the [`Aligner`] allows
    /// [more noise](strapdown::AlignmentConfig::most_noise). Then its start has to carry the noise, or the estimator never learns
    /// of it: use a [`MeasuredAlignment`](crate::MeasuredAlignment), and not an [`Alignment`] alone.
    pub noisy_imu: Option<NoisyImu>,
    /// If the vehicle gave up its last take-off, what it couldn't trust. This stays until it is armed again.
    pub gave_up: Option<Doubts>,
    /// If the last flight ended because a part failed, how that was. **The vehicle may have been in the air.** This stays
    /// until it is armed again.
    pub failed: Option<Failure>,
}

/// An IMU that is noisier than stated, though not by more than is allowed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NoisyImu {
    /// Which one.
    pub imu: ImuId,
    /// How many times the stated noise it has.
    pub excess: ExcessNoise,
}

impl From<(ImuId, ExcessNoise)> for NoisyImu {
    fn from((imu, excess): (ImuId, ExcessNoise)) -> Self {
        Self { imu, excess }
    }
}

impl fmt::Display for NoisyImu {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Self { imu, excess } = self;
        write!(f, "IMU {} is noisier than stated: the noise of {excess}", imu.0)
    }
}

/// What follows from the fences for a vehicle that is armed at `start`.
#[derive(Debug, Clone, Copy)]
struct FenceCheck {
    start: Vec3<Ecef, Position>,
    fences: FencesFromStart,
    /// The first part of the mission that leads across one.
    crossed: Option<Obstacle>,
}

/// Commands a vehicle through whole flights, from disarmed to disarmed. The [module](self) says how.
///
/// `E`, `L`, `A` and `V` are the parts of an [`Autopilot`](crate::Autopilot), and `F` makes the estimator for each
/// flight. `G` finds the start: an [`Alignment`], a [`RedundantAlignment`](strapdown::RedundantAlignment) for several IMUs, a
/// [`SelfAlignment`](strapdown::SelfAlignment) for a vehicle that may move, or a [`LocalAlignment`](crate::LocalAlignment).
pub struct Commander<E, L, A, V: Manoeuvres, F, G = Alignment> {
    alignment: G,
    make_estimator: F,
    /// As good as new. Each flight gets a copy.
    parts: Parts<L, A, V>,
    config: CommanderConfig<V::Actuators>,
    mission: Option<Mission>,
    fences: Fences,
    /// What follows from the fences and the mission at the place where the vehicle would be armed now, or was armed.
    /// `None` until that is known.
    fence_check: Option<FenceCheck>,
    ranking: SourceRanking,
    /// What is heard of them while the vehicle is disarmed.
    start_sources: StartSources,
    /// `None` while the vehicle is disarmed.
    flight: Option<Flight<E, L, A, V>>,
    /// See [`wait_for_heading`](Commander::wait_for_heading).
    waits_for_heading: bool,
    /// See [`check_every`](Commander::check_every).
    check_interval: Micros,
    /// When the vehicle was last checked for whether it can be armed, and what came out.
    last_check: Option<(Micros, Result<(), NotReady>)>,
    /// See [`go_without_sources`](Commander::go_without_sources).
    goes_without_sources: bool,
    gave_up: Option<Doubts>,
    failed: Option<Failure>,
    /// The time of the last step.
    now: Micros,
}

impl<E, L, A, V: Manoeuvres, F, G> fmt::Debug for Commander<E, L, A, V, F, G> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let stage = self.flight.as_ref().map(Flight::stage);
        f.debug_struct("Commander")
            .field("now", &self.now)
            .field("stage", &stage)
            .finish_non_exhaustive()
    }
}

impl<E, L, A, V, F, G> Commander<E, L, A, V, F, G>
where
    E: Estimator,
    L: CourseLaw + Clone,
    A: MotionLaw<V::Motion> + Clone,
    V: Manoeuvres + Clone,
    V::Command: FromPath,
    F: Fn(&G::Start) -> Result<E, NavError>,
    G: Aligner,
{
    /// A commander of a vehicle that is disarmed and has no mission.
    ///
    /// `make_estimator` is called with every arming. It gets the start that `alignment` has found: a
    /// [`StartState`], or one for each IMU if there are several, or a [`MeasuredStart`](crate::MeasuredStart).
    ///
    /// # Errors
    ///
    /// Returns a [`ControlFault`] if a setting can't work:
    ///
    /// - a [`Setting`](ControlFault::Setting) if `samples_per_command` is zero, if `return_height` isn't a number of
    ///   zero or more, or if `lasting` of the `lost_limits` is zero;
    /// - a [`Navigation`](ControlFault::Navigation) if one of the `health_limits` or the `lost_limits` isn't a number above zero.
    pub fn new(
        alignment: G,
        make_estimator: F,
        follower: PathFollower<L>,
        motion_law: A,
        vehicle: V,
        config: CommanderConfig<V::Actuators>,
    ) -> Result<Self, ControlFault> {
        if config.samples_per_command == 0 {
            return Err(ControlFault::Setting("samples_per_command is zero"));
        }
        if !config.return_height.is_finite() || config.return_height < Length::default() {
            return Err(ControlFault::Setting("return_height isn't zero or more"));
        }
        config.health_limits.check()?;
        config.lost_limits.check()?;
        config.outside.check()?;
        Ok(Self {
            alignment,
            make_estimator,
            parts: Parts {
                follower,
                motion_law,
                vehicle,
            },
            config,
            mission: None,
            fences: Fences::default(),
            fence_check: None,
            ranking: SourceRanking::default().in_frame(config.frame),
            start_sources: StartSources::default(),
            waits_for_heading: false,
            check_interval: Micros(0),
            last_check: None,
            goes_without_sources: false,
            flight: None,
            gave_up: None,
            failed: None,
            now: Micros(0),
        })
    }

    /// Takes `mission` for the next flight, in the place of the one before. It stays for the flights after that, too.
    ///
    /// Whether the vehicle can fly it, [`Disarmed::ready`] says after the next step.
    ///
    /// # Errors
    ///
    /// Returns [`Refusal::Armed`] if the vehicle is armed. It then goes on with the mission that it has.
    pub const fn load(&mut self, mission: Mission) -> Result<(), Refusal> {
        if self.flight.is_some() {
            return Err(Refusal::Armed);
        }
        self.mission = Some(mission);
        self.fence_check = None;
        self.last_check = None;
        Ok(())
    }

    /// Takes `fences` in the place of those before. The vehicle then refuses to arm for a mission that leads across one,
    /// and returns if it gets to the wrong side of one. The same goes for their [`HeightLimits`](crate::HeightLimits).
    ///
    /// They stay for the flights after that, and [in their place](Fences), wherever the vehicle is armed. If they are in another
    /// [frame](CommanderConfig::frame) than the vehicle, it can't be armed.
    ///
    /// # Errors
    ///
    /// Returns [`Refusal::Armed`] if the vehicle is armed.
    pub const fn set_fences(&mut self, fences: Fences) -> Result<(), Refusal> {
        if self.flight.is_some() {
            return Err(Refusal::Armed);
        }
        self.fences = fences;
        self.fence_check = None;
        self.last_check = None;
        Ok(())
    }

    /// Steers along a leg with `law` from now on, in the place of the one before. It starts afresh with every arming, as
    /// the one before did.
    ///
    /// # Errors
    ///
    /// Returns [`Refusal::Armed`] if the vehicle is armed: the law of a flight stays as it is.
    pub fn set_course_law(&mut self, law: L) -> Result<(), Refusal> {
        if self.flight.is_some() {
            return Err(Refusal::Armed);
        }
        self.parts.follower = PathFollower::new(law);
        Ok(())
    }

    /// The mission that was [loaded](Self::load) last. Its places are measured from where the vehicle is armed.
    pub const fn mission(&self) -> Option<&Mission> {
        self.mission.as_ref()
    }

    /// The fences that were [set](Self::set_fences) last.
    pub const fn fences(&self) -> &Fences {
        &self.fences
    }

    /// The [frame](CommanderConfig::frame) that the vehicle navigates in.
    pub const fn frame(&self) -> NavigationFrame {
        self.config.frame
    }

    /// Trusts the sources of positions in this order from now on, for this flight and those after it. The module
    /// [`ranking`](crate::ranking) says what follows from it. Without this call, GNSS is first.
    ///
    /// This also works in flight, unlike most settings: whoever finds out that a source is wrong can't wait for the
    /// landing. Another order gives sources that are doubted another chance. The same one again changes nothing.
    ///
    /// **It also says where the vehicle starts from.** While it is disarmed, the [`Alignment`] takes the position from the
    /// best source that has been heard for 5 s. If that changes, the vehicle can be armed again after about 6 s.
    pub fn rank_sources(&mut self, ranking: SourceRanking) {
        self.ranking = ranking.in_frame(self.config.frame);
        if let Some(flight) = &mut self.flight {
            flight.rank_sources(self.ranking);
        }
    }

    /// Lets a vehicle that can lose height fly in a [local frame](NavigationFrame::Local) though no source has shown its position
    /// and its height since it was armed. For one without such a source, that is the only way to take off.
    ///
    /// Without this call, it waits for one: if a camera is meant to show where the vehicle is, but doesn't, it shouldn't take off.
    /// It counts from the next arming on.
    ///
    /// **Then only the uncertainty that the navigation states keeps the vehicle on the ground, and brings it down.** With an IMU alone,
    /// it is lost within seconds. A vehicle that is on the Earth, or that can't lose height, never needs this.
    pub const fn go_without_sources(&mut self, allowed: bool) {
        self.goes_without_sources = allowed;
    }

    /// Arms the vehicle only once its heading is as certain as the [`health_limits`](CommanderConfig::health_limits) want it for the
    /// take-off, and a tenth more so, since it gets a bit worse again until then.
    ///
    /// Without this call, 30 degrees are enough to arm it, because measurements usually bring less than that down while it waits for
    /// its take-off. Use this if they can't, and if standing helps instead: with a heading [from the rotation of the
    /// Earth](strapdown::HeadingOrigin::EarthRate), which gets better with the time at rest. Once armed, the vehicle would only wait and
    /// then give up.
    pub const fn wait_for_heading(&mut self, waits: bool) {
        self.waits_for_heading = waits;
        self.last_check = None;
    }

    /// Checks only so often whether the vehicle can be armed, instead of with every step. In between, [`Disarmed::ready`] repeats what
    /// the last check found.
    ///
    /// An alignment that looks at the way of the vehicle, such as a [`SelfAlignment`](strapdown::SelfAlignment), does all its
    /// work when it is asked for a start. That is too much for each sample of an IMU, and once a second is enough.
    ///
    /// **This changes nothing of the arming itself.** [`Request::Arm`] always checks anew, so the flight begins with the newest
    /// state, and a vehicle that isn't ready any more refuses.
    pub const fn check_every(&mut self, interval: Micros) {
        self.check_interval = interval;
        self.last_check = None;
    }

    /// Asks the vehicle to do something. What follows from that begins with the next step.
    ///
    /// # Errors
    ///
    /// Returns a [`Refusal`] with the reason if it can't be done now. The [table](crate::mode) says when. The vehicle
    /// goes on as if nothing had been asked.
    pub fn request(&mut self, request: Request) -> Result<(), Refusal> {
        let now = self.now;
        let activity = self.flight.as_ref().map_or(Activity::Disarmed, Flight::activity);
        let decision = answer(activity, request)?;
        let is_outside = self.flight.as_ref().is_some_and(Flight::is_outside_fence);
        if is_outside && matches!(decision, Decision::Hold | Decision::EndSteering | Decision::GoOn) {
            return Err(Refusal::OutsideFence);
        }
        match (decision, &mut self.flight) {
            (Decision::Arm, _) => self.arm()?,
            (Decision::Disarm, _) => self.disarm(),
            (Decision::Hold, Some(flight)) => flight.hold(now),
            (Decision::EndSteering, Some(flight)) => flight.end_steering(now),
            (Decision::GoOn, Some(flight)) => flight.go_on(now),
            (Decision::Return, Some(flight)) => flight.turn_back(now),
            (Decision::Land, Some(flight)) => flight.land(now),
            // A disarmed vehicle has refused all of these.
            (_, None) => {}
        }
        Ok(())
    }

    /// Steers a vehicle that [holds](crate::Mode::Hold) by this `command`, from the next step on until the time `until`.
    ///
    /// This is for a program that finds the way as it goes, which no [`Mission`] can say beforehand: one that drives round what a
    /// lidar sees, or a person with a joystick. Arm the vehicle, ask it to [hold](Request::Hold) once it is on its mission, and call
    /// this again and again. The newest command counts.
    ///
    /// **If nobody calls it any more, the vehicle holds where it is once the time is over.** So keep that short: a few times as long
    /// as the program needs for the next command.
    ///
    /// The estimator, the controllers, the [fences](Fences) and the [failsafes](crate::failsafe) go on as in any hold, but for one:
    /// **nobody notices if the vehicle loses height.** Only a leg says how high it should be, and a command is none. So a steered
    /// fixed-wing has no [`LosesHeight`](crate::Failsafe::LosesHeight), and goes on believing an airspeed sensor that is wrong. Whoever
    /// steers it has to watch its height.
    ///
    /// A [`Request`] that isn't refused ends the steering at once. To stop the vehicle where it is, ask it to [hold](Request::Hold):
    /// it can still [go on](Request::Continue) later with what it held before. **The commander doesn't know who steers**, and takes the next
    /// command after that, too. So the program also has to be told to stop.
    ///
    /// # Errors
    ///
    /// Returns a [`Refusal`], and the vehicle goes on with what it does:
    ///
    /// - if it doesn't hold, also if that is because a failsafe has ended it;
    /// - [`OutsideFence`](Refusal::OutsideFence) while it still climbs back to its floor, as for any other
    ///   [`Request`] to stay out there;
    /// - a [`Fault`](Refusal::Fault) if it can't use the command as it flies now, such as one with a number that isn't finite. The
    ///   command is tried on a copy of its controllers first. Otherwise, it would fail in flight, and the actuators would go off.
    ///   A command that passes can still fail later, if the vehicle flies differently by then.
    pub fn steer(&mut self, command: V::Command, until: Micros) -> Result<(), Refusal> {
        let Some(flight) = &mut self.flight else {
            return Err(Refusal::Disarmed);
        };
        check_steerable(flight.activity())?;
        if flight.is_outside_fence() {
            return Err(Refusal::OutsideFence);
        }
        flight.steer(command, until, self.now).map_err(Refusal::Fault)
    }

    /// Lets a person fly a vehicle that [holds](crate::Mode::Hold), from the next step on until the time `until`: it moves as fast
    /// as `stick` says, and stays where it is while that is zero.
    ///
    /// This is [`steer`](Self::steer) without a command of the vehicle's own kind, so that one program can serve all of them. All
    /// that is said there holds here, too. Above all, **the vehicle holds once the time is over**, so a lost radio link stops it: call this again
    /// and again, and keep `until` short.
    ///
    /// The vehicle does only what it can. It flies no faster than on its missions, and a multirotor doesn't sink to the ground: that is
    /// what a [landing](Request::Land) is for.
    ///
    /// # Errors
    ///
    /// Those of [`steer`](Self::steer), and a [`Fault`](Refusal::Fault) if a number isn't finite or the vehicle can't be flown like that.
    pub fn fly_by_stick(&mut self, stick: StickInput, until: Micros) -> Result<(), Refusal> {
        let Some(flight) = &mut self.flight else {
            return Err(Refusal::Disarmed);
        };
        check_steerable(flight.activity())?;
        if flight.is_outside_fence() {
            return Err(Refusal::OutsideFence);
        }
        flight.fly_by_stick(stick, until, self.now).map_err(Refusal::Fault)
    }

    /// The estimator with the solution that the last step worked with. `None` while the vehicle is disarmed.
    pub fn estimator(&self) -> Option<&E> {
        self.flight.as_ref().map(Flight::estimator)
    }

    /// Shows `see` the control loops for a viewer, as [`Autopilot::each_loop`](crate::Autopilot::each_loop) does. While
    /// the vehicle is disarmed, they are those that the next flight begins with, and no signal is on their wires.
    pub fn each_loop(&self, see: &mut dyn FnMut(ControlLoop<'_>)) {
        match &self.flight {
            Some(flight) => flight.each_loop(see),
            None => each_loop_of(&self.parts.follower, &self.parts.motion_law, &self.parts.vehicle, see),
        }
    }

    /// Where a disarmed vehicle would start from now, and how it stands. `None` while the alignment doesn't know that yet, and
    /// while the vehicle is armed: then the [`estimator`](Self::estimator) knows better.
    pub fn start_state(&self) -> Option<StartState> {
        if self.flight.is_some() {
            return None;
        }
        self.alignment.start(self.now).ok().map(|start| *start.as_ref())
    }

    /// Decides what to do, does it, and gives what the actuators should do from `now` on.
    ///
    /// The rules for `now`, `events` and `report` are those of [`Autopilot::step`](crate::Autopilot::step): call it
    /// once per IMU sample, and just as often while none comes, with all events that have become available since the
    /// last call.
    ///
    /// In the step in which the vehicle is disarmed, `report` also gets what the estimator still held back: see
    /// [`Autopilot::finish`](crate::Autopilot::finish).
    pub fn step(
        &mut self,
        now: Micros,
        events: &[SensorEvent],
        report: &mut dyn FnMut(MeasurementReport),
    ) -> CommanderOutput<V::Actuators> {
        self.now = now;
        if let Some(flight) = &mut self.flight {
            let fences = self
                .fence_check
                .map_or_else(FencesFromStart::default, |check| check.fences);
            let Some(end) = flight.decide(now, &fences) else {
                let (actuators, armed) = flight.step(now, events, report);
                let status = CommanderStatus::Armed(armed);
                return CommanderOutput { actuators, status };
            };
            // The flight is over, so an error of the navigation has nothing to stop any more.
            flight.finish(report).ok();
            match end {
                End::Landed => {}
                End::GaveUp(doubts) => self.gave_up = Some(doubts),
                End::Failed(failure) => self.failed = Some(failure),
            }
            self.disarm();
        }
        CommanderOutput {
            actuators: self.config.actuators_off,
            status: CommanderStatus::Disarmed(self.align(events)),
        }
    }

    fn arm(&mut self) -> Result<(), Refusal> {
        // The one that is left may be from a place beside this one.
        self.fence_check = None;
        let (start, route) = self.check_ready().map_err(Refusal::NotReady)?;
        let estimator = (self.make_estimator)(&start).map_err(|error| Refusal::Fault(error.into()))?;
        let (parts, source) = (self.parts.clone(), self.starts_from());
        let origin = Origin {
            source,
            goes_without: self.goes_without_sources,
        };
        let flight = Flight::new(estimator, parts, &self.config, start.as_ref(), origin, &route);
        let mut flight = flight.map_err(Refusal::Fault)?;
        flight.rank_sources(self.ranking);
        self.flight = Some(flight);
        self.gave_up = None;
        self.failed = None;
        Ok(())
    }

    /// Ends the flight. The alignment has heard nothing since its beginning, so it starts over. If nothing measures the pose,
    /// all that is known of it is where the navigation has the vehicle now.
    fn disarm(&mut self) {
        self.start_sources = StartSources::default();
        self.last_check = None;
        match self.flight.take() {
            Some(flight) => self.alignment.start_over_after(&flight.estimator().solution()),
            None => self.alignment.start_over(),
        }
    }

    /// The alignment takes in `events`, also those after one that it refuses.
    fn align(&mut self, events: &[SensorEvent]) -> Disarmed {
        self.choose_start_source();
        let handled = events.iter().map(|event| self.align_with(event));
        let event = handled.fold(None, |first, handled| first.or_else(|| handled.err()));
        Disarmed {
            ready: self.ready(),
            starts_from: self.starts_from(),
            event,
            noisy_imu: self.alignment.excess_noise().map(NoisyImu::from),
            gave_up: self.gave_up,
            failed: self.failed,
        }
    }

    /// Whether the vehicle can be armed, by the newest check or by a new one if it is time for that.
    fn ready(&mut self) -> Result<(), NotReady> {
        let now = self.now;
        let is_new = |checked_at: Micros| now.since(checked_at).is_some_and(|age| age < self.check_interval);
        if let Some((_, ready)) = self.last_check.filter(|(checked_at, _)| is_new(*checked_at)) {
            return ready;
        }
        let ready = self.check_ready().map(drop);
        self.last_check = Some((now, ready));
        ready
    }

    /// Gives the alignment one event, unless the ranking leaves its source out.
    fn align_with(&mut self, event: &SensorEvent) -> Result<(), NavError> {
        let is_left_out = match event.sample {
            SensorSample::Gnss(_) => !self.ranking.allows(PositionSource::Gnss),
            SensorSample::Position(fix) => {
                let source = self.config.outside.ranked(PositionSource::Outside(fix.source));
                !self.ranking.allows(source)
            }
            _ => false,
        };
        if is_left_out {
            return Ok(());
        }
        let event = SensorEvent {
            sample: as_believed(event.sample, &self.config.outside),
            ..*event
        };
        self.alignment.handle(&event)?;
        if matches!(event.sample, SensorSample::Gnss(_) | SensorSample::Position(_)) {
            self.start_sources.hear(self.now, &event.sample);
            if self.choose_start_source() {
                // The alignment asked another source until now, so it has only checked this position.
                self.alignment.handle(&event)?;
            }
        }
        Ok(())
    }

    /// Has the alignment take the position from the best source, and says whether that is another one than before. A place that was
    /// stated counts until a source is heard.
    fn choose_start_source(&mut self) -> bool {
        let is_stated = source_of(self.alignment.position_from()).is_none();
        if is_stated
            && !self
                .start_sources
                .hears_any(self.now, &self.ranking, &self.config.outside)
        {
            return false;
        }
        let Some(best) = self.start_sources.best(self.now, &self.ranking, &self.config.outside) else {
            return false;
        };
        let before = self.alignment.position_from();
        self.alignment.take_positions_from(best.into());
        // An alignment whose position is assigned doesn't change to any.
        self.alignment.position_from() != before
    }

    /// The source of the position that the alignment starts from. In a local frame, it names GNSS if there is none.
    fn starts_from(&self) -> Option<PositionSource> {
        let source = source_of(self.alignment.position_from())?;
        (source != PositionSource::Gnss || self.config.frame.has_gnss()).then_some(source)
    }

    fn check_ready(&mut self) -> Result<(G::Start, Route), NotReady> {
        let CommanderConfig {
            frame,
            return_height,
            health_limits,
            ..
        } = self.config;
        let aligned = self.alignment.start(self.now);
        let most_heading = if self.waits_for_heading {
            health_limits.heading * WAITED_FOR
        } else {
            arming::most_start_heading(&health_limits)
        };
        let obstructing_fence = if self.fences.fit(frame) {
            if let Ok(start) = &aligned {
                self.check_fences(&start.as_ref().position);
            }
            self.fence_check.and_then(|check| check.crossed)
        } else {
            Some(Obstacle::FencesInOtherFrame)
        };
        let (mission, vehicle) = (self.mission.as_ref(), &self.parts.vehicle);
        arming::check(
            aligned,
            frame,
            most_heading,
            mission,
            obstructing_fence,
            return_height,
            vehicle,
        )
    }

    /// Looks where the fences are from `start`, and whether the mission crosses one. This takes long for many fences, so a
    /// check stays good for the places beside it.
    fn check_fences(&mut self, start: &Vec3<Ecef, Position>) {
        let beside = Length::new::<length::meter>(BESIDE);
        let is_beside = |check: &FenceCheck| (check.start - *start).norm() <= beside;
        if self.fence_check.as_ref().is_some_and(is_beside) {
            return;
        }
        let mut fences = self.fences.seen_from(start);
        if !self.parts.vehicle.can_lose_height() {
            fences = fences.for_one_that_stays_down();
        }
        let return_height = Some(self.config.return_height);
        self.fence_check = Some(FenceCheck {
            start: *start,
            fences,
            crossed: self
                .mission
                .and_then(|mission| fences.check(&mission, return_height).err()),
        });
    }
}

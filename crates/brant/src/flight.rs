//! An armed vehicle, from the first moment to the last: which manoeuvre it flies now, and what the autopilot is told.

use core::mem;

use strapdown::uom::si::f64::{Angle, Length, Velocity};
use strapdown::uom::si::{length, velocity};
use strapdown::{
    Body, Estimator, Ltp, MeasurementReport, Micros, NavError, NavHealth, RangeSample, Rot, SensorEvent, SensorSample,
    StartState,
};

use crate::failsafe::{self, Problems, Reaction};
use crate::fences::{Breach, FencesFromStart};
use crate::ground_watch::GroundWatch;
use crate::health_watch::{GoesBy, HealthWatch};
use crate::height_watch::HeightWatch;
use crate::mode::Activity;
use crate::pose_memory::PoseMemory;
use crate::stages::Route;
use crate::{
    Autopilot, AutopilotConfig, CommanderConfig, ControlFault, ControlLoop, CourseLaw, Doubts, Failsafe, Failure,
    FlightState, FromPath, Instruction, LASTING_DOUBT, Leg, Manoeuvre, Manoeuvres, Mode, MotionLaw, MovingPoint,
    NavigationFrame, Output, PathFollower, PathPoint, PositionSource, Progress, Situation, SourceRanking, Stage,
    Status, StickInput,
};

/// How far from its start an estimator may begin, in metres. The height and a lever arm can make a small difference.
const LARGEST_OFFSET: f64 = 1_000.0;

/// What an armed vehicle is doing, and how it is getting on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Armed {
    /// How far the flight is.
    pub stage: Stage,
    /// While the vehicle holds: what it was doing before, and does again after a
    /// [`Request::Continue`](crate::Request::Continue).
    pub held: Option<Stage>,
    /// Why the vehicle does something else than it was asked to do. This stays until the problem is over, or until the
    /// vehicle does what it is asked next.
    pub failsafe: Option<Failsafe>,
    /// Whether the vehicle says that it stands on the ground. Then it can be disarmed.
    pub is_on_the_ground: bool,
    /// Whether the vehicle says that it can't break off what it does now. Then it refuses every request.
    pub is_committed: bool,
    /// Where it is and how it moves, from its start. `None` while the autopilot's [`Status::state`] has a failure.
    pub state: Option<FlightState>,
    /// What can't be trusted of that.
    pub doubts: Doubts,
    /// The vehicle asked for a leg that can't be followed, for this reason.
    ///
    /// **It flies on along the old line, past its end,** or goes on with the last command if it had one. If
    /// that lasts, it [comes down](Failsafe::CannotFollow).
    pub refused_leg: Option<Failure>,
    /// How the autopilot is getting on.
    pub autopilot: Status,
}

/// How a flight ends.
#[derive(Debug, Clone, Copy)]
pub(crate) enum End {
    /// The vehicle is down.
    Landed,
    /// It hasn't taken off, because of these doubts.
    GaveUp(Doubts),
    /// A part has failed for so long that the actuators have to go off.
    Failed(Failure),
}

/// Where the position of a start is from.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Origin {
    /// `None` if it was only told.
    pub(crate) source: Option<PositionSource>,
    /// Whether the vehicle may fly in a local frame though no source shows its position and its height.
    pub(crate) goes_without: bool,
}

/// The parts of an autopilot that each flight begins with.
#[derive(Debug, Clone)]
pub(crate) struct Parts<L, A, V> {
    pub(crate) follower: PathFollower<L>,
    pub(crate) motion_law: A,
    pub(crate) vehicle: V,
}

/// A stage that was interrupted, for how long it had been going on, and what the vehicle remembers of it.
struct Held<M> {
    stage: Stage,
    elapsed: Micros,
    memory: M,
}

/// What is wrong, and what the vehicle does about it.
struct Watch {
    /// With the wide limits. It isn't told of measurements: what counts is how uncertain the navigation is.
    health: NavHealth,
    lost: Doubts,
    /// For how long one of those has to last until the navigation is lost.
    lasting: Micros,
    height: HeightWatch,
    loses_height: bool,
    /// Whether a fence, the floor or the ceiling forbids the place where the vehicle was in the last step.
    is_outside: bool,
    failsafe: Option<Failsafe>,
}

/// What a person wants a vehicle to do that they fly by hand.
#[derive(Debug, Clone, Copy)]
struct ByHand {
    stick: StickInput,
    /// What the vehicle follows. `None` until its next step.
    point: Option<MovingPoint>,
    /// The time of the step before.
    at: Micros,
}

/// An armed vehicle.
pub(crate) struct Flight<E, L, A, V: Manoeuvres> {
    autopilot: Autopilot<E, L, A, V>,
    health: HealthWatch,
    doubts: Doubts,
    route: Route,
    stage: Stage,
    /// When the manoeuvre began. If it was held in between, that is later by as much.
    begun: Micros,
    memory: V::Memory,
    /// The leg that the autopilot was given for this manoeuvre, if that was the last instruction.
    leg: Option<(Leg, Velocity)>,
    /// Why the autopilot refused that leg, if it did.
    refused_leg: Option<Failure>,
    /// While another program steers the vehicle, which holds then: until when its last command counts.
    steered_until: Option<Micros>,
    /// While a person flies the vehicle by hand, which is a way to steer it.
    by_hand: Option<ByHand>,
    /// Whether somebody has steered the vehicle since it was armed, so that it can be anywhere.
    was_steered: bool,
    /// Whether steering expired while there was no state, so the hold should move to the recovered place.
    rehold_on_recovery: bool,
    actuators_off: V::Actuators,
    /// While the vehicle holds: what it goes on with.
    held: Option<Held<V::Memory>>,
    /// While the vehicle comes down because its navigation is lost, and until it is high enough again: what it goes on
    /// with.
    interrupted: Option<Held<V::Memory>>,
    /// Whether the vehicle has come down like that, and isn't high enough again.
    is_low: bool,
    watch: Watch,
    /// What the vehicle said last.
    progress: Progress,
    /// Where the vehicle was armed.
    start: PathPoint,
    /// Where its nose pointed then.
    start_heading: Angle,
    /// Where it is, or was when that was known last.
    place: PathPoint,
    /// Where the range finder sees the ground.
    ground: GroundWatch,
    /// How high it was in the last moments, for readings of the range finder that come late.
    poses: PoseMemory,
    /// When it measured last.
    range_at: Option<Micros>,
    /// What the autopilot said in the last step.
    state: Option<FlightState>,
    autopilot_status: Status,
}

impl<E, L, A, V: Manoeuvres> Flight<E, L, A, V> {
    /// How far it is.
    pub(crate) const fn stage(&self) -> &Stage {
        &self.stage
    }

    /// While nobody knows where the vehicle is, what it said last is old. It may have left the ground.
    pub(crate) const fn activity(&self) -> Activity {
        match self.progress {
            Progress::OnTheGround if self.autopilot_status.state.is_none() => Activity::OnTheGround,
            Progress::OnTheGround | Progress::Committed => Activity::Committed,
            Progress::InTheAir | Progress::Done if self.steered_until.is_some() => Activity::Steered,
            Progress::InTheAir | Progress::Done => Activity::InTheAir(self.stage.mode),
        }
    }
}

impl<E, L, A, V> Flight<E, L, A, V>
where
    E: Estimator,
    L: CourseLaw,
    A: MotionLaw<V::Motion>,
    V: Manoeuvres,
    V::Command: FromPath,
{
    /// Arms a vehicle at `start`, whose position is from `origin`, to fly `route`.
    ///
    /// # Errors
    ///
    /// Returns a [`ControlFault`] if a setting or the start can't be used.
    pub(crate) fn new(
        estimator: E,
        parts: Parts<L, A, V>,
        config: &CommanderConfig<V::Actuators>,
        start: &StartState,
        origin: Origin,
        route: &Route,
    ) -> Result<Self, ControlFault> {
        let plane = config.frame.plane_at(&start.position)?;
        check_begins_at(start, &estimator)?;
        let goes_by = goes_by(origin, config.frame, parts.vehicle.can_lose_height());
        let health = HealthWatch::new(config.health_limits, &estimator.solution(), goes_by)?;
        let watch = Watch {
            health: NavHealth::new(config.lost_limits.uncertainty, &estimator.solution())?,
            lost: Doubts::default(),
            lasting: config.lost_limits.lasting,
            height: HeightWatch::default(),
            loses_height: false,
            is_outside: false,
            failsafe: None,
        };
        let mut doubts = Doubts::default();
        doubts.update_by(start.time, |quantity| health.check(quantity, start.time));
        let start_attitude: Rot<Body, Ltp> = plane.axes().inverse() * start.attitude;
        let autopilot_config = AutopilotConfig {
            plane,
            start_actuators: config.actuators_off,
            samples_per_command: config.samples_per_command,
            outside: config.outside,
        };
        let Parts {
            follower,
            motion_law,
            vehicle,
        } = parts;
        let start_place = PathPoint::start(config.frame.height_of(&start.position)?);
        let mut autopilot = Autopilot::new(estimator, follower, motion_law, vehicle, autopilot_config)?;
        if let Some(source) = origin.source {
            autopilot.start_from(source);
        }
        Ok(Self {
            autopilot,
            health,
            doubts,
            stage: route.first(),
            route: *route,
            begun: start.time,
            memory: V::Memory::default(),
            leg: None,
            refused_leg: None,
            steered_until: None,
            by_hand: None,
            was_steered: false,
            rehold_on_recovery: false,
            actuators_off: config.actuators_off,
            held: None,
            interrupted: None,
            is_low: false,
            watch,
            progress: Progress::OnTheGround,
            start: start_place,
            start_heading: start_attitude.roll_pitch_heading().heading,
            place: start_place,
            ground: GroundWatch::default(),
            poses: PoseMemory::default(),
            range_at: None,
            state: None,
            autopilot_status: Status::default(),
        })
    }

    pub(crate) fn rank_sources(&mut self, ranking: SourceRanking) {
        self.autopilot.rank_sources(ranking);
    }

    pub(crate) const fn estimator(&self) -> &E {
        self.autopilot.estimator()
    }

    pub(crate) fn each_loop(&self, see: &mut dyn FnMut(ControlLoop<'_>)) {
        self.autopilot.each_loop(see);
    }

    /// Whether the vehicle was on the wrong side of a fence, or too high or too low, in the last step.
    pub(crate) const fn is_outside_fence(&self) -> bool {
        self.watch.is_outside
    }

    /// What the vehicle does now, to go on with it later.
    fn interrupt(&mut self, now: Micros) -> Held<V::Memory> {
        Held {
            stage: self.stage,
            elapsed: self.elapsed(now),
            memory: mem::take(&mut self.memory),
        }
    }

    /// Stays where the vehicle is, until it goes on with what it does now. If it climbs back to something, that is what
    /// it goes on with.
    pub(crate) fn hold(&mut self, now: Micros) {
        self.watch.failsafe = None;
        let held = self.interrupted.take().unwrap_or_else(|| self.interrupt(now));
        self.held = Some(held);
        self.begin(Route::hold(self.stage.item, self.place), now);
    }

    /// Does what another program commands until this time. The vehicle has to hold.
    ///
    /// # Errors
    ///
    /// Returns a [`ControlFault`] if the vehicle can't use the command. It goes on with what it does.
    pub(crate) fn steer(&mut self, command: V::Command, until: Micros, now: Micros) -> Result<(), ControlFault>
    where
        A: Clone,
        V: Clone,
    {
        self.autopilot.check_command(&command)?;
        self.instruct(Instruction::Command(command), now);
        self.steered_until = Some(until);
        self.was_steered = true;
        self.by_hand = None;
        Ok(())
    }

    /// Moves as `stick` says until this time. The vehicle has to hold.
    ///
    /// # Errors
    ///
    /// Returns a [`ControlFault`] if a number isn't finite, or if the vehicle can't be flown by hand. It goes on with what it does.
    pub(crate) fn fly_by_stick(&mut self, stick: StickInput, until: Micros, now: Micros) -> Result<(), ControlFault>
    where
        A: Clone,
        V: Clone,
    {
        if !stick.is_finite() {
            return Err(ControlFault::Setting("a number of the stick isn't finite"));
        }
        let before = self.by_hand;
        let by_hand = ByHand {
            stick,
            point: before.and_then(|before| before.point),
            at: before.map_or(now, |before| before.at),
        };
        if let Some(state) = self.state.or_else(|| self.autopilot.last_state()) {
            let command = self.command_by_hand(&mut { by_hand }, state, now);
            let command = command.ok_or(ControlFault::Setting("this vehicle can't be flown by hand"))?;
            self.autopilot.check_command(&command)?;
        }
        self.by_hand = Some(by_hand);
        self.steered_until = Some(until);
        self.was_steered = true;
        Ok(())
    }

    /// The next command of a vehicle that somebody flies `by_hand`.
    fn command_by_hand(&self, by_hand: &mut ByHand, state: FlightState, now: Micros) -> Option<V::Command> {
        let vehicle = self.autopilot.vehicle();
        let point = by_hand.point.get_or_insert_with(|| vehicle.begin_stick(&state));
        let elapsed = now.since(by_hand.at).unwrap_or_default().as_time();
        by_hand.at = now;
        vehicle.follow_stick(&by_hand.stick, &self.situation(state, now), point, elapsed)
    }

    /// Holds where the vehicle is now, instead of what another program commands. What is held stays.
    pub(crate) fn end_steering(&mut self, now: Micros) {
        self.begin(Route::hold(self.stage.item, self.place), now);
    }

    /// Whether another program steers now. Once its time is over, the vehicle holds where it is by then.
    fn is_steered(&mut self, now: Micros) -> bool {
        let Some(until) = self.steered_until else {
            return false;
        };
        if now < until {
            self.stage = Route::hold(self.stage.item, self.place);
        } else {
            self.end_steering(now);
        }
        now < until
    }

    /// Goes on with what is held. If the vehicle is low after a descent, it climbs first.
    pub(crate) fn go_on(&mut self, now: Micros) {
        let Some(held) = self.held.take() else {
            return;
        };
        if self.is_low {
            // If it was climbing back to its hold, nobody needs that any more.
            self.interrupted = Some(held);
            self.climb_back(now);
        } else {
            self.resume(held, now);
        }
    }

    /// Goes on with `held` where it was interrupted. A landing begins anew, because the vehicle has to line up again.
    fn resume(&mut self, held: Held<V::Memory>, now: Micros) {
        let Held { stage, elapsed, memory } = held;
        self.begin(stage, now);
        if stage.mode != Mode::Land {
            self.begun = now.since(elapsed).unwrap_or(now);
            self.memory = memory;
        }
    }

    /// Flies back to the start from where the vehicle is.
    pub(crate) fn turn_back(&mut self, now: Micros) {
        self.forget();
        let (item, here) = (self.stage.item, self.place);
        let stage = if self.was_steered {
            self.route.turn_back_from_elsewhere(item, here)
        } else {
            self.route.turn_back(item, here)
        };
        self.begin(stage, now);
    }

    /// Lands where the vehicle is.
    pub(crate) fn land(&mut self, now: Micros) {
        self.forget();
        self.begin(self.route.land(self.stage.item, self.place), now);
    }

    /// There is nothing to go on with any more.
    fn forget(&mut self) {
        self.watch.failsafe = None;
        self.held = None;
        self.interrupted = None;
        self.is_low = false;
    }

    /// Comes down level. What the vehicle does now can go on later.
    fn descend(&mut self, now: Micros) {
        if self.interrupted.is_none() {
            self.interrupted = Some(self.interrupt(now));
        }
        self.is_low = true;
        self.begin(Route::descend(self.stage.item), now);
    }

    /// After a descent, climbs back to the height of what was interrupted.
    fn climb_back(&mut self, now: Micros) {
        self.watch.failsafe = None;
        let climb = self
            .interrupted
            .as_ref()
            .map(|held| self.route.climb_back(&held.stage, self.place));
        match climb {
            Some(Some(climb)) => self.begin(climb, now),
            _ => self.go_on_with_interrupted(now),
        }
    }

    fn go_on_with_interrupted(&mut self, now: Micros) {
        self.is_low = false;
        if let Some(held) = self.interrupted.take() {
            self.resume(held, now);
        }
    }

    /// Whether the vehicle comes down because its navigation was lost, but could go on now.
    fn has_found_back(&self) -> bool {
        let Some(interrupted) = &self.interrupted else {
            return false;
        };
        self.activity() == Activity::InTheAir(Mode::Descend)
            && matches!(self.watch.failsafe, Some(Failsafe::NavigationLost(_)))
            && self.watch.lost.iter().next().is_none()
            && !self.doubts.concern(interrupted.stage.mode.needs())
    }

    /// Whether the vehicle is on its way up from the ground, or back up after a descent. The floor doesn't hold there.
    const fn climbs(&self) -> bool {
        matches!(
            self.stage.manoeuvre,
            Manoeuvre::Wait | Manoeuvre::TakeOff { .. } | Manoeuvre::Climb { .. }
        )
    }

    fn problems(&self, now: Micros, breach: Option<Breach>) -> Problems {
        let path = self.refused_leg.or(self.autopilot_status.path);
        Problems {
            part: failsafe::lasting_failure(&self.autopilot_status, now),
            navigation: self.watch.lost.first_lasting(self.watch.lasting, now),
            path: path.filter(|failure| failsafe::has_lasted(failure, now)),
            loses_height: self.watch.loses_height,
            breach: breach.filter(|breach| !(self.climbs() && *breach == Breach::Floor)),
        }
    }

    /// Does what the table of [`failsafe`] says. This returns the end of the flight, if that is it.
    fn react(&mut self, now: Micros, fences: &FencesFromStart) -> Option<End> {
        let breach = fences.breached_at(PathPoint {
            height: self.place.height - self.start.height,
            ..self.place
        });
        // Also below the floor in a climb: the vehicle can't stay there.
        self.watch.is_outside = breach.is_some();
        let problems = self.problems(now, breach);
        let Some((failsafe, reaction)) = problems.reaction(self.activity()) else {
            if self.has_found_back() {
                self.climb_back(now);
            }
            return None;
        };
        match reaction {
            Reaction::SwitchOff => return problems.part.map(End::Failed),
            Reaction::Descend => self.descend(now),
            Reaction::Return => self.turn_back(now),
        }
        self.watch.failsafe = Some(failsafe);
        None
    }

    fn begin(&mut self, stage: Stage, now: Micros) {
        self.stage = stage;
        self.begun = now;
        self.memory = V::Memory::default();
        self.leg = None;
        self.refused_leg = None;
        self.steered_until = None;
        self.by_hand = None;
        self.rehold_on_recovery = false;
        self.watch.height = HeightWatch::default();
    }

    fn elapsed(&self, now: Micros) -> Micros {
        now.since(self.begun).unwrap_or_default()
    }

    /// Decides what the autopilot should do in the step at the time `now`, from what is known since the last one. This
    /// says whether the flight is over.
    ///
    /// If a manoeuvre is over, the next one begins, but the vehicle is asked for its instruction only in the next step.
    pub(crate) fn decide(&mut self, now: Micros, fences: &FencesFromStart) -> Option<End> {
        let needs = self.stage.mode.needs();
        let has_not_left = self.stage.mode == Mode::TakeOff && self.progress == Progress::OnTheGround;
        if has_not_left && self.doubts.have_lasted(needs, LASTING_DOUBT, now) {
            return Some(End::GaveUp(self.doubts));
        }

        if let Some(end) = self.react(now, fences) {
            return Some(end);
        }

        if self.steered_until.is_some_and(|until| now >= until) {
            self.end_steering(now);
            if self.state.is_none() {
                if let Some(last) = self.autopilot.last_state() {
                    self.fly(last, now);
                } else {
                    self.autopilot.set_actuators(self.actuators_off);
                }
                self.rehold_on_recovery = true;
            }
        }

        let state = self.state?;
        if self.rehold_on_recovery {
            self.rehold_on_recovery = false;
            if self.stage.mode == Mode::Hold && self.steered_until.is_none() {
                self.end_steering(now);
            }
        }
        let progress = self.fly(state, now);
        // A vehicle that waits just stands there. Its navigation decides when that is over, whatever the vehicle says.
        let (progress, is_over) = if self.stage.manoeuvre == Manoeuvre::Wait {
            (Progress::OnTheGround, !self.doubts.concern(needs))
        } else {
            (progress, progress == Progress::Done)
        };
        self.progress = progress;
        if is_over && self.interrupted.is_some() && self.stage.mode != Mode::Descend {
            self.go_on_with_interrupted(now);
        } else if is_over {
            let Some(next) = self.route.next(&self.stage) else {
                return Some(End::Landed);
            };
            self.begin(next, now);
        }
        None
    }

    /// Asks the vehicle how to fly the present manoeuvre, and tells the autopilot.
    fn fly(&mut self, state: FlightState, now: Micros) -> Progress {
        if self.is_steered(now) {
            if let Some(mut by_hand) = self.by_hand {
                if let Some(command) = self.command_by_hand(&mut by_hand, state, now) {
                    self.instruct(Instruction::Command(command), now);
                    self.by_hand = Some(by_hand);
                } else {
                    // It can't be flown like that after all, so it holds.
                    self.end_steering(now);
                }
            }
            return Progress::InTheAir;
        }
        let situation = self.situation(state, now);
        let vehicle = self.autopilot.vehicle();
        let (instruction, progress) = vehicle.fly(&self.stage.manoeuvre, &situation, &mut self.memory);
        self.instruct(instruction, now);
        progress
    }

    /// All that the vehicle needs to know to decide what to do.
    fn situation(&self, state: FlightState, now: Micros) -> Situation {
        // If there is no leg, or a refused one, the autopilot's setpoint is still that of a leg before.
        let follows_leg = self.leg.is_some() && self.refused_leg.is_none();
        let solution = self.estimator().solution();
        let [_, _, height_deviation] = solution.position_covariance.standard_deviations::<length::meter>();
        let [_, _, sink_rate_deviation] =
            (solution.velocity_covariance).standard_deviations::<velocity::meter_per_second>();
        Situation {
            state,
            setpoint: self.autopilot_status.setpoint.filter(|_| follows_leg),
            height_deviation: Length::new::<length::meter>(height_deviation),
            sink_rate_deviation: Velocity::new::<velocity::meter_per_second>(sink_rate_deviation),
            height_above_ground: self.ground.above(now, state.height),
            start: self.start,
            start_heading: self.start_heading,
            elapsed: self.elapsed(now).as_time(),
        }
    }

    fn instruct(&mut self, instruction: Instruction<V::Command, V::Actuators>, now: Micros) {
        let leg = match instruction {
            // The autopilot would start the same leg afresh.
            Instruction::Follow { leg, speed } if self.leg == Some((leg, speed)) => return,
            Instruction::Follow { leg, speed } => Some((leg, speed)),
            Instruction::Command(command) => {
                self.autopilot.command(command);
                None
            }
            Instruction::Actuators(actuators) => {
                self.autopilot.set_actuators(actuators);
                None
            }
        };
        let followed = leg.map_or(Ok(()), |(leg, speed)| self.autopilot.follow(leg, speed));
        self.refused_leg = followed.err().map(|fault| Failure { since: now, fault });
        self.leg = leg;
    }

    /// Goes through the autopilot once, and looks how far its estimator can be trusted.
    pub(crate) fn step(
        &mut self,
        now: Micros,
        events: &[SensorEvent],
        report: &mut dyn FnMut(MeasurementReport),
    ) -> (V::Actuators, Armed) {
        let Self { autopilot, health, .. } = self;
        let Output {
            actuators,
            state,
            status,
        } = autopilot.step(now, events, &mut |measurement| {
            health.add_report(&measurement);
            report(measurement);
        });
        let solution = autopilot.estimator().solution();
        health.add_solution(&solution, &status.outside);
        self.doubts.update_by(now, |quantity| health.check(quantity, now));
        self.watch.health.add_solution(&solution);
        self.watch.lost.update(&self.watch.health, now);
        if let Some(state) = &state {
            self.poses.follow(state);
            self.look_for_ground(now, events);
        }
        self.place = state.as_ref().map_or(self.place, PathPoint::of);
        self.state = state;
        self.autopilot_status = status;
        self.watch_height(now);
        (actuators, self.armed())
    }

    /// Gives `report` what the estimator still holds back, before the flight is dropped.
    pub(crate) fn finish(&mut self, report: &mut dyn FnMut(MeasurementReport)) -> Result<(), NavError> {
        self.autopilot.finish(report)
    }

    /// If the vehicle loses height, its airspeed sensor may be to blame, so that isn't believed any more. If it still
    /// loses height then, there is nothing left to try.
    fn watch_height(&mut self, now: Micros) {
        if !self.autopilot.vehicle().can_lose_height() {
            return;
        }
        let follows_leg = self.leg.is_some() && self.refused_leg.is_none();
        let setpoint = self.autopilot_status.setpoint.filter(|_| follows_leg);
        let below = setpoint
            .zip(self.state)
            .map(|(leg, state)| leg.closest.height - state.height);
        if !self.watch.height.sees_a_loss(now, below) {
            return;
        }
        if self.state.is_some_and(|state| state.dynamic_pressure.is_some()) {
            self.autopilot.ignore_airspeed();
            self.watch.height = HeightWatch::default();
        } else {
            self.watch.loses_height = true;
        }
    }

    fn armed(&self) -> Armed {
        Armed {
            stage: self.stage,
            held: self.held.as_ref().map(|held| held.stage),
            failsafe: self.watch.failsafe,
            is_on_the_ground: self.activity() == Activity::OnTheGround,
            is_committed: self.progress == Progress::Committed,
            state: self.state,
            doubts: self.doubts,
            refused_leg: self.refused_leg,
            autopilot: self.autopilot_status,
        }
    }

    /// Takes in what the range finder measured, each reading once and in the order of their times. One that comes
    /// late counts from where the vehicle was then, or not at all if nobody remembers that.
    fn look_for_ground(&mut self, now: Micros, events: &[SensorEvent]) {
        for event in events {
            let SensorSample::Range(RangeSample { distance, .. }) = event.sample else {
                continue;
            };
            let is_newer = self.range_at.is_none_or(|newest| event.measured_at > newest);
            if !is_newer || event.measured_at > now {
                continue;
            }
            let pose = self.poses.at(event.measured_at);
            if let Some((pose, above)) = pose.and_then(|pose| Some((pose, pose.height_of_range(distance)?))) {
                self.range_at = Some(event.measured_at);
                self.ground.add(event.measured_at, above, pose.height);
            }
        }
    }
}

/// Refuses an `estimator` that doesn't begin at the `start` that it was made from. That happens if it navigates in another frame.
fn check_begins_at(start: &StartState, estimator: &impl Estimator) -> Result<(), ControlFault> {
    let offset = (estimator.solution().position - start.position).norm();
    if !offset.is_finite() || offset > Length::new::<length::meter>(LARGEST_OFFSET) {
        let why = "the estimator doesn't begin at the start of the vehicle: is it in the same navigation frame?";
        return Err(ControlFault::Setting(why));
    }
    Ok(())
}

/// What a vehicle that starts from `origin` goes by. One that has started from a source always needs measurements. In a local
/// frame, one that can lose height also needs them if it was only told its start, unless it may go without.
fn goes_by(origin: Origin, frame: NavigationFrame, can_lose_height: bool) -> GoesBy {
    if can_lose_height && frame == NavigationFrame::Local && !origin.goes_without {
        return GoesBy::Sources;
    }
    match origin.source {
        Some(_) => GoesBy::Measurements,
        None => GoesBy::Motion,
    }
}

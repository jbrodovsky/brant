//! A whole flight in the simulated world: wait, take off, fly a square, land.

use core::fmt;

use brant_flight::{
    CommanderOutput, CommanderStatus, ControlFault, Disarmed, MeasuredStart, Mission, MissionError, MissionItem, Mode,
    NoisyImu, Refusal, Request,
};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::{AngularVelocity, Length, Velocity};
use strapdown::uom::si::{angular_velocity, length, velocity};
use strapdown::{Estimator, Geodetic, Micros, NavError, NavSolution, Plant, SensorEvent, SensorSource, TangentPlane};
use strapdown_physics::BodyState;

use crate::autopilot::{Autopilot, Navigation, commander};
use crate::numbers;
use crate::world::{self, SAMPLE, World};

/// The corners of the way, north and east of the start in metres.
pub const CORNERS_M: [[f64; 2]; 4] = [[30.0, 0.0], [30.0, 30.0], [0.0, 30.0], [0.0, 0.0]];
/// How high it flies above the start, in metres.
pub const HEIGHT_M: f64 = 10.0;
/// The flight takes less than this.
const LONGEST: Micros = Micros(180_000_000);
/// More sensor events than can come in one step.
const MOST_EVENTS: usize = 8;

/// The speeds that the motors should have.
pub type Motors = [AngularVelocity; 4];

/// Why there was no flight, or not to its end.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FlightError {
    /// A number of the vehicle can't be used.
    Vehicle(ControlFault),
    /// The simulation failed.
    World(NavError),
    /// The autopilot refused the mission, or to arm.
    Refused(Refusal),
    /// The mission can't be flown by any vehicle.
    Mission(MissionError),
    /// More sensor events came in one step than there is room for.
    TooManyEvents,
    /// The vehicle disarmed itself before it had landed.
    GaveUp,
    /// It hadn't landed in the time that it should take.
    TooLate,
}

impl fmt::Display for FlightError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Vehicle(fault) => write!(f, "the numbers of the vehicle: {fault}"),
            Self::World(error) => write!(f, "the simulation: {error}"),
            Self::Refused(refusal) => write!(f, "the autopilot refused: {refusal}"),
            Self::Mission(error) => write!(f, "the mission: {error}"),
            Self::TooManyEvents => write!(f, "more than {MOST_EVENTS} sensor events came in one step"),
            Self::GaveUp => write!(f, "it gave up"),
            Self::TooLate => write!(f, "it hasn't landed after {:.0} s", LONGEST.as_seconds()),
        }
    }
}

impl core::error::Error for FlightError {}

impl From<ControlFault> for FlightError {
    fn from(fault: ControlFault) -> Self {
        Self::Vehicle(fault)
    }
}

impl From<NavError> for FlightError {
    fn from(error: NavError) -> Self {
        Self::World(error)
    }
}

impl From<MissionError> for FlightError {
    fn from(error: MissionError) -> Self {
        Self::Mission(error)
    }
}

impl From<Refusal> for FlightError {
    fn from(refusal: Refusal) -> Self {
        Self::Refused(refusal)
    }
}

/// One step of the flight, for whoever watches it.
#[derive(Debug)]
pub struct Moment<'a> {
    /// The time of this step, from the start of the simulation.
    pub time: Micros,
    /// What the sensors measured.
    pub events: &'a [SensorEvent],
    /// What the autopilot did with it.
    pub output: &'a CommanderOutput<Motors>,
    /// Where it believes to be, once it is armed.
    pub solution: Option<NavSolution>,
    /// Where it truly is, which the autopilot never sees.
    pub truth: &'a BodyState,
    /// The speed of the vehicle through the air.
    pub airspeed: Velocity,
    /// The true position from the start, in metres to the north, to the east and up.
    pub place: [f64; 3],
}

/// How a flight went. All of it is from the true state.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Summary {
    /// From the arming to the landing, in seconds.
    pub duration_s: f64,
    /// The largest distance from the lines between the corners, over the ground, in metres.
    pub off_the_lines_m: f64,
    /// How far it landed from its start, in metres.
    pub landed_off_m: f64,
    /// How fast it touched the ground, in m/s. If it bounced, that is the hardest contact.
    pub touchdown_m_s: f64,
    /// The part of the flight in which a motor was at its limit, in percent. If that is more than a few, the vehicle is
    /// tuned too fast or too weak.
    pub at_the_limit_percent: f64,
    /// The IMU, if it was noisier than the navigation is told in [`world::ins_config`]. **Find out why before you fly.**
    pub noisy_imu: Option<NoisyImu>,
}

/// Flies the mission once, in the world that `seed` gives. `watch` is shown every step.
///
/// # Errors
///
/// Returns a [`FlightError`] if the vehicle can't fly it.
pub fn fly<F>(
    seed: u64,
    velocity_time: f64,
    make_navigation: F,
    watch: impl FnMut(&Moment<'_>),
) -> Result<Summary, FlightError>
where
    F: Fn(&MeasuredStart) -> Result<Navigation, NavError>,
{
    fly_in(world::standing(seed)?, velocity_time, make_navigation, watch)
}

/// As [`fly`], in a `world` of your own.
///
/// # Errors
///
/// Returns a [`FlightError`] if the vehicle can't fly it. If it was never ready to arm, that says why.
pub fn fly_in<F>(
    mut world: World,
    velocity_time: f64,
    make_navigation: F,
    mut watch: impl FnMut(&Moment<'_>),
) -> Result<Summary, FlightError>
where
    F: Fn(&MeasuredStart) -> Result<Navigation, NavError>,
{
    let mut autopilot = commander(velocity_time, make_navigation)?;
    autopilot.load(mission()?)?;
    let plane = TangentPlane::new(Geodetic::from_ecef(&world.state().position)?);
    let mut record = Record::default();
    let mut ready = Ok(());
    while world.time() < LONGEST {
        // There is no heap, so the list has a fixed length. The first event fills it, and the others replace that.
        let Some(first) = world.next()? else {
            world.advance(Micros(world.time().0.saturating_add(SAMPLE.0)))?;
            continue;
        };
        let mut events = [first; MOST_EVENTS];
        let mut count = 1;
        while let Some(event) = world.next()? {
            *events.get_mut(count).ok_or(FlightError::TooManyEvents)? = event;
            count += 1;
        }
        let events = &events[..count];
        let output = autopilot.step(world.time(), events, &mut |_report| {});
        world.command(&output.actuators)?;
        let position = plane.to_local(&world.state().position).get::<length::meter>();
        let moment = Moment {
            time: world.time(),
            events,
            output: &output,
            solution: autopilot.estimator().map(Estimator::solution),
            truth: world.state(),
            airspeed: world.air()?.velocity.norm(),
            place: [position.x, position.y, -position.z],
        };
        watch(&moment);
        record.add(&moment);
        if let CommanderStatus::Disarmed(disarmed) = &output.status {
            if record.has_flown() {
                return record.summary(disarmed);
            }
            ready = disarmed.ready;
            record.summary.noisy_imu = disarmed.noisy_imu;
            arm_if_ready(&mut autopilot, disarmed)?;
        }
        world.advance(Micros(world.time().0.saturating_add(SAMPLE.0)))?;
        record.touch(&mut world);
    }
    ready.map_err(Refusal::NotReady)?;
    Err(FlightError::TooLate)
}

fn arm_if_ready<F>(autopilot: &mut Autopilot<F>, disarmed: &Disarmed) -> Result<(), Refusal>
where
    F: Fn(&MeasuredStart) -> Result<Navigation, NavError>,
{
    if disarmed.ready.is_ok() {
        autopilot.request(Request::Arm)?;
    }
    Ok(())
}

/// Up, once round the corners, and down.
fn mission() -> Result<Mission, MissionError> {
    let meters = Length::new::<length::meter>;
    let height = meters(HEIGHT_M);
    let [first, second, third, last] = CORNERS_M.map(|[north, east]| MissionItem::Waypoint {
        north: meters(north),
        east: meters(east),
        height,
    });
    let take_off = MissionItem::TakeOff { height };
    Mission::new(&[take_off, first, second, third, last, MissionItem::Land])
}

/// What a [`Summary`] is made of.
#[derive(Default)]
struct Record {
    armed_at: Option<Micros>,
    mode: Option<Mode>,
    steps: f64,
    steps_at_the_limit: f64,
    summary: Summary,
}

impl Record {
    fn add(&mut self, moment: &Moment<'_>) {
        let CommanderStatus::Armed(armed) = &moment.output.status else {
            return;
        };
        let armed_at = *self.armed_at.get_or_insert(moment.time);
        self.mode = Some(armed.stage.mode);
        let [north, east, _] = moment.place;
        self.summary.duration_s = moment.time.as_seconds() - armed_at.as_seconds();
        self.summary.landed_off_m = Vector2::new(north, east).norm();
        if armed.stage.mode == Mode::Mission {
            let distance = distance_from_the_lines([north, east]);
            self.summary.off_the_lines_m = self.summary.off_the_lines_m.max(distance);
        }
        self.steps += 1.0;
        let limit = 0.999 * numbers::MAX_ROTOR_SPEED_RAD_S;
        let is_at_the_limit = |speed: &AngularVelocity| speed.get::<angular_velocity::radian_per_second>() >= limit;
        if moment.output.actuators.iter().any(is_at_the_limit) {
            self.steps_at_the_limit += 1.0;
        }
    }

    /// Takes the speed with which the vehicle has just come down, if it has. If it bounces, the hardest contact counts.
    fn touch(&mut self, world: &mut World) {
        if let Some(touchdown) = world.take_touchdown()
            && self.mode == Some(Mode::Land)
        {
            let speed = touchdown.state.velocity.norm().get::<velocity::meter_per_second>();
            self.summary.touchdown_m_s = self.summary.touchdown_m_s.max(speed);
        }
    }

    fn has_flown(&self) -> bool {
        self.armed_at.is_some()
    }

    fn summary(&self, disarmed: &Disarmed) -> Result<Summary, FlightError> {
        if disarmed.gave_up.is_some() || disarmed.failed.is_some() || self.mode != Some(Mode::Land) {
            return Err(FlightError::GaveUp);
        }
        Ok(Summary {
            at_the_limit_percent: 100.0 * self.steps_at_the_limit / self.steps,
            ..self.summary
        })
    }
}

/// How far a place is from the closest line of the way, over the ground, in metres.
fn distance_from_the_lines(place: [f64; 2]) -> f64 {
    let place = Vector2::from(place);
    let starts = CORNERS_M.iter().cycle().skip(CORNERS_M.len() - 1);
    let distances = starts.zip(&CORNERS_M).map(|(from, to)| {
        let (from, line) = (Vector2::from(*from), Vector2::from(*to) - Vector2::from(*from));
        let along = ((place - from).dot(&line) / line.norm_squared()).clamp(0.0, 1.0);
        (place - from - line * along).norm()
    });
    distances.fold(f64::INFINITY, f64::min)
}

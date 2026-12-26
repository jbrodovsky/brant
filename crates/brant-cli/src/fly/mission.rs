//! Whole missions: from the ground to the ground, by the autopilot's commander.
//!
//! The vehicle stands still until it knows how it is turned and where it is. Then the program at the other end of the
//! [line](super::link) has it armed. The log begins there, because that is where the flight's estimator begins.

use std::cell::Cell;
use std::mem;
use std::rc::Rc;

use brant_flight::{
    Armed, Commander, CommanderConfig, CommanderStatus, CourseLaw, Disarmed, Fences, FromPath, Manoeuvre, Manoeuvres,
    Mission, MissionItem, Mode, MotionLaw, OutsideLimits, PathFollower, Stage, lost_limits,
};
use brant_msgs::message::{OutsideStatus, Solution, Status};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::{Length, Time, Velocity};
use strapdown::uom::si::{length, time, velocity};
use strapdown::{
    Aligner, Alignment, AlignmentConfig, BiasSigmas, Estimator, Geodetic, HealthLimits, InsConfig, MeasurementReport,
    Micros, NavError, Plant, SensorEvent, StartState, TangentPlane, Vec3,
};
use strapdown_physics::{Simulator, Touchdown};

use super::error::{BadEnd, FlightError, FlightPart, Section};
use super::ground_station::{GroundStation, Pace};
use super::imu_failure::ImuFailures;
use super::link::{Link, Locates};
use super::mission_total::MissionTotal;
use super::navigation::{AnyAligner, Navigation, Starts, estimator};
use super::parts::{AnyAttitudeLaw, AnyCourseLaw};
use super::recorder::{Moment, Recorder};
use super::sources::Sources;
use super::summary::{FlightSummary, FlightTotal};
use super::vehicle::{Actuators, SimulatedVehicle};
use super::world::{Outages, Start};
use super::{EXTRA_TIME, SAMPLE, SAMPLES_PER_COMMAND, TIME_FACTOR, events_up_to_sample, world};
use crate::config::{ArmingConfig, EstimatorConfig, FlightConfig, MavlinkConfig, MissionConfig, MissionSource};
use strapdown_cli::log::FlightTruth;
use strapdown_cli::magnetic_field::earth_magnetic_field;

/// How long the vehicle may take until it can be armed. It needs some seconds of fixes for that.
const LONGEST_WAIT: Micros = Micros(120_000_000);
/// How long the vehicle is still there after a flight that a ground station commands.
const GOODBYE: Micros = Micros(5_000_000);
/// How long an aircraft waits on its launcher after it has said that it is ready.
const LAUNCH_AFTER: Micros = Micros(1_000_000);
/// How long a vehicle may do without its airspeed after it has left the ground, until that counts as a failure. An
/// aircraft feels its launch before it is fast enough for its sensor.
const SPEEDS_UP_FOR: Micros = Micros(1_000_000);
/// How high above the start a return is flown at least, in metres.
const RETURN_HEIGHT: f64 = 80.0;
/// How fast a vehicle may touch the ground again right after it has left it, in m/s.
const HOP: f64 = 1.0;
/// About how long a take-off or a landing takes, in seconds. A fixed-wing flies some circles for its landing.
const NEAR_THE_GROUND: f64 = 60.0;

/// Makes the estimator of a flight, and leaves the state that it starts with where it can be read.
type MakeEstimator = Box<dyn Fn(&Starts) -> Result<Navigation, NavError>>;
type AnyCommander<V> =
    Commander<Navigation, AnyCourseLaw, AnyAttitudeLaw, <V as SimulatedVehicle>::Pilot, MakeEstimator, AnyAligner>;

/// Where a vehicle has its mission from, and who arms it.
#[derive(Clone, Copy, Debug)]
pub(super) enum Orders<'a> {
    /// A mission file, which is flown as soon as the vehicle is ready.
    File(&'a MissionSource),
    /// Somebody at a ground station.
    GroundStation(&'a MavlinkConfig),
}

/// Flies as `orders` say, with the parts that `config` names.
pub(super) fn fly<V: SimulatedVehicle>(
    config: &FlightConfig,
    orders: Orders<'_>,
    sources: Sources,
) -> Result<FlightSummary, FlightError> {
    MissionFlight::<V>::prepare(config, orders, sources)?.fly()
}

/// How long the mission should take. That of a ground station isn't known, and counts as none.
pub(super) fn expected<V: SimulatedVehicle>(config: &FlightConfig, orders: Orders<'_>) -> Result<Time, FlightError> {
    let wind = world::mean_wind(&config.source.wind)?;
    let Orders::File(source) = orders else {
        return Ok(Time::default());
    };
    let start = Start::on_the_ground::<V>(&config.source.start)?;
    Ok(duration::<V>(&read(source, start.place)?.0, wind.norm()))
}

/// Refuses what [`fly`] would refuse, and more wind than the vehicle can fly its missions in. Nothing is opened or written.
pub(super) fn check<V: SimulatedVehicle>(config: &FlightConfig, orders: Orders<'_>) -> Result<(), FlightError> {
    let start = Start::on_the_ground::<V>(&config.source.start)?;
    match orders {
        Orders::File(source) => {
            read(source, start.place)?;
        }
        Orders::GroundStation(mavlink) => {
            Pace::new(mavlink.speed)?;
        }
    }
    check_wind::<V>(config, &start)?;
    let world = world::simulator_at_rest::<V>(config, &start, Sources::All)?;
    Outages::new(&config.source)?;
    ImuFailures::new(config)?;
    estimator(
        config,
        &world::estimator_start(world.state(), &start.plane, Sources::All),
    )?;
    commander::<V>(config, &start, Rc::new(Cell::new(None)))?;
    Ok(())
}

/// Refuses a wind against which the vehicle can't keep the speed of its missions at the height of the start.
fn check_wind<V: SimulatedVehicle>(config: &FlightConfig, start: &Start) -> Result<(), FlightError> {
    let section = Section::new("[source.wind]");
    let wind_speed = world::mean_wind(&config.source.wind)?.norm();
    let control = V::control().map_err(|fault| Section::new("[vehicle]").refuse(fault))?;
    let possible = V::speeds(&control, start.place.height(), wind_speed).map_err(|fault| section.refuse(fault))?;
    let speed = V::mission_style().speed;
    if possible.contains(&speed) {
        return Ok(());
    }
    let number = |speed: Velocity| speed.get::<velocity::meter_per_second>();
    Err(section.refuse(format!(
        "missions at {:.1} m/s are beyond the limits of the vehicle against {:.1} m/s",
        number(speed),
        number(wind_speed)
    )))
}

/// The mission in the file of `source`, with its fences. Their corners are measured from `origin`.
fn read(source: &MissionSource, origin: Geodetic) -> Result<(Mission, Fences), FlightError> {
    let file = MissionConfig::read(&source.file)?;
    let refuse = |problem: String| Section::new(&source.file.display().to_string()).refuse(problem);
    let mission = file.mission().map_err(|error| refuse(error.to_string()))?;
    let fences = file.geofences().map_err(|error| refuse(error.to_string()))?;
    let fences = Fences::new(origin, &fences).map_err(|error| refuse(format!("`[[fence]]`: {error}")))?;
    Ok((mission, fences))
}

/// How long `mission` takes, as if the wind were always against the vehicle.
fn duration<V: SimulatedVehicle>(mission: &Mission, wind_speed: Velocity) -> Time {
    let mut place = Vector2::zeros();
    let mut way = 0.0;
    let mut loiters = Time::default();
    let mut returns = false;
    for item in mission.items() {
        match item {
            MissionItem::Waypoint { north, east, .. } => {
                let next = Vector2::new(north.get::<length::meter>(), east.get::<length::meter>());
                way += (next - place).norm();
                place = next;
            }
            MissionItem::Loiter { duration, .. } => loiters += *duration,
            MissionItem::Return => returns = true,
            MissionItem::TakeOff { .. } | MissionItem::Land => {}
        }
    }
    let ways = if returns { 2.0 * way } else { way };
    // An aircraft that the wind carries off flies no mission, but the number has to be one.
    let slowest = Velocity::new::<velocity::meter_per_second>(1.0);
    let speed = V::ground_speed(V::mission_style().speed, wind_speed).max(slowest);
    let near_the_ground = Time::new::<time::second>(2.0 * NEAR_THE_GROUND);
    Length::new::<length::meter>(ways) / speed + loiters + near_the_ground
}

/// A mission that is under way.
struct MissionFlight<V: SimulatedVehicle> {
    world: Simulator<V::Airframe, 4>,
    commander: AnyCommander<V>,
    link: Link,
    /// What has come over the line for the next step.
    from_outside: Vec<SensorEvent>,
    /// Makes the simulated time pass as the real one, for a ground station.
    pace: Option<Pace>,
    is_launched: bool,
    /// When the vehicle said for the last time that it stands on the ground.
    last_on_the_ground: Micros,
    /// Where the estimator of the flight started.
    estimator_start: Rc<Cell<Option<StartState>>>,
    /// Which errors the sensors have.
    sources: Sources,
    outages: Outages,
    imu_failures: ImuFailures,
    recorder: Recorder,
    total: FlightTotal,
    mission: MissionTotal,
    /// Touches the Earth where the vehicle believes that it started. All places of its mission are on it.
    plane: TangentPlane,
    /// How long the mission should take. `None` if a ground station decides that.
    expected: Option<Time>,
    part: FlightPart,
}

impl<V: SimulatedVehicle> MissionFlight<V> {
    /// Makes the parts that `config` asks for. The vehicle stands still.
    fn prepare(config: &FlightConfig, orders: Orders<'_>, sources: Sources) -> Result<Self, FlightError> {
        let wind_speed = world::mean_wind(&config.source.wind)?.norm();
        let start = Start::on_the_ground::<V>(&config.source.start)?;
        let (link, fences, pace, expected) = match orders {
            Orders::File(source) => {
                let (mission, fences) = read(source, start.place)?;
                let expected = duration::<V>(&mission, wind_speed);
                (Link::new(&mission), fences, None, Some(expected))
            }
            Orders::GroundStation(mavlink) => {
                let pace = Pace::new(mavlink.speed)?;
                let ground_station = GroundStation::open(mavlink, config.vehicle.kind)?;
                (
                    Link::to_ground_station(ground_station),
                    Fences::default(),
                    Some(pace),
                    None,
                )
            }
        };
        let world = world::simulator_at_rest::<V>(config, &start, sources)?;
        let outages = Outages::new(&config.source)?;
        let imu_failures = ImuFailures::new(config)?;
        // This refuses the settings of an estimator that can't be made.
        estimator(
            config,
            &world::estimator_start(world.state(), &start.plane, Sources::All),
        )?;
        let estimator_start = Rc::new(Cell::new(None));
        let mut commander = commander::<V>(config, &start, Rc::clone(&estimator_start))?;
        let disarmed = "a vehicle that is disarmed takes any fences";
        commander
            .set_fences(fences)
            .map_err(|_| Section::new("[mission]").refuse(disarmed))?;
        Ok(Self {
            world,
            commander,
            link,
            from_outside: Vec::new(),
            pace,
            is_launched: false,
            last_on_the_ground: Micros(0),
            estimator_start,
            sources,
            outages,
            imu_failures,
            recorder: Recorder::create(&config.output, config.estimator.name())?,
            total: FlightTotal::new(outages.gnss),
            mission: MissionTotal::new(start.plane, V::mission_style().circles, outages.gnss),
            plane: start.plane,
            expected,
            part: FlightPart::OnTheGround,
        })
    }

    /// Flies until the vehicle is disarmed again, and leaves the results in the output folder.
    fn fly(mut self) -> Result<FlightSummary, FlightError> {
        let flown = self.wait_and_fly();
        let summary = self.total.summary(Some(self.mission.summary()));
        match flown {
            Ok(()) => {
                self.recorder.finish()?;
                Ok(summary)
            }
            Err(cause) => Err(FlightError::EndedBadly {
                part: self.part,
                time: self.world.time(),
                cause,
                summary: Box::new(summary),
                log: self.recorder.keep_failed_log().map_err(Box::new),
            }),
        }
    }

    fn wait_and_fly(&mut self) -> Result<(), BadEnd> {
        while self.estimator_start.get().is_none() {
            self.step()?;
            if self.expected.is_some() && self.world.time() >= LONGEST_WAIT {
                return Err(BadEnd::NotReady {
                    reasons: self.link.watch().not_ready(),
                });
            }
        }
        self.begin_log()?;
        let armed_at = self.world.time();
        loop {
            if let CommanderStatus::Disarmed(disarmed) = self.step()? {
                self.say_goodbye()?;
                return how_it_ended(&disarmed);
            }
            let flown = self.world.time().as_time() - armed_at.as_time();
            if let Some(expected) = self.expected {
                let limit = TIME_FACTOR * expected + Time::new::<time::second>(EXTRA_TIME);
                if flown >= limit {
                    return Err(BadEnd::TooLate { expected, limit });
                }
            }
        }
    }

    /// Stays for a moment, so that a ground station sees how the flight has ended.
    fn say_goodbye(&mut self) -> Result<(), BadEnd> {
        if self.pace.is_none() {
            return Ok(());
        }
        // Otherwise it could be armed again, and this program flies once.
        self.link.close();
        let end = Micros(self.world.time().0.saturating_add(GOODBYE.0));
        while self.world.time() < end {
            self.step()?;
        }
        Ok(())
    }

    /// The estimator has just been made, so the log begins.
    fn begin_log(&mut self) -> Result<(), BadEnd> {
        let Some(start) = self.estimator_start.get() else {
            return Ok(());
        };
        self.plane = TangentPlane::new(Geodetic::from_ecef(&start.position)?);
        self.total.begin(start.time);
        self.recorder.start(&start, &self.world.state().position, &[])?;
        Ok(())
    }

    /// Flies until the next sample of the IMU, and lets the commander take one step.
    fn step(&mut self) -> Result<CommanderStatus, BadEnd> {
        let time = Micros(self.world.time().0.saturating_add(SAMPLE.0));
        if let Some(pace) = &mut self.pace {
            pace.wait_until(time);
        }
        self.world.advance(time)?;
        // The sample of the IMU has to be the last one.
        let mut events = mem::take(&mut self.from_outside);
        events.extend(events_up_to_sample(
            &mut self.world,
            self.sources,
            &self.outages,
            &mut self.imu_failures,
        )?);
        let mut reports = Vec::new();
        let output = self.commander.step(time, &events, &mut |report| reports.push(report));
        if let CommanderStatus::Armed(armed) = &output.status {
            self.part = FlightPart::Item(armed.stage.item);
            let said = Status::new(time, &output.status);
            self.record(&events, &reports, armed, &said, &output.actuators)?;
        } else {
            self.add_reports(&[], &reports)?;
        }
        if let CommanderStatus::Disarmed(Disarmed {
            noisy_imu: Some(noisy), ..
        }) = output.status
        {
            self.total.note_noise(noisy);
        }
        self.from_outside = self.link.exchange(time, &output.status, &mut self.commander)?;
        self.launch_if_ready(time)?;
        self.world.command(&V::for_airframe(&output.actuators))?;
        Ok(output.status)
    }

    /// Somebody stands beside the launcher, and goes by what the vehicle said over the line.
    fn launch_if_ready(&mut self, now: Micros) -> Result<(), BadEnd> {
        let has_waited = self.link.watch().takes_off_for(now) >= Some(LAUNCH_AFTER);
        if V::LAUNCH_SPEED.is_some() && has_waited && !self.is_launched {
            self.world.launch()?;
            self.is_launched = true;
        }
        Ok(())
    }

    /// Records what the estimator was given, and what became of the measurements. A disarmed vehicle has only the reports
    /// that its estimator held back until the end.
    fn add_reports(&mut self, events: &[SensorEvent], reports: &[MeasurementReport]) -> Result<(), BadEnd> {
        self.recorder.add_events(events, reports)?;
        for report in reports {
            self.total.add_report(report);
        }
        Ok(())
    }

    /// Notes which parts of the autopilot have failed. On the ground, a reading of the airspeed that makes no sense is no
    /// failure: it is the wind.
    fn add_failures(&mut self, armed: &Armed, now: Micros) {
        if armed.is_on_the_ground {
            self.last_on_the_ground = now;
            return;
        }
        let mut status = armed.autopilot;
        let is_fast_by = Micros(self.last_on_the_ground.0.saturating_add(SPEEDS_UP_FOR.0));
        if now < is_fast_by {
            status.airspeed = status
                .airspeed
                .filter(|failure| failure.since > self.last_on_the_ground);
        }
        self.total.add_status(&status);
        if let Some(estimator) = self.commander.estimator() {
            self.total.add_imus(self.world.time(), estimator);
        }
    }

    /// Records one step of the commander: what it was given, what it did and `said`, and beside it the truth.
    fn record(
        &mut self,
        events: &[SensorEvent],
        reports: &[MeasurementReport],
        armed: &Armed,
        said: &Status,
        actuators: &Actuators<V>,
    ) -> Result<(), BadEnd> {
        self.add_reports(events, reports)?;
        let status = &armed.autopilot;
        self.add_failures(armed, self.world.time());
        if status.without_imu_data > Micros(0) {
            return Err(BadEnd::WithoutImuData {
                missing: status.without_imu_data,
            });
        }
        let Some(estimator) = self.commander.estimator() else {
            return Ok(());
        };
        let state = *self.world.state();
        let truth = FlightTruth {
            time: self.world.time(),
            state,
            airspeed: self.world.air()?.velocity.norm(),
        };
        let height = Geodetic::from_ecef(&state.position)?.height();
        self.mission
            .add(&self.plane, armed, &truth, height)
            .map_err(BadEnd::Leg)?;
        let closest = status.setpoint.map(|setpoint| {
            let point = setpoint.closest;
            // The plot is seen from above, so any height will do.
            let on_the_plane = Vec3::from_si(Vector2::new(point.north.value, point.east.value).push(0.0));
            self.plane.to_ecef(&on_the_plane)
        });
        let moment = Moment {
            truth,
            height,
            solution: estimator.solution(),
            actuators: V::for_log(actuators),
            leg: self.mission.count(),
            setpoint: status.setpoint,
            sources: OutsideStatus::new(truth.time, status),
            status: Some(*said),
            on_the_path: closest,
        };
        self.recorder.add_moment(&moment)?;
        self.total.add_moment(&moment)?;
        if let Some(touchdown) = self.world.take_touchdown() {
            self.touch(&touchdown, &armed.stage)?;
        }
        Ok(())
    }

    /// The vehicle has come down onto the ground while it was in this `stage`.
    fn touch(&mut self, touchdown: &Touchdown, stage: &Stage) -> Result<(), BadEnd> {
        let place = match (stage.mode, stage.manoeuvre) {
            (Mode::Land, Manoeuvre::Land { place }) => Some(place),
            (Mode::Land | Mode::Descend, _) => None,
            // A vehicle that takes off may touch the ground again.
            (Mode::TakeOff, _)
                if touchdown.state.velocity.norm() < Velocity::new::<velocity::meter_per_second>(HOP) =>
            {
                return Ok(());
            }
            _ => {
                return Err(BadEnd::HitTheGround {
                    speed: touchdown.state.velocity.norm(),
                });
            }
        };
        self.mission.touch(touchdown, place);
        Ok(())
    }
}

impl<E, L, A, V, F, G> Locates for Commander<E, L, A, V, F, G>
where
    E: Estimator,
    L: CourseLaw + Clone,
    A: MotionLaw<V::Motion> + Clone,
    V: Manoeuvres + Clone,
    V::Command: FromPath,
    F: Fn(&G::Start) -> Result<E, NavError>,
    G: Aligner,
{
    fn solution(&self) -> Option<Solution> {
        // One that makes no sense can't be sent, and the status says what is wrong.
        match self.estimator() {
            Some(estimator) => Solution::try_from(&estimator.solution()).ok(),
            None => Solution::try_from(&self.start_state()?).ok(),
        }
    }
}

/// Whether the vehicle was disarmed because it had landed.
fn how_it_ended(disarmed: &Disarmed) -> Result<(), BadEnd> {
    if let Some(failure) = disarmed.failed {
        return Err(BadEnd::PartFailed(failure));
    }
    if let Some(doubts) = disarmed.gave_up {
        return Err(BadEnd::GaveUp { doubts: doubts.into() });
    }
    Ok(())
}

/// From when on the vehicle doesn't trust its navigation enough to take off.
fn health_limits(config: &ArmingConfig) -> Result<HealthLimits, FlightError> {
    let section = Section::new("[arming]");
    let limit = |key, metres| section.more_than_zero(key, metres).map(Length::new::<length::meter>);
    Ok(HealthLimits {
        position: limit("position_m", config.position_m)?,
        height: limit("height_m", config.height_m)?,
        ..HealthLimits::default()
    })
}

/// Refuses a limit below the stated noise, which would keep every vehicle on the ground.
fn check_most_imu_noise(config: &ArmingConfig) -> Result<(), FlightError> {
    let section = Section::new("[arming]");
    if section.finite("most_imu_noise", config.most_imu_noise)? < 1.0 {
        return Err(section.refuse("most_imu_noise: it is below 1, and 1 allows no more than the stated noise"));
    }
    Ok(())
}

/// The commander with the parts that `config` asks for. With every arming, the state that the estimator starts with goes
/// to `estimator_start`.
fn commander<V: SimulatedVehicle>(
    config: &FlightConfig,
    start: &Start,
    estimator_start: Rc<Cell<Option<StartState>>>,
) -> Result<AnyCommander<V>, FlightError> {
    let guidance = Section::new("[guidance]");
    let laws = V::path_laws(V::mission_style().speed).map_err(|fault| guidance.refuse(fault))?;
    let follower = PathFollower::new(AnyCourseLaw::new(&config.guidance, &laws)?);
    let attitude_law =
        V::attitude_law(config.controller.kind).map_err(|fault| Section::new("[controller]").refuse(fault))?;
    let vehicle = Section::new("[vehicle]");
    let pilot = V::control().and_then(V::pilot).map_err(|fault| vehicle.refuse(fault))?;

    check_most_imu_noise(&config.arming)?;
    let section = Section::new("[estimator]");
    // The alignment finds the heading with it, also for an estimator that doesn't use the magnetometer in flight.
    let field = earth_magnetic_field(&start.place.to_ecef(), config.source.date);
    let field = field.map_err(|error| Section::new("[source]").refuse(error))?;
    let sigmas = world::start_sigmas();
    let biases = BiasSigmas {
        accel: sigmas.accel_bias,
        gyro: sigmas.gyro_bias,
        baro: sigmas.baro_bias,
        mag: sigmas.mag_bias,
    };
    let settings = config
        .sensors_on_board()
        .estimators(&config.estimator, &config.for_every_imu);
    let align = |settings: &EstimatorConfig| {
        let ins = InsConfig {
            magnetic_field: Some(field),
            ..settings.ins_config()?
        };
        let alignment = AlignmentConfig {
            needs_barometer: settings.baro,
            most_noise: config.arming.most_imu_noise,
            ..AlignmentConfig::new(&ins.noise, biases)
        };
        Alignment::new(ins, alignment)
    };
    let alignments: Result<Vec<_>, _> = settings.iter().map(align).collect();
    let alignment = alignments
        .and_then(AnyAligner::new)
        .map_err(|error| section.refuse(error))?;
    let date = config.source.date;
    let make_estimator: MakeEstimator = Box::new(move |starts| {
        let estimator = Navigation::new(&settings, starts, date)?;
        estimator_start.set(Some(*starts.as_ref()));
        Ok(estimator)
    });
    let settings = CommanderConfig {
        actuators_off: V::actuators_off(),
        samples_per_command: SAMPLES_PER_COMMAND,
        health_limits: health_limits(&config.arming)?,
        lost_limits: lost_limits(),
        return_height: Length::new::<length::meter>(RETURN_HEIGHT),
        outside: OutsideLimits::default(),
    };
    Commander::new(alignment, make_estimator, follower, attitude_law, pilot, settings)
        .map_err(|fault| vehicle.refuse(fault))
}

#[cfg(test)]
mod outside_source;

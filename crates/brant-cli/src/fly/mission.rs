//! Whole missions: from the ground to the ground or from a pier to a pier, by the autopilot's commander.
//!
//! The vehicle stands still until it knows how it is turned and where it is. Then the program at the other end of the
//! [line](super::link) has it armed. The log begins there, because that is where the flight's estimator begins.

use std::cell::RefCell;
use std::mem;
use std::path::PathBuf;
use std::rc::Rc;

use brant::mavlink::{ParameterRefusal, VehicleKind};
use brant::{
    Armed, Commander, CommanderConfig, CommanderStatus, CourseLaw, Disarmed, Fences, FromPath, Geofence, GeofenceError,
    LostLimits, Manoeuvre, Manoeuvres, Mission, MissionItem, Mode, MotionLaw, NavigationFrame, OutsideLimits,
    PathFollower, Stage, Status as AutopilotStatus,
};
use brant_msgs::message::{OutsideStatus, Solution, Status};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::{Angle, Length, Time, Velocity};
use strapdown::uom::si::{length, time, velocity};
use strapdown::{
    Aligner, Alignment, AlignmentConfig, Estimator, Geodetic, HeadingOrigin, HealthLimits, InsConfig,
    MeasurementReport, Micros, NavError, Plant, PositionOrigin, SensorEvent, StartSigmas, StartState, StatedHeading,
    StatedPosition, TangentPlane, Vec3,
};
use strapdown_physics::{BodyState, Touchdown};

use super::error::{BadEnd, FlightError, FlightPart, Section};
use super::film::{self, Film};
use super::ground_station::{GroundStation, Pace};
use super::imu_failure::ImuFailures;
use super::link::{LeavesOut, Link, Locates};
use super::local::{LocalNavigation, LocalSite, bias_sigmas, hide_height};
use super::mission_total::{Medium, MissionTotal};
use super::mission_vehicle::{Hold, MissionVehicle, PilotActuators, World};
use super::navigation::{AnyAligner, EstimatorSetup, Navigation, Starts};
use super::odometry::check_origin;
use super::parts::{AnyCourseLaw, course_law};
use super::recorder::{Moment, Recorder};
use super::sources::{ErrorSource, Sources};
use super::start_uncertainty::{LONGEST_SEARCH, Shown, finds_north, unknown_heading};
use super::summary::{FlightSummary, FlightTotal};
use super::tape::Tape;
use super::trust::limits;
use super::tuning::Tuning;
use super::world::{Outages, Start};
use super::{EXTRA_TIME, SAMPLE, SAMPLES_PER_COMMAND, TIME_FACTOR, events_up_to_sample, signal_recorder, world};
use crate::around::Around;
use crate::config::{
    ArmingConfig, EstimatorConfig, FailsafeConfig, GuidanceConfig, MavlinkConfig, MissionConfig, MissionSource, Output,
    SignalsConfig,
};
use crate::imu_noise::ImuNoiseRecord;
use crate::participation::{Invited, Participation};
use crate::plan::{PlanError, write_mission};
use crate::scene::{FenceVolumes, PlannedPath, SceneRecord};
use crate::signals::SignalRecorder;
use brant::board::Plain as _;
use strapdown_cli::log::FlightTruth;
use strapdown_cli::magnetic_field::earth_magnetic_field;

/// How long the vehicle may take until it can be armed, unless it looks for north. It needs some seconds of fixes for that.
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
type AnyCommander<V> = Commander<
    Navigation,
    AnyCourseLaw,
    <V as MissionVehicle>::Law,
    <V as MissionVehicle>::Pilot,
    MakeEstimator,
    AnyAligner,
>;

/// Where a vehicle has its mission from, and who arms it.
#[derive(Clone, Debug)]
pub(crate) enum Orders<'a> {
    /// A mission file, which is flown as soon as the vehicle is ready.
    File(&'a MissionSource),
    /// A mission planned automatically from `[route]`, written to `mission.toml` in the output folder.
    Planned(std::sync::Arc<MissionConfig>),
    /// Somebody at a ground station, who is told which kind of vehicle it is.
    GroundStation(&'a MavlinkConfig, VehicleKind),
}

/// What a vehicle goes by that needs a `[mission]` or a `[mavlink]`, and hasn't both.
pub(super) fn orders<'a>(
    mission: Option<&'a MissionSource>,
    mavlink: Option<&'a MavlinkConfig>,
    is_local: bool,
    kind: VehicleKind,
) -> Result<Orders<'a>, FlightError> {
    match (mission, mavlink) {
        (Some(mission), None) => Ok(Orders::File(mission)),
        (None, Some(mavlink)) => {
            check_origin(mavlink, is_local)?;
            Ok(Orders::GroundStation(mavlink, kind))
        }
        (Some(_), Some(_)) => {
            Err(Section::new("[mavlink]").refuse("there is a `[mission]` too, and it can have only one or the other"))
        }
        (None, None) => {
            Err(Section::new("[mission]").refuse("name a mission file, or a ground station with `[mavlink]`"))
        }
    }
}

/// Where a vehicle waits for its mission.
///
/// `P` is how the vehicle goes through a mission there.
pub(super) enum Site<P> {
    OnTheEarth(Start, Box<P>),
    /// In a frame that is nowhere on the Earth.
    Local(Box<LocalSite<P>>),
}

impl<P> Site<P> {
    const fn frame(&self) -> NavigationFrame {
        match self {
            Self::OnTheEarth(..) => NavigationFrame::Geodetic,
            Self::Local(_) => NavigationFrame::Local,
        }
    }

    /// Has its origin where the vehicle truly starts.
    const fn plane(&self) -> TangentPlane {
        match self {
            Self::OnTheEarth(start, _) => start.plane,
            Self::Local(site) => site.plane,
        }
    }

    const fn origin(&self) -> FenceOrigin {
        match self {
            Self::OnTheEarth(start, _) => FenceOrigin::At(start.place),
            Self::Local(_) => FenceOrigin::OfTheFrame,
        }
    }
}

/// What the corners of the fences in a mission file are measured from.
#[derive(Clone, Copy, Debug)]
pub(crate) enum FenceOrigin {
    /// The place where the vehicle starts on the Earth.
    At(Geodetic),
    /// The origin of its local frame.
    OfTheFrame,
}

impl FenceOrigin {
    fn fences(self, fences: &[Geofence]) -> Result<Fences, GeofenceError> {
        match self {
            Self::At(place) => Fences::new(place, fences),
            Self::OfTheFrame => Fences::local(fences),
        }
    }
}

/// What a mission needs of its config, whichever command it is for.
pub(super) struct Setup<'a, V: MissionVehicle> {
    /// Where the vehicle waits.
    pub(super) site: Site<V::Pilot>,
    /// The vehicle there, at rest.
    pub(super) world: V::World,
    pub(super) around: Around,
    pub(super) law: V::Law,
    /// Which errors the sensors have.
    pub(super) sources: Sources,
    pub(super) outages: Outages,
    pub(super) imu_failures: ImuFailures,
    /// How fast the wind blows, or for a boat, how fast the water flows.
    pub(super) wind_speed: Velocity,
    pub(super) estimator: EstimatorSetup<'a>,
    pub(super) arming: &'a ArmingConfig,
    pub(super) failsafe: &'a FailsafeConfig,
    /// What of its start something shows it.
    pub(super) shown: Shown,
    /// How far the estimator's start may be from the truth, as it is told.
    pub(super) start_sigmas: StartSigmas,
    pub(super) guidance: &'a GuidanceConfig,
    pub(super) signals: Option<&'a SignalsConfig>,
    pub(super) output: &'a Output,
    /// For the noise of the camera.
    pub(super) seed: u64,
}

/// Flies as `orders` say.
pub(super) fn fly<V: MissionVehicle>(
    setup: Setup<'_, V>,
    orders: Orders<'_>,
    invited: Invited<'_>,
) -> Result<FlightSummary, FlightError> {
    let mut flight = MissionFlight::<V>::prepare(setup, orders)?;
    flight.participation = super::take_part(invited)?;
    flight.fly()
}

/// Flies as `orders` say, and also returns the law by which the vehicle followed its paths and all that its autopilot was
/// given.
pub(super) fn fly_on_tape<V: MissionVehicle>(
    setup: Setup<'_, V>,
    orders: Orders<'_>,
) -> Result<(FlightSummary, Tape), FlightError> {
    let tape = Rc::new(RefCell::new(Tape::default()));
    let mut flight = MissionFlight::<V>::prepare(setup, orders)?;
    tape.borrow_mut().keep_fences(flight.commander.fences());
    flight.tape = Some(Rc::clone(&tape));
    let summary = flight.fly()?;
    Ok((summary, tape.take()))
}

/// What a commander on the Earth is told before a mission, beside what the config says.
pub(super) struct Briefing {
    pub(super) fences: Fences,
    pub(super) law: AnyCourseLaw,
    pub(super) start: ToldStart,
    pub(super) start_sigmas: StartSigmas,
    pub(super) health_limits: HealthLimits,
    pub(super) lost_limits: LostLimits,
}

/// That for what `orders` say, where the vehicle starts on the ground at `start`.
pub(super) fn brief<V: MissionVehicle>(
    setup: &Setup<'_, V>,
    orders: &Orders<'_>,
    start: &Start,
) -> Result<Briefing, FlightError> {
    let fences = match orders {
        Orders::File(source) => read::<V>(source, setup.site.origin())?.1,
        Orders::Planned(mission) => build::<V>("[route]", mission, setup.site.origin())?.1,
        Orders::GroundStation(..) => {
            return Err(Section::new("[mavlink]").refuse("nobody can say twice the same over it: name a mission file"));
        }
    };
    let guidance = Section::new("[guidance]");
    let laws = V::path_laws(setup.speed()).map_err(|fault| guidance.refuse(fault))?;
    let law = course_law(setup.guidance, &laws)?;
    let (start, health_limits, lost_limits) = start_and_limits(setup, start)?;
    Ok(Briefing {
        fences,
        law,
        start,
        start_sigmas: setup.start_sigmas,
        health_limits,
        lost_limits,
    })
}

/// How long the mission should take at this `speed`. That of a ground station isn't known, and counts as none.
pub(super) fn expected<V: MissionVehicle>(
    origin: FenceOrigin,
    speed: Velocity,
    wind_speed: Velocity,
    orders: Orders<'_>,
) -> Result<Time, FlightError> {
    let (mission, _) = match orders {
        Orders::File(source) => read::<V>(source, origin)?,
        Orders::Planned(mission) => build::<V>("[route]", &mission, origin)?,
        Orders::GroundStation(_, _) => return Ok(Time::default()),
    };
    Ok(duration::<V>(&mission, speed, wind_speed))
}

/// Refuses what [`fly`] would refuse. Nothing is opened or written.
pub(super) fn check<V: MissionVehicle>(setup: &Setup<'_, V>, orders: Orders<'_>) -> Result<(), FlightError> {
    match orders {
        Orders::File(source) => {
            read::<V>(source, setup.site.origin())?;
        }
        Orders::Planned(mission) => {
            build::<V>("[route]", &mission, setup.site.origin())?;
        }
        Orders::GroundStation(mavlink, _) => {
            Pace::new(mavlink)?;
            fences_for(mavlink, setup.site.origin(), V::mission_style().medium == Medium::Air)?;
        }
    }
    setup.check_room()?;
    setup.check_estimator()?;
    if let Some(camera) = &setup.estimator.sensors.camera {
        film::camera(camera, &setup.around, setup.seed)?;
    }
    commander(setup, EstimatorStart::default())?;
    Ok(())
}

impl<V: MissionVehicle> Setup<'_, V> {
    /// Refuses surroundings that leave no room for the vehicle where it waits.
    fn check_room(&self) -> Result<(), FlightError> {
        let refuse = |problem| Section::new("[source]").refuse(format!("surroundings: {problem}"));
        let state = self.world.state();
        let height = self
            .site
            .frame()
            .height_of(&state.position)
            .map_err(|error| refuse(error.to_string()))?;
        self.around.touched_by(state, height).map_or(Ok(()), |touched| {
            Err(refuse(format!("the vehicle would touch {touched} at its start")))
        })
    }

    /// Refuses the settings of an estimator that can't be made. In a local frame, the [`commander`] finds the rest of them.
    fn check_estimator(&self) -> Result<(), FlightError> {
        let Site::OnTheEarth(start, _) = &self.site else {
            return self.estimator.check_name();
        };
        let start = world::estimator_start(self.world.state(), &start.plane, Sources::All, self.start_sigmas);
        self.estimator.make(&start).map(|_| ())
    }

    /// The speed of the missions.
    fn speed(&self) -> Velocity {
        match &self.site {
            Site::OnTheEarth(..) => V::mission_style().speed,
            Site::Local(site) => site.style.speed,
        }
    }
}

/// The mission in the file of `source`, with its fences. Their corners and their heights are measured from `origin`.
fn read<V: MissionVehicle>(source: &MissionSource, origin: FenceOrigin) -> Result<(Mission, Fences), FlightError> {
    let file = MissionConfig::read(&source.file)?;
    build::<V>(&source.file.display().to_string(), &file, origin)
}

/// Converts `config` into a [`Mission`] and [`Fences`] measured from `origin`, naming `section` in errors.
fn build<V: MissionVehicle>(
    section: &str,
    config: &MissionConfig,
    origin: FenceOrigin,
) -> Result<(Mission, Fences), FlightError> {
    let mission = config.mission().map_err(|error| Section::new(section).refuse(error))?;
    let flies = V::mission_style().medium == Medium::Air;
    Ok((mission, fences_of(config, section, origin, flies)?))
}

/// The fences and the height limits that the config of a ground station names, if it does.
pub(crate) fn fences_for(mavlink: &MavlinkConfig, origin: FenceOrigin, flies: bool) -> Result<Fences, FlightError> {
    mavlink.fences.as_ref().map_or_else(
        || Ok(Fences::default()),
        |path| fences_of(&MissionConfig::read(path)?, &path.display().to_string(), origin, flies),
    )
}

/// The fences and the height limits of the `file`, naming `section` in errors.
fn fences_of(file: &MissionConfig, section: &str, origin: FenceOrigin, flies: bool) -> Result<Fences, FlightError> {
    let refuse = |problem: String| Section::new(section).refuse(problem);
    let fences = file.geofences().map_err(|error| refuse(error.to_string()))?;
    let fences = origin
        .fences(&fences)
        .map_err(|error| refuse(format!("`[[fence]]`: {error}")))?;
    if file.heights.is_some() && !flies {
        return Err(refuse(
            "`[heights]`: only a vehicle that flies has a height to limit".into(),
        ));
    }
    let heights = file
        .height_limits()
        .map_err(|error| refuse(format!("`[heights]`: {error}")))?;
    Ok(fences.with_height_limits(heights))
}

/// How long `mission` takes at this `speed`, as if the wind were always against the vehicle.
fn duration<V: MissionVehicle>(mission: &Mission, speed: Velocity, wind_speed: Velocity) -> Time {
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
    let speed = V::ground_speed(speed, wind_speed).max(slowest);
    let near_the_ground = Time::new::<time::second>(2.0 * NEAR_THE_GROUND);
    Length::new::<length::meter>(ways) / speed + loiters + near_the_ground
}

/// The log gets the surface of the water so often. A wave of 3 s is then smooth enough for the eye.
const BETWEEN_WATERS: Micros = Micros(200_000);

/// A mission that is under way.
struct MissionFlight<V: MissionVehicle> {
    world: V::World,
    around: Around,
    commander: AnyCommander<V>,
    /// How long it may take until it can be armed.
    longest_wait: Micros,
    /// The law that steers along a leg, which a ground station can tune while the vehicle is disarmed.
    tuning: Tuning,
    link: Link,
    /// What has come over the line for the next step.
    from_outside: Vec<SensorEvent>,
    /// Makes the simulated time pass as the real one, for a ground station.
    pace: Option<Pace>,
    /// Whether nothing holds the vehicle any more.
    is_free: bool,
    /// When the vehicle said for the last time that it stands on the ground.
    last_on_the_ground: Micros,
    /// What the estimator of the flight began with, until the log has it.
    estimator_start: EstimatorStart,
    /// Which errors the sensors have.
    sources: Sources,
    outages: Outages,
    imu_failures: ImuFailures,
    participation: Participation,
    recorder: Recorder,
    signals: Option<SignalRecorder>,
    /// Whether the log has begun.
    has_log: bool,
    film: Option<Film>,
    /// When the log gets the surface of the water again.
    next_water: Micros,
    total: FlightTotal,
    mission: MissionTotal,
    frame: NavigationFrame,
    /// Has its origin where the vehicle believes that it started. All places of its mission are on it.
    plane: TangentPlane,
    /// Whether what shows the position leaves out the height.
    hides_height: bool,
    /// How long the mission should take. `None` if a ground station decides that.
    expected: Option<Time>,
    part: FlightPart,
    /// When the mission was planned from `[route]`, written to `mission.toml` in `output_folder` on completion.
    planned_mission: Option<std::sync::Arc<MissionConfig>>,
    output_folder: PathBuf,
    /// Keeps what the autopilot is given, if somebody wants that.
    tape: Option<Rc<RefCell<Tape>>>,
}

impl<V: MissionVehicle> MissionFlight<V> {
    /// Makes the parts that are left to make. The vehicle stands still.
    fn prepare(setup: Setup<'_, V>, orders: Orders<'_>) -> Result<Self, FlightError> {
        let (link, fences, pace, expected, planned_mission) = match orders {
            Orders::File(source) => {
                let (mission, fences) = read::<V>(source, setup.site.origin())?;
                let expected = duration::<V>(&mission, setup.speed(), setup.wind_speed);
                (Link::new(&mission), fences, None, Some(expected), None)
            }
            Orders::Planned(config) => {
                let (mission, fences) = build::<V>("[route]", &config, setup.site.origin())?;
                let expected = duration::<V>(&mission, setup.speed(), setup.wind_speed);
                (Link::new(&mission), fences, None, Some(expected), Some(config))
            }
            Orders::GroundStation(mavlink, kind) => {
                let pace = Pace::new(mavlink)?;
                let ground_station = GroundStation::open(mavlink, kind)?;
                (
                    Link::to_ground_station(ground_station),
                    fences_for(mavlink, setup.site.origin(), V::mission_style().medium == Medium::Air)?,
                    Some(pace),
                    None,
                    None,
                )
            }
        };
        setup.check_room()?;
        setup.check_estimator()?;
        let estimator_start = EstimatorStart::default();
        let (mut commander, longest_wait) = commander(&setup, Rc::clone(&estimator_start))?;
        let guidance = Section::new("[guidance]");
        let laws = V::path_laws(setup.speed()).map_err(|fault| guidance.refuse(fault))?;
        let tuning = Tuning::new(*setup.guidance, laws);
        let mut link = link;
        if let Some(ground_station) = link.ground_station() {
            let parameters = tuning.parameters()?;
            let refused = ground_station.set_parameters(&parameters);
            refused.map_err(|error| guidance.refuse(error))?;
        }
        let disarmed = "a vehicle that is disarmed takes any fences";
        commander
            .set_fences(fences)
            .map_err(|_| Section::new("[mission]").refuse(disarmed))?;
        let Setup {
            site,
            world,
            around,
            sources,
            outages,
            imu_failures,
            signals,
            output,
            ..
        } = setup;
        let (style, frame, plane) = (V::mission_style(), site.frame(), site.plane());
        let blind = outages.gnss.or(outages.pose);
        let recorder = Recorder::create(setup.output, setup.estimator.config.name(), style.medium, frame)?;
        let film = setup.estimator.sensors.camera.as_ref();
        let film = film.map(|camera| Film::begin(camera, &around, setup.seed, &setup.output.folder));
        Ok(Self {
            world,
            around,
            commander,
            longest_wait,
            tuning,
            link,
            from_outside: Vec::new(),
            pace,
            is_free: V::HOLD == Hold::Nothing,
            last_on_the_ground: Micros(0),
            estimator_start,
            sources,
            outages,
            imu_failures,
            participation: Participation::default(),
            recorder,
            signals: signal_recorder(signals)?,
            has_log: false,
            film: film.transpose()?,
            next_water: Micros(0),
            total: FlightTotal::new(frame, outages.gnss),
            mission: MissionTotal::new(plane, style.medium, style.circles, blind),
            frame,
            plane,
            hides_height: matches!(site, Site::Local(site) if site.hides_height),
            expected,
            part: if V::HOLD == Hold::Mooring {
                FlightPart::Moored
            } else {
                FlightPart::OnTheGround
            },
            planned_mission,
            output_folder: output.folder.clone(),
            tape: None,
        })
    }

    /// Flies until the vehicle is disarmed again, and leaves the results in the output folder.
    fn fly(mut self) -> Result<FlightSummary, FlightError> {
        let flown = self.wait_and_fly();
        let mut summary = self.total.summary(Some(self.mission.summary()));
        summary.extension = self.participation.summary();
        match flown {
            Ok(()) => {
                self.recorder.finish()?;
                if let Some(film) = self.film {
                    film.finish()?;
                }
                if let Some(mission) = &self.planned_mission {
                    write_mission(mission, &self.output_folder.join("mission.toml")).map_err(|error| match error {
                        PlanError::File(file_error) => FlightError::File(file_error),
                        other => Section::new("[route]").refuse(other),
                    })?;
                }
                Ok(summary)
            }
            Err(cause) => Err(FlightError::EndedBadly {
                part: self.part,
                time: self.world.time(),
                cause,
                summary: Box::new(summary),
                log: keep_what_there_is(self.recorder, self.film).map_err(Box::new),
            }),
        }
    }

    fn wait_and_fly(&mut self) -> Result<(), BadEnd> {
        while self.estimator_start.borrow().is_none() {
            self.step()?;
            if self.expected.is_some() && self.world.time() >= self.longest_wait {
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
            match self.step() {
                // The flight itself is over.
                Err(BadEnd::Stopped) => break,
                other => other?,
            };
        }
        Ok(())
    }

    /// Whether somebody wants the flight to end.
    fn is_stopped(&self) -> bool {
        self.pace.as_ref().is_some_and(Pace::is_stopped)
    }

    /// The estimator has just been made, so the log begins.
    fn begin_log(&mut self) -> Result<(), BadEnd> {
        let Some(Begun { start, noise }) = self.estimator_start.take() else {
            return Ok(());
        };
        self.plane = self.frame.plane_at(&start.position)?;
        self.total.begin(start.time);
        self.recorder.start(&start, &self.world.state().position, &[])?;
        self.has_log = true;
        if let Some(tape) = &self.tape {
            tape.borrow_mut().begin(start);
        }
        if let Some(noise) = &noise {
            self.recorder.add_noise(noise)?;
        }
        self.record_scene(start.time)?;
        let items = self.participation.introduce(start.time)?;
        Ok(self.recorder.add_items(&items)?)
    }

    /// Records what is to be drawn once. An armed vehicle takes no other fences and no other mission.
    fn record_scene(&mut self, now: Micros) -> Result<(), BadEnd> {
        let environment = SceneRecord::Environment(self.around.environment());
        self.recorder.add_scene(now, &self.around.plane, &environment)?;
        let fences = self.commander.fences();
        let (volumes, plane) = (FenceVolumes::from(fences), fences.plane().unwrap_or(self.plane));
        if !volumes.are_none() {
            self.recorder.add_scene(now, &plane, &SceneRecord::Fences(volumes))?;
        }
        if let Some(mission) = self.commander.mission() {
            let path = PlannedPath::of(mission);
            let path = match V::mission_style().medium {
                Medium::Air => path,
                Medium::Water => path.at_the_bottom(),
            };
            self.recorder.add_scene(now, &self.plane, &SceneRecord::Mission(path))?;
        }
        Ok(())
    }

    /// Records the water around a boat, if there are waves and it is time for that.
    fn record_water(&mut self, state: &BodyState) -> Result<(), BadEnd> {
        let now = self.world.time();
        if now < self.next_water {
            return Ok(());
        }
        self.next_water = Micros(now.0.saturating_add(BETWEEN_WATERS.0));
        if let Some(surface) = self.around.water_around(state, now)? {
            self.recorder
                .add_scene(now, &self.around.plane, &SceneRecord::Water(surface))?;
        }
        Ok(())
    }

    /// Lets the camera take a picture, if there is one and it is time for that.
    fn record_picture(&mut self, state: &BodyState, height: Length) -> Result<(), BadEnd> {
        let Some(film) = &mut self.film else {
            return Ok(());
        };
        let now = self.world.time();
        if let Some(taken) = film.take(now, state, height, &self.around)? {
            self.recorder
                .add_scene(now, &self.around.plane, &SceneRecord::Camera(taken))?;
        }
        Ok(())
    }

    /// Flies until the next sample of the IMU, and lets the commander take one step.
    fn step(&mut self) -> Result<CommanderStatus, BadEnd> {
        let time = Micros(self.world.time().0.saturating_add(SAMPLE.0));
        if self.pace.as_mut().is_some_and(|pace| pace.wait_until(time)) {
            self.link.drop_what_waits();
        }
        if self.is_stopped() {
            return Err(BadEnd::Stopped);
        }
        if let Some((height, incline)) = self.around.ground_below(&self.world.state().position) {
            self.world.move_ground(height, incline)?;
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
        if self.hides_height {
            events.iter_mut().for_each(hide_height);
        }
        // Only when somebody takes part, so that a flight without an extension does what it always did.
        let solution = if self.participation.is_nobody() {
            None
        } else {
            self.commander.estimator().map(Estimator::solution)
        };
        let items = self
            .participation
            .step_to_imu(time, self.world.state(), solution.as_ref(), &mut events)?;
        if let Some(ranking) = self.participation.take_ranking() {
            self.commander.rank_sources(ranking);
        }
        if self.has_log {
            // Armed or not, and first of all, so that a flight that ends here has them.
            self.recorder.add_items(&items)?;
        }
        let mut reports = Vec::new();
        let output = self.commander.step(time, &events, &mut |report| reports.push(report));
        if let Some(tape) = &self.tape {
            let solution = self.commander.estimator().map(Estimator::solution);
            let actuators = V::for_log(&output.actuators).plain();
            let mut tape = tape.borrow_mut();
            tape.give(time, &events);
            tape.take(time, &output.status, actuators, solution.as_ref());
        }
        if let CommanderStatus::Armed(armed) = &output.status {
            self.part = FlightPart::Item(armed.stage.item);
            let said = brant::msgs::status(time, &output.status);
            self.record(&events, &reports, armed, &said, &output.actuators)?;
            self.record_signals(time)?;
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
        if let Some(tape) = &self.tape {
            tape.borrow_mut().hear(self.link.heard());
        }
        self.tune();
        self.let_go_if_ready(time, &output.status)?;
        self.world.command(&V::for_world(&output.actuators))?;
        Ok(output.status)
    }

    /// Takes the parameters that a ground station wants to set, if the law can work with them and the vehicle is
    /// disarmed. The flight that comes is flown with them. After it, nothing uses them any more.
    fn tune(&mut self) {
        let is_over = self.link.is_closed();
        let Some(ground_station) = self.link.ground_station() else {
            return;
        };
        for wish in ground_station.parameter_wishes() {
            if is_over {
                ground_station.answer_parameter(&wish, Err(ParameterRefusal::NotNow));
                continue;
            }
            let tuning = self.tuning.with(wish.name, f64::from(wish.value));
            let law = tuning.and_then(|tuning| Some((tuning, tuning.law().ok()?)));
            let answer = law.ok_or(ParameterRefusal::Value).and_then(|(tuning, law)| {
                let taken = self.commander.set_course_law(law);
                taken.map(|()| tuning).map_err(|_| ParameterRefusal::NotNow)
            });
            if let Ok(tuning) = answer {
                self.tuning = tuning;
            }
            ground_station.answer_parameter(&wish, answer.map(|_| ()));
        }
    }

    /// Somebody stands beside the launcher, and goes by what the vehicle said over the line. Or on the pier, and sees that the boat
    /// is armed.
    fn let_go_if_ready(&mut self, now: Micros, status: &CommanderStatus) -> Result<(), BadEnd> {
        let is_ready = match V::HOLD {
            Hold::Nothing => false,
            Hold::Launcher => self.link.watch().takes_off_for(now) >= Some(LAUNCH_AFTER),
            Hold::Mooring => matches!(status, CommanderStatus::Armed(_)),
        };
        if is_ready && !self.is_free {
            self.world.launch()?;
            self.is_free = true;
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

    /// Records what is on the wires of the control loops, if somebody asked for that and it is time.
    fn record_signals(&mut self, now: Micros) -> Result<(), BadEnd> {
        let Some(signals) = &mut self.signals else {
            return Ok(());
        };
        let items = signals.step(now, |see| self.commander.each_loop(see));
        Ok(self.recorder.add_items(&items)?)
    }

    /// Records one step of the commander: what it was given, what it did and `said`, and beside it the truth.
    fn record(
        &mut self,
        events: &[SensorEvent],
        reports: &[MeasurementReport],
        armed: &Armed,
        said: &Status,
        actuators: &PilotActuators<V>,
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
        let height = self.frame.height_of(&state.position)?;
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
            sources: self.commander.sources(truth.time, status),
            status: Some(*said),
            on_the_path: closest,
        };
        self.recorder.add_moment(&moment)?;
        self.record_water(&state)?;
        self.record_picture(&state, height)?;
        self.total.add_moment(&moment)?;
        if let Some(touched) = self.around.touched_by(&state, height) {
            return Err(BadEnd::RanInto(touched));
        }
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
    E: LeavesOut,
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
            Some(estimator) => brant::msgs::solution(&estimator.solution(), self.frame()).ok(),
            None => brant::msgs::solution_at_start(&self.start_state()?, self.frame()).ok(),
        }
    }

    fn sources(&self, now: Micros, status: &AutopilotStatus) -> OutsideStatus {
        let left_out = self.estimator().map(LeavesOut::receivers_left_out);
        brant::msgs::outside_status(now, status).with_receivers_left_out(left_out.unwrap_or_default())
    }
}

/// Keeps the log and the pictures of a flight that failed, and says where the log is.
fn keep_what_there_is(recorder: Recorder, film: Option<Film>) -> Result<PathBuf, FlightError> {
    let log = recorder.keep_failed_log()?;
    if let Some(film) = film {
        film.keep_failed()?;
    }
    Ok(log)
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

/// Refuses a limit below the stated noise, which would keep every vehicle on the ground.
fn check_most_imu_noise(config: &ArmingConfig) -> Result<(), FlightError> {
    let section = Section::new("[arming]");
    if section.finite("most_imu_noise", config.most_noise())? < 1.0 {
        return Err(section.refuse("most_imu_noise: it is below 1, and 1 allows no more than the stated noise"));
    }
    Ok(())
}

/// What an estimator began with.
struct Begun {
    start: StartState,
    /// The noise of the IMUs that it was told. `None` in a local frame, where it is the stated one.
    noise: Option<ImuNoiseRecord>,
}

/// What the newest estimator began with, for whoever begins the log.
type EstimatorStart = Rc<RefCell<Option<Begun>>>;

/// What of a commander isn't the same on the Earth and in a local frame.
struct FrameParts<P> {
    pilot: P,
    alignment: AnyAligner,
    make_estimator: MakeEstimator,
    /// Whether its heading comes from the rotation of the Earth, and gets better while it stands.
    looks_for_north: bool,
    health_limits: HealthLimits,
    lost_limits: LostLimits,
    return_height: Length,
    outside: OutsideLimits,
}

/// The commander with the parts that `setup` asks for, and how long it may take until it can be armed. With every arming, the state that the estimator starts with goes
/// to `estimator_start`.
fn commander<V: MissionVehicle>(
    setup: &Setup<'_, V>,
    estimator_start: EstimatorStart,
) -> Result<(AnyCommander<V>, Micros), FlightError> {
    let guidance = Section::new("[guidance]");
    let laws = V::path_laws(setup.speed()).map_err(|fault| guidance.refuse(fault))?;
    let follower = PathFollower::new(course_law(setup.guidance, &laws)?);
    let parts = match &setup.site {
        Site::OnTheEarth(start, pilot) => parts_on_the_earth(setup, start, pilot, estimator_start)?,
        Site::Local(site) => parts_in_a_local_frame(setup, site, estimator_start)?,
    };
    let settings = CommanderConfig {
        frame: setup.site.frame(),
        actuators_off: V::actuators_off(),
        samples_per_command: SAMPLES_PER_COMMAND,
        health_limits: parts.health_limits,
        lost_limits: parts.lost_limits,
        return_height: parts.return_height,
        outside: parts.outside,
    };
    let (alignment, make_estimator, pilot) = (parts.alignment, parts.make_estimator, parts.pilot);
    let mut commander = Commander::new(alignment, make_estimator, follower, setup.law.clone(), pilot, settings)
        .map_err(|fault| Section::new("[vehicle]").refuse(fault))?;
    commander.wait_for_heading(parts.looks_for_north);
    if let Site::Local(site) = &setup.site {
        commander.go_without_sources(!site.has_sources);
    }
    let longest_wait = if parts.looks_for_north {
        LONGEST_SEARCH
    } else {
        LONGEST_WAIT
    };
    Ok((commander, longest_wait))
}

/// Where a vehicle on the Earth has its start from: from its sensors, or else from whoever puts it there.
pub(super) struct ToldStart {
    pub(super) position_from: PositionOrigin,
    pub(super) heading_from: HeadingOrigin,
}

impl ToldStart {
    /// What it is told is wrong by as much as an estimator's start [in the air](world::estimator_start). A heading that nobody knows is
    /// wrong by its standard deviation as well.
    ///
    /// Nobody has to tell it a heading if its IMU `finds_north`.
    fn new<V: MissionVehicle>(setup: &Setup<'_, V>, plane: &TangentPlane, finds_north: bool) -> Self {
        let sigmas = setup.start_sigmas;
        let start = world::estimator_start(setup.world.state(), plane, setup.sources, sigmas);
        let heading = (plane.axes().inverse() * start.attitude).roll_pitch_heading().heading;
        let is_unknown = sigmas.heading >= unknown_heading() && setup.sources.has(ErrorSource::Start);
        let error = if is_unknown { sigmas.heading } else { Angle::default() };
        let position_from = Geodetic::from_ecef(&start.position)
            .ok()
            .filter(|_| !setup.shown.position)
            .map_or(PositionOrigin::Gnss, |place| {
                PositionOrigin::Stated(StatedPosition {
                    place,
                    sigma: sigmas.position,
                })
            });
        let heading_from = if setup.shown.heading {
            HeadingOrigin::Magnetometer
        } else if finds_north && sigmas.heading >= unknown_heading() {
            HeadingOrigin::EarthRate
        } else {
            HeadingOrigin::Stated(StatedHeading {
                heading: heading + error,
                sigma: sigmas.heading,
            })
        };
        Self {
            position_from,
            heading_from,
        }
    }
}

/// What a vehicle on the Earth is told of its start, and how uncertain it may be there and in flight.
fn start_and_limits<V: MissionVehicle>(
    setup: &Setup<'_, V>,
    start: &Start,
) -> Result<(ToldStart, HealthLimits, LostLimits), FlightError> {
    let section = Section::new("[estimator]");
    let settings = setup.estimator.settings();
    let noises: Result<Vec<_>, _> = settings.iter().map(|imu| Ok(imu.ins_config()?.noise)).collect();
    let noises = noises.map_err(|error: NavError| section.refuse(error))?;
    let gyro_bias = setup.start_sigmas.gyro_bias;
    let latitude = start.place.latitude();
    let (health_limits, lost_limits) = limits(setup.arming, setup.failsafe, (HealthLimits::default(), V::lost()))?;
    let most_heading = health_limits.heading;
    let all_find_north = noises
        .iter()
        .all(|noise| finds_north(noise, gyro_bias, latitude, most_heading));
    let told = ToldStart::new(setup, &start.plane, all_find_north);
    Ok((told, health_limits, lost_limits))
}

fn parts_on_the_earth<V: MissionVehicle>(
    setup: &Setup<'_, V>,
    start: &Start,
    pilot: &V::Pilot,
    estimator_start: EstimatorStart,
) -> Result<FrameParts<V::Pilot>, FlightError> {
    check_most_imu_noise(setup.arming)?;
    setup.estimator.check_scheme()?;
    let section = Section::new("[estimator]");
    // The alignment finds the heading with it, also for an estimator that doesn't use the magnetometer in flight.
    let field = earth_magnetic_field(&start.place.to_ecef(), world::date(setup.estimator.date)?);
    let field = field.map_err(|error| Section::new("[source]").refuse(error))?;
    let settings = setup.estimator.settings();
    let (told, health_limits, lost_limits) = start_and_limits(setup, start)?;
    let align = |settings: &EstimatorConfig| {
        let ins = InsConfig {
            magnetic_field: Some(field),
            ..settings.ins_config()?
        };
        let alignment = AlignmentConfig {
            needs_barometer: settings.baro,
            most_noise: setup.arming.most_noise(),
            position_from: told.position_from,
            heading_from: told.heading_from,
            ..AlignmentConfig::new(&ins.noise, bias_sigmas(&setup.start_sigmas))
        };
        Alignment::new(ins, alignment)
    };
    let alignments: Result<Vec<_>, _> = settings.iter().map(align).collect();
    let alignment = alignments
        .and_then(AnyAligner::new)
        .map_err(|error| section.refuse(error))?;
    let date = setup.estimator.date;
    let make_estimator: MakeEstimator = Box::new(move |starts| {
        let estimator = Navigation::new(&settings, starts, date)?;
        estimator_start.replace(Some(Begun {
            start: *starts.as_ref(),
            noise: Some(starts.noise(&settings)?),
        }));
        Ok(estimator)
    });
    Ok(FrameParts {
        pilot: pilot.clone(),
        alignment,
        make_estimator,
        looks_for_north: told.heading_from == HeadingOrigin::EarthRate,
        health_limits,
        lost_limits,
        return_height: Length::new::<length::meter>(RETURN_HEIGHT),
        outside: setup.estimator.outside(),
    })
}

/// The estimator of the vehicle that waits as `setup` says, from nearly the state that it is in.
pub(super) fn estimator_at_rest<V: MissionVehicle>(setup: &Setup<'_, V>) -> Result<Navigation, FlightError> {
    let start = world::estimator_start(
        setup.world.state(),
        &setup.site.plane(),
        Sources::All,
        setup.start_sigmas,
    );
    match &setup.site {
        Site::OnTheEarth(..) => setup.estimator.make(&start),
        Site::Local(site) => {
            let parts = parts_in_a_local_frame(setup, site, Rc::default())?;
            (parts.make_estimator)(&Starts::alike(&start, 1)).map_err(|error| Section::new("[estimator]").refuse(error))
        }
    }
}

/// The alignment in a local frame doesn't measure the noise of the IMU, so the limit of it can't do what somebody wants who sets it.
fn check_noise_is_stated(config: &ArmingConfig) -> Result<(), FlightError> {
    if config.most_imu_noise.is_none() {
        return Ok(());
    }
    let problem = "most_imu_noise: a vehicle in a local frame doesn't measure the noise of its IMU. Remove this, and state the \
                   noise in `[estimator]`";
    Err(Section::new("[arming]").refuse(problem))
}

fn parts_in_a_local_frame<V: MissionVehicle>(
    setup: &Setup<'_, V>,
    site: &LocalSite<V::Pilot>,
    estimator_start: EstimatorStart,
) -> Result<FrameParts<V::Pilot>, FlightError> {
    let style = &site.style;
    let noise = LocalNavigation::noise(setup.estimator.config)?;
    let alignment = site
        .alignment(&noise, bias_sigmas(&setup.start_sigmas))
        .map_err(|error| Section::new("[estimator]").refuse(error))?;
    let navigation = style.navigation;
    let make_estimator: MakeEstimator = Box::new(move |starts| {
        let start = starts.as_ref();
        let navigation = match navigation {
            LocalNavigation::AboveFloor(floor) => {
                Navigation::Local(Box::new(LocalNavigation::above(floor, noise, start)?))
            }
            LocalNavigation::OnWater => Navigation::Planar(Box::new(LocalNavigation::on_water(start)?)),
        };
        estimator_start.replace(Some(Begun {
            start: *start,
            noise: None,
        }));
        Ok(navigation)
    });
    check_noise_is_stated(setup.arming)?;
    let (health_limits, lost_limits) = limits(setup.arming, setup.failsafe, (style.health, style.lost))?;
    Ok(FrameParts {
        pilot: style.pilot.clone(),
        alignment: AnyAligner::Local(Box::new(alignment)),
        make_estimator,
        looks_for_north: false,
        health_limits,
        lost_limits,
        return_height: style.return_height,
        // The fixes of the cameras are better than those that the default is for.
        outside: OutsideLimits {
            position: Length::new::<length::centimeter>(1.0),
            ..OutsideLimits::default()
        },
    })
}

#[cfg(test)]
mod by_hand;
#[cfg(test)]
mod outside_source;

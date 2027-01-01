//! Flights in the simulator: an autopilot of the parts that a [`FlightConfig`] names, against a simulated world.
//!
//! [`run`] flies along the legs of the config, one after the other, or through a whole mission from the ground to the
//! ground. It says how close the vehicle stayed to its way and how well its estimator knew where it was. In the output
//! folder it writes:
//!
//! - `flight.mcap`, a [log](strapdown_cli::log) with everything that the estimator was given, its solutions and reports, and
//!   beside them the truth, the actuators, what the path asked for and what the vehicle was doing. A [replay](mod@strapdown_cli::replay) of it with the same
//!   estimator gives the same solutions and reports, bit for bit, unless an [extension](crate::extension) gave an order of the
//!   sources of positions.
//! - `track.svg`, a plot of the path, the true track, the estimated one and the fixes from above.
//! - `height-airspeed.svg`, a plot of the height and the airspeed over time.
//!
//! All three have temporary names, `<name>.partial` or `<name>.partial-1` and so on, until the flight has come to the end
//! of its way. A flight that ends badly removes them, and leaves the output of an older one as it was. Its log is
//! kept as **`failed-flight.mcap`**, because it shows what went wrong, and the error has the summary up to there.
//!
//! With `[mavlink]` in the config, a ground station plans the mission and commands the vehicle. The flight then takes as
//! long as it takes, and [`run`] returns after its landing. The log has the positions from outside that it was given.
//!
//! The same config gives the same files, bit for bit, on the same machine, unless a ground station commands. On another
//! platform, the last bits may differ, because `num-traits` takes its functions from the system there.

mod abilities;
pub(crate) mod boat;
mod error;
mod film;
mod flight_record;
mod gains;
mod gnss_drift;
mod ground_station;
mod imu_failure;
mod legs;
mod limits;
mod link;
mod local;
pub(crate) mod loops;
#[cfg(test)]
mod made_up;
mod mission;
mod mission_total;
mod mission_vehicle;
mod navigation;
mod odometry;
mod parts;
mod recorder;
mod room;
pub(crate) mod sensors;
mod sources;
mod start_uncertainty;
mod summary;
mod tape;
pub(crate) mod timing;
mod trust;
mod tuning;
mod vehicle;
mod world;

use std::mem;

use brant::{Autopilot, AutopilotConfig, NavigationFrame, Output, PathFollower};
use strapdown::uom::si::f64::{Length, Time, Velocity};
use strapdown::uom::si::{time, velocity};
use strapdown::{
    Estimator, Geodetic, LinearVelocity, MeasurementReport, Micros, NavError, Ned, Plant, SensorEvent, SensorSample,
    SensorSource, TangentPlane, Vec3,
};
use strapdown_physics::{Multirotor, Simulator};

use crate::around::Around;
use crate::config::{
    FailsafeConfig, FlightConfig, FlightSource, FlightVehicleConfig, MavlinkConfig, Output as OutputConfig,
    RouteConfig, RoutePlanConfig, RouteStartConfig, SignalsConfig, StartConfig, VehicleConfig, VehicleKind,
};
use crate::extension::{Extension, RunKind, RunStart, Table};
use crate::participation::{Guest, Invited, Participation};
use crate::plan::{PlanError, plan_mission};
use crate::scene::{Environment, SceneRecord};
use crate::signals::SignalRecorder;
use brant::world::Surroundings;
use strapdown_cli::log::FlightTruth;

pub use crate::size::Size;
pub(crate) use abilities::{Abilities, mission_style};
pub use error::{BadEnd, FlightError, FlightPart};
pub(crate) use film::FOLDERS as PICTURE_FOLDERS;
pub use flight_record::{ActuatorSettings, FlightRecord};
pub use imu_failure::ImuFailures;
pub(crate) use mission_total::what_it_does;
pub use mission_total::{Medium, MissionSummary, StageSummary, TouchdownSummary};
pub(crate) use recorder::{file_names, outputs};
pub use sources::ErrorSource;
pub(crate) use sources::Sources;
pub(crate) use summary::kind_name;
pub use summary::{
    FlightSummary, ImuSwitch, LegSummary, MeasurementSummary, NavigationError, OutageSummary, PartFailure,
    ReceiverLeftOut,
};
pub use tape::Recorded;
pub(crate) use trust::limits_of_a_robot;
pub(crate) use world::Outages;

pub(crate) use ground_station::{GroundStation, Pace};
pub(crate) use link::Link;
pub(crate) use mission::{FenceOrigin, fences_for};
pub(crate) use odometry::check_origin;

use error::Section;
use legs::PlannedLeg;
use link::LeavesOut as _;
pub(crate) use mission::Orders;
use mission::{Setup, Site};
use navigation::{EstimatorSetup, Navigation};
use parts::{AnyAttitudeLaw, AnyCourseLaw};
use recorder::{Moment, Recorder};
use start_uncertainty::Shown;
use summary::FlightTotal;
use vehicle::{Actuators, Aerosonde, SimulatedVehicle, X500};
use world::{SimulatorFields, Start, simulator_source};

/// The time from one sample of the IMU to the next, which is also that from one step of the autopilot to the next.
const SAMPLE: Micros = Micros(4_000);
/// With this, the path and the vehicle's command are worked out 50 times per second.
const SAMPLES_PER_COMMAND: u32 = 5;

/// A flight may take this many times as long as its legs take at their speeds, and [`EXTRA_TIME`] more.
const TIME_FACTOR: f64 = 2.0;
/// In seconds. It is for the turn from one leg into the next.
const EXTRA_TIME: f64 = 30.0;

/// The longest flight that [`warning`] says nothing of, in hours.
const SHORT_FLIGHT: f64 = 1.0;

/// Flies as `config` says, and writes the results to its output folder. See the [module](self) for what these are.
///
/// # Errors
///
/// Returns a [`FlightError`]. Before the first step, that is if a setting can't be used, if the vehicle can't fly a leg
/// as fast, as tightly or as steeply as the config says, or if the output can't be made. The message names the key.
/// After it, that is a [`FlightError::EndedBadly`] if the vehicle doesn't come to the end of its legs in twice the time
/// that these should take, or if the simulation fails. Then the log is kept, and the error has the summary up to there.
///
/// # Examples
///
/// ```no_run
/// use std::path::Path;
///
/// use brant_cli::config::FlightConfig;
/// use brant_cli::fly::{FlightError, run};
///
/// let config = FlightConfig::read(Path::new("examples/multirotor.toml"))?;
/// println!("{}", run(&config)?);
/// # Ok::<(), FlightError>(())
/// ```
pub fn run(config: &FlightConfig) -> Result<FlightSummary, FlightError> {
    let orders = orders_of(config)?;
    run_with(config, Sources::All, orders, None)
}

/// Flies as [`run`] does and calls `warn` before a long simulation.
///
/// # Errors
///
/// Returns a [`FlightError`] if the flight can't be prepared or completed.
pub fn run_with_warning(config: &FlightConfig, warn: impl FnOnce(&str)) -> Result<FlightSummary, FlightError> {
    let orders = orders_of(config)?;
    if let Some(text) = warning_with(config, orders.clone())? {
        warn(&text);
    }
    run_with(config, Sources::All, orders, None)
}

/// [`run`], with an [extension](crate::extension) that takes part. `table` is what the config file has for it, and
/// [`FlightConfig::read_extended`] reads both.
///
/// # Errors
///
/// Those of [`run`]. It is also a [`FlightError::Setting`] if the extension can't use its `table`, and a
/// [`BadEnd::Extension`] if it can't go on.
pub fn run_extended(
    config: &FlightConfig,
    extension: &dyn Extension,
    table: Table,
) -> Result<FlightSummary, FlightError> {
    let guest = Guest { extension, table };
    run_with(config, Sources::All, orders_of(config)?, Some(&guest))
}

/// Asks the `guest` to take part in the flight of `config`, if there is one.
fn invite<'a>(config: &FlightConfig, sources: Sources, guest: Option<&Guest<'a>>) -> Result<Invited<'a>, FlightError> {
    let Some(guest) = guest else {
        return Ok(Invited::default());
    };
    let source = simulator_source(&config.source)?;
    let plane = match &config.local_frame {
        Some(_) => TangentPlane::local(),
        None => Start::of_the_flight(&start_of(config, &source)?)?.plane,
    };
    let start = RunStart {
        kind: RunKind::Flight,
        seed: source.seed,
        plane,
        has_errors: sources.has(ErrorSource::Extension),
    };
    Ok(Invited::new(guest, start))
}

/// Lets who is `invited` begin. That is for when the run is prepared, and nothing but the extension can refuse it any more.
fn take_part(invited: Invited<'_>) -> Result<Participation, FlightError> {
    invited
        .begin()
        .map_err(|(name, cause)| Section::new(&format!("[{name}]")).refuse(cause))
}

/// [`run`], with only these `sources` of errors, the mission already chosen, and a `guest` that takes part.
pub(crate) fn run_with(
    config: &FlightConfig,
    sources: Sources,
    orders: Option<Orders<'_>>,
    guest: Option<&Guest<'_>>,
) -> Result<FlightSummary, FlightError> {
    run_as(config, sources, orders, invite(config, sources, guest)?)
}

fn run_as(
    config: &FlightConfig,
    sources: Sources,
    orders: Option<Orders<'_>>,
    invited: Invited<'_>,
) -> Result<FlightSummary, FlightError> {
    if let Some(frame) = &config.local_frame {
        return room::fly(config, frame, sources, invited);
    }
    match config.vehicle.kind() {
        VehicleKind::Multirotor => fly::<X500>(config, sources, orders, invited),
        VehicleKind::FixedWing => fly::<Aerosonde>(config, sources, orders, invited),
    }
}

/// [`run`] for a mission, which also keeps all that the autopilot is given, for a microcontroller that flies on the same.
///
/// The crate `brant-board` uses it, which compares a chip with a desktop computer.
///
/// # Errors
///
/// As [`run`]. It is also an error if the config has something that the program for the chip can't do.
pub fn run_on_tape(config: &FlightConfig) -> Result<(FlightSummary, Recorded), FlightError> {
    if config.local_frame.is_some() {
        return Err(
            Section::new("[navigation]").refuse("the program for a board flies on the Earth, and not in a room")
        );
    }
    let Some(orders) = orders_of(config)? else {
        let problem = "the program for a board flies from the ground to the ground, so name a mission file";
        return Err(Section::new("[mission]").refuse(problem));
    };
    match config.vehicle.kind() {
        VehicleKind::Multirotor => fly_on_tape::<X500>(config, orders),
        VehicleKind::FixedWing => fly_on_tape::<Aerosonde>(config, orders),
    }
}

fn fly_on_tape<V: SimulatedVehicle>(
    config: &FlightConfig,
    orders: Orders<'_>,
) -> Result<(FlightSummary, Recorded), FlightError> {
    let source = simulator_source(&config.source)?;
    let start = Start::on_the_ground::<V>(&start_of(config, &source)?)?;
    let setup = mission_setup::<V>(config, &source, Sources::All)?;
    let briefing = mission::brief(&setup, &orders, &start)?;
    let settings = tape::settings(config, &start, &briefing)?;
    let (summary, tape) = mission::fly_on_tape(setup, orders)?;
    Ok((summary, tape.finish(settings, config)?))
}

/// The simulated world of `config` before a mission: its x500 stands on the ground with its rotors off, in the same wind
/// and with the same sensor errors that [`run`] gives it.
///
/// It is for a program that lets another autopilot fly the same mission, and brings its own way of steering. Its
/// sensors measure all the time: leaving out what comes in an outage is up to that program. For IMUs that fail, it has
/// [`ImuFailures`].
///
/// # Errors
///
/// Returns a [`FlightError`] if the vehicle isn't the multirotor, or if a setting of `[source]` can't be used.
pub fn multirotor_on_the_ground(config: &FlightConfig) -> Result<Simulator<Multirotor, 4>, FlightError> {
    if config.vehicle.kind() != VehicleKind::Multirotor {
        return Err(Section::new("[vehicle]").refuse("kind: it has to be the multirotor"));
    }
    if config.local_frame.is_some() {
        return Err(Section::new("[navigation]").refuse("this flight has to be on the Earth"));
    }
    let source = simulator_source(&config.source)?;
    let start = Start::on_the_ground::<X500>(&world::stated(source.start, || false)?)?;
    world::standing::<X500>(&config.sensors_on_board(), &source, &start, Sources::All)
}

/// How long the flight of `config` will be and how large its log gets, if it takes more than an hour of simulated time.
///
/// Nothing flies, and nothing is written. Returns `Ok(None)` when `config` replays a recording or records hardware.
///
/// # Errors
///
/// Returns a [`FlightError`] if a setting of the start, the wind, the legs or the guidance can't be used.
pub fn warning(config: &FlightConfig) -> Result<Option<String>, FlightError> {
    if !matches!(config.source, FlightSource::Simulator { .. }) {
        return Ok(None);
    }
    warning_with(config, orders_of(config)?)
}

fn warning_with(config: &FlightConfig, orders: Option<Orders<'_>>) -> Result<Option<String>, FlightError> {
    let expected = match (config.vehicle.kind(), &config.local_frame) {
        (_, Some(_)) => room::expected(config)?,
        (VehicleKind::Multirotor, None) => expected::<X500>(config, orders)?,
        (VehicleKind::FixedWing, None) => expected::<Aerosonde>(config, orders)?,
    };
    let warnings = [
        config
            .local_frame
            .as_ref()
            .and_then(|frame| room::height_warning(config, frame)),
        no_position_warning(config),
        no_height_warning(config).map(str::to_owned),
        warning_for("flight", expected, &config.output),
    ];
    let warnings: Vec<_> = warnings.into_iter().flatten().collect();
    Ok((!warnings.is_empty()).then(|| warnings.join(". Also, ")))
}

/// What to say of something that takes `expected`, if that is long. `what` is its name.
fn warning_for(what: &str, expected: Time, output: &OutputConfig) -> Option<String> {
    let hours = expected.get::<time::hour>();
    let gigabytes = log_bytes(expected, output.solution_interval_s) / 1e9;
    (hours > SHORT_FLIGHT).then(|| {
        format!(
            "the {what} takes about {hours:.1} hours of simulated time, and its log will have about {gigabytes:.1} GB"
        )
    })
}

/// Whether the vehicle can fly as `config` says, as far as that can be told before the start.
///
/// It makes all parts of the flight, but nothing flies, no file is written, and no port is opened. The section `[output]` isn't checked.
///
/// # Errors
///
/// Returns a [`FlightError`] if a setting can't be used, if the mission file can't be read, or if the vehicle can't fly a
/// leg. The message names the section. It is also one if the wind is beyond the limits of the vehicle for its missions.
/// [`run`] doesn't refuse that, and such a flight can still go well.
pub fn check(config: &FlightConfig) -> Result<(), FlightError> {
    let orders = orders_of(config)?;
    check_with(config, orders)
}

pub(crate) fn check_with(config: &FlightConfig, orders: Option<Orders<'_>>) -> Result<(), FlightError> {
    if let Some(frame) = &config.local_frame {
        return room::check(config, frame);
    }
    match config.vehicle.kind() {
        VehicleKind::Multirotor => check_for::<X500>(config, orders),
        VehicleKind::FixedWing => check_for::<Aerosonde>(config, orders),
    }
}

fn start_of(config: &FlightConfig, source: &SimulatorFields<'_>) -> Result<StartConfig, FlightError> {
    world::stated(source.start, || room::would_do_for(config))
}

pub(crate) fn check_start_on_the_earth(config: &FlightConfig) -> Result<(), FlightError> {
    if config.local_frame.is_none() {
        world::stated(simulator_source(&config.source)?.start, || false)?;
    }
    Ok(())
}

fn check_for<V: SimulatedVehicle>(config: &FlightConfig, orders: Option<Orders<'_>>) -> Result<(), FlightError> {
    let source = simulator_source(&config.source)?;
    if let Some(orders) = orders {
        let setup = mission_setup::<V>(config, &source, Sources::All)?;
        let start = Start::on_the_ground::<V>(&start_of(config, &source)?)?;
        check_wind::<V>(&config.vehicle, &source, start.place.height(), V::mission_style().speed)?;
        return mission::check(&setup, orders);
    }
    let plan = Plan::<V>::new(config, &source)?;
    V::attitude_law(config)?;
    let steady_flight = V::steady_flight(&plan.control, plan.start.course, plan.start.speed, plan.wind);
    let world = world::simulator(config, &source, &plan.start, &steady_flight, Sources::All)?;
    EstimatorSetup::of(config, source.date).make(&world::estimator_start(
        world.state(),
        &plan.start.plane,
        Sources::All,
        start_uncertainty::in_the_air(&config.start_uncertainty)?,
    ))?;
    Outages::of(&source, config.sensors_on_board().receivers())?;
    ImuFailures::new(config)?;
    Ok(())
}

/// How long the flight of `config` should take.
fn expected<V: SimulatedVehicle>(config: &FlightConfig, orders: Option<Orders<'_>>) -> Result<Time, FlightError> {
    let source = simulator_source(&config.source)?;
    match orders {
        Some(orders) => {
            let start = Start::on_the_ground::<V>(&start_of(config, &source)?)?;
            let (origin, speed) = (FenceOrigin::At(start.place), V::mission_style().speed);
            mission::expected::<V>(origin, speed, world::mean_wind(&source.wind)?.norm(), orders)
        }
        None => Ok(Plan::<V>::new(config, &source)?.expected),
    }
}

/// Where the vehicle has its mission from, if it flies no legs.
pub(crate) fn orders_of(config: &FlightConfig) -> Result<Option<Orders<'_>>, FlightError> {
    let source = simulator_source(&config.source)?;
    if config.local_frame.is_some() {
        return Ok(Some(room::orders_of(config)?));
    }
    let either = "and a flight has one or the other";
    if config.mission.is_some() && !config.leg.is_empty() {
        return Err(Section::new("[mission]").refuse(format!("there is a `[[leg]]` too, {either}")));
    }
    if let Some(route) = &config.route {
        let section = Section::new("[route]");
        if !config.leg.is_empty() {
            return Err(section.refuse(format!("there is a `[[leg]]` too, {either}")));
        }
        if config.mission.is_some() {
            return Err(section.refuse(format!("there is a `[mission]` too, {either}")));
        }
        if config.mavlink.is_some() {
            return Err(Section::new("[mavlink]").refuse(format!("there is a `[route]` too, {either}")));
        }
        return Ok(Some(Orders::Planned(std::sync::Arc::new(plan_for(
            config, &source, route,
        )?))));
    }
    let Some(mavlink) = &config.mavlink else {
        if config.mission.is_none() {
            refuse_limits_for_legs(config)?;
        }
        if config.mission.is_none() && source.surroundings.is_some() {
            let problem = "surroundings: heights are measured from the ground at the start, and legs begin in the air";
            return Err(Section::new("[source]").refuse(problem));
        }
        if config.mission.is_none() {
            refuse_camera_on_legs(config)?;
        }
        return Ok(config.mission.as_ref().map(Orders::File));
    };
    let section = Section::new("[mavlink]");
    if config.mission.is_some() {
        return Err(section.refuse(format!("there is a `[mission]` too, {either}")));
    }
    if !config.leg.is_empty() {
        return Err(section.refuse(format!("there is a `[[leg]]` too, {either}")));
    }
    let kind = match config.vehicle.kind() {
        VehicleKind::Multirotor => brant::mavlink::VehicleKind::Multirotor,
        VehicleKind::FixedWing => brant::mavlink::VehicleKind::FixedWing,
    };
    Ok(Some(Orders::GroundStation(mavlink, kind)))
}

/// Nothing takes pictures on a flight along legs.
fn refuse_camera_on_legs(config: &FlightConfig) -> Result<(), FlightError> {
    if config.sensors_on_board().camera.is_none() {
        return Ok(());
    }
    let problem = "camera: only a flight with a mission or a ground station can use one";
    Err(Section::new("[sensors]").refuse(problem))
}

/// Plans a mission from `[route]`, deriving `vehicle`, `height_above_ellipsoid_m` and default `wind_m_s` for inline
/// routes.
fn plan_for(
    config: &FlightConfig,
    source: &SimulatorFields<'_>,
    route: &RoutePlanConfig,
) -> Result<crate::config::MissionConfig, FlightError> {
    let start = start_of(config, source)?;
    let route_config = match route {
        RoutePlanConfig::File(path) => {
            if crate::results::is_same_file(path, &config.output.folder.join("mission.toml")) {
                return Err(Section::new("[route]").refuse("mission.toml would replace the route file"));
            }
            let route = RouteConfig::read(path)?;
            if route.vehicle.kind != config.vehicle.kind() {
                return Err(Section::new("[route]").refuse("the route file plans for a different vehicle"));
            }
            if (route.start.height_above_ellipsoid_m - start.height_m).abs() > 0.001 {
                return Err(Section::new("[route]").refuse("the route file plans for a different start height"));
            }
            route
        }
        RoutePlanConfig::Inline(inline) => {
            let wind_m_s = match inline.wind_m_s {
                Some(speed) => speed,
                None => world::mean_wind(&source.wind)?
                    .norm()
                    .get::<velocity::meter_per_second>(),
            };
            RouteConfig {
                clearance_m: inline.clearance_m,
                wind_m_s,
                vehicle: VehicleConfig {
                    kind: config.vehicle.kind(),
                },
                start: RouteStartConfig {
                    height_above_ellipsoid_m: start.height_m,
                    take_off_height_m: inline.take_off_height_m,
                },
                goal: inline.goal,
                ground: inline.ground,
                hill: inline.hill.clone(),
                fence: inline.fence.clone(),
            }
        }
    };
    plan_mission(&route_config).map_err(|error| match error {
        PlanError::Config(config_error) => FlightError::Config(config_error),
        PlanError::File(file_error) => FlightError::File(file_error),
        other => Section::new("[route]").refuse(other),
    })
}

/// What a mission needs of `config`.
fn mission_setup<'a, V: SimulatedVehicle>(
    config: &'a FlightConfig,
    source: &SimulatorFields<'_>,
    sources: Sources,
) -> Result<Setup<'a, V>, FlightError> {
    let start = Start::on_the_ground::<V>(&start_of(config, source)?)?;
    let pilot = V::control(&config.vehicle).and_then(V::pilot);
    let pilot = pilot.map_err(gains::refuse)?;
    let shown = shown_at_the_start(config);
    Ok(Setup {
        world: world::standing::<V>(&config.sensors_on_board(), source, &start, sources)?,
        around: Around {
            surroundings: world::surroundings(source)?,
            plane: start.plane,
            ground: start.place.height(),
            body: <V as SimulatedVehicle>::body(),
            water: None,
        },
        site: Site::OnTheEarth(start, Box::new(pilot)),
        law: V::attitude_law(config)?,
        sources,
        outages: Outages::of(source, config.sensors_on_board().receivers())?,
        imu_failures: ImuFailures::new(config)?,
        wind_speed: world::mean_wind(&source.wind)?.norm(),
        estimator: EstimatorSetup::of(config, source.date),
        arming: &config.arming,
        failsafe: &config.failsafe,
        shown,
        start_sigmas: start_uncertainty::at_rest(&config.start_uncertainty, shown, &config.sensors_on_board().imu)?,
        guidance: &config.guidance,
        signals: config.signals.as_ref(),
        output: &config.output,
        seed: source.seed,
    })
}

/// Refuses a wind against which the vehicle can't keep the speed of its missions at the height of the start.
fn check_wind<V: SimulatedVehicle>(
    vehicle: &FlightVehicleConfig,
    source: &SimulatorFields<'_>,
    height: Length,
    speed: Velocity,
) -> Result<(), FlightError> {
    let section = Section::new("[source.wind]");
    let wind_speed = world::mean_wind(&source.wind)?.norm();
    let control = V::control(vehicle).map_err(gains::refuse)?;
    let possible = V::speeds(&control, height, wind_speed).map_err(|fault| section.refuse(fault))?;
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

/// About how many bytes the log of a flight has that takes the `expected` time. That is 90 kB per second for what the
/// sensors measure, and 2.8 kB for each solution with the truth and what the autopilot says beside it.
fn log_bytes(expected: Time, solution_interval_s: f64) -> f64 {
    let solutions_per_second = 1.0 / solution_interval_s.max(SAMPLE.as_seconds());
    (90e3 + 2.8e3 * solutions_per_second) * expected.get::<time::second>()
}

/// The autopilot of the vehicle `V`, with the parts that a config chooses.
type AnyAutopilot<V> = Autopilot<Navigation, AnyCourseLaw, AnyAttitudeLaw, <V as SimulatedVehicle>::Control>;

fn fly<V: SimulatedVehicle>(
    config: &FlightConfig,
    sources: Sources,
    orders: Option<Orders<'_>>,
    invited: Invited<'_>,
) -> Result<FlightSummary, FlightError> {
    let source = simulator_source(&config.source)?;
    if let Some(orders) = orders {
        return mission::fly(mission_setup::<V>(config, &source, sources)?, orders, invited);
    }
    let plan = Plan::<V>::new(config, &source)?;
    let mut flight = Flight::take_off(config, &source, plan, sources)?;
    flight.participation = take_part(invited)?;
    flight.fly()
}

/// The way that a config asks for, which the vehicle can fly.
struct Plan<V: SimulatedVehicle> {
    start: Start,
    wind: Vec3<Ned, LinearVelocity>,
    control: V::Control,
    legs: Vec<PlannedLeg>,
    follower: PathFollower<AnyCourseLaw>,
    /// How long the legs should take.
    expected: Time,
}

impl<V: SimulatedVehicle> Plan<V> {
    fn new(config: &FlightConfig, source: &SimulatorFields<'_>) -> Result<Self, FlightError> {
        let start = Start::in_the_air::<V>(&start_of(config, source)?)?;
        let wind = world::mean_wind(&source.wind)?;
        let control = V::control(&config.vehicle).map_err(gains::refuse)?;
        let section = Section::new("[source.start]");
        limits::check_speed::<V>(&control, &section, start.speed, start.place.height(), wind.norm())?;
        let legs = legs::plan(&config.leg, start.point())?;
        let follower = legs::follower::<V>(&legs, &config.guidance, &control, wind)?;
        let expected = legs.iter().map(|leg| leg.duration::<V>(&control, wind)).sum();
        Ok(Self {
            start,
            wind,
            control,
            legs,
            follower,
            expected,
        })
    }
}

/// A flight that is under way.
struct Flight<V: SimulatedVehicle> {
    world: Simulator<V::Airframe, 4>,
    autopilot: AnyAutopilot<V>,
    plane: TangentPlane,
    /// Which errors the sensors have.
    sources: Sources,
    outages: Outages,
    imu_failures: ImuFailures,
    participation: Participation,
    recorder: Recorder,
    signals: Option<SignalRecorder>,
    total: FlightTotal,
    legs: Vec<PlannedLeg>,
    /// How long the legs should take.
    expected: Time,
    /// Which leg the vehicle is on, counted from 1.
    leg: usize,
}

impl<V: SimulatedVehicle> Flight<V> {
    /// Makes the parts that `config` asks for, and the vehicle flies steadily at the start of `plan`.
    fn take_off(
        config: &FlightConfig,
        source: &SimulatorFields<'_>,
        plan: Plan<V>,
        sources: Sources,
    ) -> Result<Self, FlightError> {
        let Plan {
            start,
            wind,
            control,
            legs,
            follower,
            expected,
        } = plan;
        let attitude_law = V::attitude_law(config)?;
        let sigmas = start_uncertainty::in_the_air(&config.start_uncertainty)?;
        let steady_flight = V::steady_flight(&control, start.course, start.speed, wind);
        let world = world::simulator(config, source, &start, &steady_flight, sources)?;
        let estimator_start = world::estimator_start(world.state(), &start.plane, sources, sigmas);
        let estimator = EstimatorSetup::of(config, source.date).make(&estimator_start)?;
        let settings = AutopilotConfig {
            plane: start.plane,
            start_actuators: steady_flight.actuators,
            samples_per_command: SAMPLES_PER_COMMAND,
            outside: EstimatorSetup::of(config, source.date).outside(),
        };
        let autopilot = Autopilot::new(estimator, follower, attitude_law, control, settings)
            .map_err(|fault| Section::new("[vehicle]").refuse(fault))?;
        let outages = Outages::of(source, config.sensors_on_board().receivers())?;
        let imu_failures = ImuFailures::new(config)?;

        let signals = signal_recorder(config.signals.as_ref())?;
        let mut recorder = Recorder::create(
            &config.output,
            config.estimator.name(),
            Medium::Air,
            NavigationFrame::Geodetic,
        )?;
        recorder.start(&estimator_start, &world.state().position, &legs)?;
        recorder.add_noise(&EstimatorSetup::of(config, source.date).noise(&estimator_start)?)?;
        // It begins in the air, so nobody knows how high the ground is.
        let environment = Environment::new(&Surroundings::default(), None, &<V as SimulatedVehicle>::body());
        recorder.add_scene(
            estimator_start.time,
            &start.plane,
            &SceneRecord::Environment(environment),
        )?;
        Ok(Self {
            world,
            autopilot,
            plane: start.plane,
            sources,
            outages,
            imu_failures,
            participation: Participation::default(),
            recorder,
            signals,
            total: FlightTotal::new(NavigationFrame::Geodetic, outages.gnss),
            legs,
            expected,
            leg: 0,
        })
    }

    /// Flies to the end of the last leg, and leaves the results in the output folder.
    fn fly(mut self) -> Result<FlightSummary, FlightError> {
        let flown = self.introduce().and_then(|()| self.fly_legs());
        let mut summary = self.total.summary(None);
        summary.extension = self.participation.summary();
        match flown {
            Ok(()) => {
                self.recorder.finish()?;
                Ok(summary)
            }
            Err(cause) => Err(FlightError::EndedBadly {
                part: FlightPart::Leg(self.leg),
                time: self.world.time(),
                cause,
                summary: Box::new(summary),
                log: self.recorder.keep_failed_log().map_err(Box::new),
            }),
        }
    }

    /// The log has begun.
    fn introduce(&mut self) -> Result<(), BadEnd> {
        let items = self.participation.introduce(self.world.time())?;
        Ok(self.recorder.add_items(&items)?)
    }

    fn fly_legs(&mut self) -> Result<(), BadEnd> {
        let limit = TIME_FACTOR * self.expected + Time::new::<time::second>(EXTRA_TIME);
        for (leg, number) in mem::take(&mut self.legs).into_iter().zip(1..) {
            self.leg = number;
            self.autopilot.follow(leg.leg, leg.speed).map_err(BadEnd::Leg)?;
            while !self.step(&leg)? {
                if self.world.time().as_time() >= limit {
                    return Err(BadEnd::TooLate {
                        expected: self.expected,
                        limit,
                    });
                }
            }
        }
        self.finish_navigation()
    }

    /// Records what the estimator still held back.
    fn finish_navigation(&mut self) -> Result<(), BadEnd> {
        let mut reports = Vec::new();
        let finished = self.autopilot.finish(&mut |report| reports.push(report));
        self.recorder.add_events(&[], &reports)?;
        for report in &reports {
            self.total.add_report(report);
        }
        Ok(finished?)
    }

    /// Flies until the next sample of the IMU, and lets the autopilot take one step. Says whether `leg` is over.
    fn step(&mut self, leg: &PlannedLeg) -> Result<bool, BadEnd> {
        let time = Micros(self.world.time().0.saturating_add(SAMPLE.0));
        self.world.advance(time)?;
        let mut events = events_up_to_sample(&mut self.world, self.sources, &self.outages, &mut self.imu_failures)?;
        // Only when somebody takes part, so that a flight without an extension does what it always did.
        let solution = (!self.participation.is_nobody()).then(|| self.autopilot.estimator().solution());
        let items = self
            .participation
            .step_to_imu(time, self.world.state(), solution.as_ref(), &mut events)?;
        if let Some(ranking) = self.participation.take_ranking() {
            self.autopilot.rank_sources(ranking);
        }
        // First of all, so that a flight that ends here has them.
        self.recorder.add_items(&items)?;
        let mut reports = Vec::new();
        let output = self.autopilot.step(time, &events, &mut |report| reports.push(report));
        self.record(&events, &reports, &output, leg)?;
        if let Some(signals) = &mut self.signals {
            let items = signals.step(time, |see| self.autopilot.each_loop(see));
            self.recorder.add_items(&items)?;
        }
        self.world.command(&V::for_airframe(&output.actuators))?;

        let remaining = output.status.setpoint.and_then(|setpoint| setpoint.remaining);
        Ok(remaining.is_some_and(|remaining| remaining <= Length::default()))
    }

    /// Records one step of the autopilot: what it was given and what it gave, and beside it the truth.
    fn record(
        &mut self,
        events: &[SensorEvent],
        reports: &[MeasurementReport],
        output: &Output<Actuators<V>>,
        leg: &PlannedLeg,
    ) -> Result<(), BadEnd> {
        self.recorder.add_events(events, reports)?;
        for report in reports {
            self.total.add_report(report);
        }
        self.total.add_status(&output.status);
        self.total.add_imus(self.world.time(), self.autopilot.estimator());
        if output.status.without_imu_data > Micros(0) {
            return Err(BadEnd::WithoutImuData {
                missing: output.status.without_imu_data,
            });
        }

        let state = *self.world.state();
        let moment = Moment {
            truth: FlightTruth {
                time: self.world.time(),
                state,
                airspeed: self.world.air()?.velocity.norm(),
            },
            height: Geodetic::from_ecef(&state.position)?.height(),
            solution: self.autopilot.estimator().solution(),
            actuators: V::for_log(&output.actuators),
            leg: self.leg,
            setpoint: output.status.setpoint,
            sources: brant::msgs::outside_status(self.world.time(), &output.status)
                .with_receivers_left_out(self.autopilot.estimator().receivers_left_out()),
            status: None,
            on_the_path: None,
        };
        self.recorder.add_moment(&moment)?;
        let from_leg = leg
            .leg
            .distance(&self.plane.to_local(&state.position), moment.height)
            .map_err(BadEnd::Leg)?;
        self.total.add_leg_distance(&moment, &from_leg);
        self.total.add_moment(&moment)?;
        Ok(())
    }
}

/// What records the signals of the control loops, if the config asks for that.
fn signal_recorder(config: Option<&SignalsConfig>) -> Result<Option<SignalRecorder>, FlightError> {
    SignalRecorder::new(config).map_err(|problem| Section::new("[signals]").refuse(problem))
}

/// The events that are available, up to the next sample of the IMU.
///
/// One that becomes available together with the sample, but comes after it, waits for the next step. So the solution after
/// a step is the one after its sample, which is the one that a replay writes. What a sensor would measure in one of its
/// `outages` is left out, a receiver that drifts sends what that makes of a fix, and an IMU that has failed sends what its failure makes of a sample.
/// The `sources` are those of the errors in `world`.
fn events_up_to_sample(
    world: &mut impl SensorSource<Error = NavError>,
    sources: Sources,
    outages: &Outages,
    imu_failures: &mut ImuFailures,
) -> Result<Vec<SensorEvent>, NavError> {
    let mut events = Vec::new();
    while let Some(mut event) = world.next()? {
        sources.restate(&mut event.sample);
        events.extend(outages.change(event).and_then(|event| imu_failures.change(event)));
        if matches!(event.sample, SensorSample::Imu(_)) {
            break;
        }
    }
    Ok(events)
}

/// Legs have no commander, which would hold the limits of `[arming]` and `[failsafe]`.
fn refuse_limits_for_legs(config: &FlightConfig) -> Result<(), FlightError> {
    if !config.arming.is_usual() {
        return Err(Section::new("[arming]").refuse("it is for a flight from the ground, and legs begin in the air"));
    }
    if config.failsafe != FailsafeConfig::USUAL {
        return Err(Section::new("[failsafe]").refuse("legs have no failsafe. It is for a mission"));
    }
    Ok(())
}

/// What shows a vehicle that waits on the Earth its start.
fn shown_at_the_start(config: &FlightConfig) -> Shown {
    let from_outside = MavlinkConfig::gives_positions(config.mavlink.as_ref());
    Shown::on_the_earth(&config.sensors_on_board(), from_outside)
}

/// What to say if nothing shows a flight where it is.
fn no_position_warning(config: &FlightConfig) -> Option<String> {
    let is_shown = config.local_frame.as_ref().map_or_else(
        || shown_at_the_start(config).position,
        |frame| frame.pose.is_some() || MavlinkConfig::gives_positions(config.mavlink.as_ref()),
    );
    (!is_shown).then(|| {
        let missing = if config.local_frame.is_some() {
            "Add `[navigation.pose]`, such as motion capture, tags or a lidar, or let another program send positions, with \
             `[mavlink.odometry]`"
        } else {
            "Add `[sensors.gnss]`, or let another program send positions, with `[mavlink.odometry]`"
        };
        format!(
            "nothing shows the vehicle its position, so that gets more uncertain until `[failsafe]` brings the vehicle down. {missing}"
        )
    })
}

/// What to say if nothing shows a flight its height. What shows its position may leave that out.
fn no_height_warning(config: &FlightConfig) -> Option<&'static str> {
    let sensors = config.sensors_on_board();
    let position_has_height = config.local_frame.as_ref().map_or_else(
        || shown_at_the_start(config).position,
        |frame| {
            let from_outside = MavlinkConfig::gives_positions(config.mavlink.as_ref());
            frame.pose.map_or(from_outside, |pose| pose.shows_height)
        },
    );
    // On the Earth, the navigation has no use for a range finder: the ground may be anywhere.
    let has_range_finder = sensors.range.is_some() && config.local_frame.is_some();
    let is_shown = position_has_height || sensors.baro.is_some() || has_range_finder;
    (!is_shown).then_some(
        "nothing shows the vehicle its height, so without its navigation it comes down harder than in a landing. Add `[sensors.baro]`",
    )
}

#[cfg(test)]
mod tests {
    use std::fs;
    use std::path::Path;

    use strapdown::uom::si::length::meter;

    use super::made_up::scratch;
    use super::*;

    /// If they stated less noise, the estimator would trust them more, and refuse those that state none.
    #[test]
    fn sensors_without_errors_state_the_noise_that_they_would_have() {
        let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/multirotor.toml");
        let config = FlightConfig::read(&example).unwrap();
        let source = simulator_source(&config.source).unwrap();
        let start = world::Start::on_the_ground::<X500>(&source.start.unwrap()).unwrap();
        let events = |sources| {
            let mut world = world::standing::<X500>(&config.sensors_on_board(), &source, &start, sources).unwrap();
            let mut imu_failures = ImuFailures::new(&config).unwrap();
            let mut events = Vec::new();
            while world.time() < Micros(1_100_000) {
                world.advance(Micros(world.time().0 + SAMPLE.0)).unwrap();
                events
                    .extend(events_up_to_sample(&mut world, sources, &Outages::default(), &mut imu_failures).unwrap());
            }
            events
        };
        let (all, none) = (events(Sources::All), events(Sources::None));
        assert_eq!(all.len(), none.len());
        let same = |ratio: f64| assert!((ratio - 1.0).abs() < 1e-9, "{ratio}");
        let (mut fixes, mut pressures, mut fields) = (0, 0, 0);
        for (all, none) in all.iter().zip(&none) {
            match (all.sample, none.sample) {
                (SensorSample::Gnss(all), SensorSample::Gnss(none)) => {
                    same(none.position_covariance.si().norm() / all.position_covariance.si().norm());
                    assert!((all.position - none.position).norm() > Length::new::<meter>(0.01));
                    fixes += 1;
                }
                (SensorSample::Baro(all), SensorSample::Baro(none)) => {
                    same((none.sigma / all.sigma).value);
                    pressures += 1;
                }
                (SensorSample::Mag(all), SensorSample::Mag(none)) => {
                    same((none.sigma / all.sigma).value);
                    fields += 1;
                }
                _ => {}
            }
        }
        assert!(fixes > 0 && pressures > 0 && fields > 0);
    }

    /// The log can't get its name if a folder has taken it during the flight.
    #[test]
    fn a_bad_end_is_explained_even_if_its_log_is_lost() {
        let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/multirotor.toml");
        let mut config = FlightConfig::read(&example).unwrap();
        config.output.folder = scratch("lost_log");
        let source = simulator_source(&config.source).unwrap();
        let mut flight = Flight::take_off(
            &config,
            &source,
            Plan::<X500>::new(&config, &source).unwrap(),
            Sources::All,
        )
        .unwrap();
        // The legs should be over at once, so the time is up after the 30 s that a flight has besides.
        flight.expected = Time::default();
        let failed_log = config.output.folder.join("failed-flight.mcap");
        fs::create_dir(&failed_log).unwrap();

        let error = flight.fly().unwrap_err();
        let message = error.to_string();
        for part in [
            "hasn't come to the end of its way in 30 s",
            "The log up to there is lost",
            &failed_log.display().to_string(),
        ] {
            assert!(message.contains(part), "no {part} in: {message}");
        }
        let FlightError::EndedBadly {
            summary, log: Err(_), ..
        } = error
        else {
            panic!("{message}");
        };
        assert_eq!(summary.duration, Micros(30_000_000));
        fs::remove_dir_all(&config.output.folder).unwrap();
    }

    /// The size that is announced for a log is about right, with few solutions and with all of them.
    #[test]
    fn a_log_gets_about_as_large_as_announced() {
        let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/multirotor.toml");
        let mut config = FlightConfig::read(&example).unwrap();
        config.output.folder = scratch("log_size");
        for interval in [0.0, 0.1, 10.0] {
            config.output.solution_interval_s = interval;
            let summary = run(&config).unwrap();
            let size = fs::metadata(config.output.folder.join("flight.mcap")).unwrap().len();
            let announced = log_bytes(summary.duration.as_time(), interval);
            let ratio = size as f64 / announced;
            assert!(
                (0.8..1.2).contains(&ratio),
                "{interval} s: {size} and not {announced} bytes"
            );
        }
        fs::remove_dir_all(&config.output.folder).unwrap();
    }
}

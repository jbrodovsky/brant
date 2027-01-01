//! The Otter, a boat, and how it goes on a mission.

use std::path::PathBuf;

use brant_flight::{
    ControlFault, LostLimits, PathLaws, PidSteering, PropellerBoat, PropellerBoatPilot, PropellerSpeeds, otter,
};
use brant_mavlink::VehicleKind;
use brant_world::{Body, Current, Footprint, MovingWater, Surroundings, WavesTowards};
use strapdown::nalgebra::SVector;
use strapdown::uom::si::f64::{Angle, Length, Time, Velocity};
use strapdown::uom::si::{angle, length, time, velocity};
use strapdown::{HealthLimits, LinearVelocity, Micros, Ned, TangentPlane, Vec3};
use strapdown_physics::{
    Boat, BoatActuators, Earth, Environment, FlightDynamics, Seed, Simulator, SimulatorConfig, Water, Waves, Wind,
};

use super::error::{FlightError, Section};
use super::flight_record::ActuatorSettings;
use super::gains;
use super::imu_failure::ImuFailures;
use super::local::{LocalFrame, LocalNavigation, LocalSite, LocalStyle};
use super::mission::{self, FenceOrigin, Orders, Setup, Site};
use super::mission_total::Medium;
use super::mission_vehicle::{Hold, MissionVehicle};
use super::navigation::EstimatorSetup;
use super::sources::{ErrorSource, Sources};
use super::start_uncertainty::Shown;
use super::summary::FlightSummary;
use super::vehicle::MissionStyle;
use super::world::{Outages, Start, date, stated};
use super::{sensors, start_uncertainty, warning_for};
use crate::around::{self, Around};
use crate::config::{
    BoatKind, CurrentConfig, Date, MavlinkConfig, OutageConfig, SailConfig, SailSource, SensorsConfig, StartConfig,
    WavesConfig,
};
use crate::extension::{Extension, RunKind, RunStart, Table};
use crate::participation::{Guest, Invited};
use crate::plan::{PlanError, plan_sail_mission};
use strapdown_cli::magnetic_field::earth_magnetic_field;

/// The fields of a simulated water source.
struct WaterFields {
    seed: u64,
    date: Option<Date>,
    start: Option<StartConfig>,
    surroundings: Option<PathBuf>,
    current: Option<CurrentConfig>,
    waves: Option<WavesConfig>,
    gnss_outage: Option<OutageConfig>,
}

fn water_source(source: &SailSource) -> Result<WaterFields, FlightError> {
    match source {
        SailSource::Simulator {
            seed,
            date,
            start,
            surroundings,
            current,
            waves,
            gnss_outage,
        } => Ok(WaterFields {
            seed: *seed,
            date: *date,
            start: *start,
            surroundings: surroundings.clone(),
            current: *current,
            waves: *waves,
            gnss_outage: *gnss_outage,
        }),
        SailSource::Recording { .. } | SailSource::Hardware { .. } => {
            Err(Section::new("[source]").refuse("kind: a simulated trip needs `kind = \"simulator\"`"))
        }
    }
}

/// The fastest that the Otter can go through the water and still steer, in m/s.
const FASTEST: f64 = 2.8;

/// The boat of Maritime Robotics.
#[derive(Debug)]
pub(super) struct Otter;

impl MissionVehicle for Otter {
    type World = Simulator<Boat, 2>;
    type Pilot = PropellerBoatPilot;
    type Law = PidSteering;

    const HOLD: Hold = Hold::Mooring;

    fn mission_style() -> MissionStyle {
        MissionStyle {
            speed: otter::manoeuvres().line_speed,
            landing_area: Length::default(),
            circles: false,
            medium: Medium::Water,
        }
    }

    /// It is 2 m long and 1.08 m wide.
    fn body() -> Body {
        let metres = Length::new::<length::meter>;
        Body {
            footprint: Footprint::Box {
                ahead: metres(1.0),
                aside: metres(0.54),
            },
            below: metres(0.3),
            above: metres(0.8),
        }
    }

    fn actuators_off() -> PropellerSpeeds {
        PropellerSpeeds::default()
    }

    fn path_laws(speed: Velocity) -> Result<PathLaws, ControlFault> {
        otter::path_laws(speed)
    }

    fn lost() -> LostLimits {
        otter::lost()
    }

    /// Its speed is that over the ground.
    fn ground_speed(speed: Velocity, _: Velocity) -> Velocity {
        speed
    }

    fn for_world(actuators: &PropellerSpeeds) -> BoatActuators {
        let PropellerSpeeds { left, right } = *actuators;
        BoatActuators { left, right }
    }

    fn for_log(actuators: &PropellerSpeeds) -> ActuatorSettings {
        ActuatorSettings::PropellerBoat(*actuators)
    }
}

/// Where the boat has its mission from: a mission file, a planned `[route]` or a ground station.
pub(crate) fn orders_of(config: &SailConfig) -> Result<Orders<'_>, FlightError> {
    let is_local = config.local_frame.is_some();
    let Some(route) = &config.route else {
        return mission::orders(
            config.mission.as_ref(),
            config.mavlink.as_ref(),
            is_local,
            VehicleKind::Boat,
        );
    };
    let section = Section::new("[route]");
    let others = [
        ("`[mission]`", config.mission.is_some()),
        ("`[mavlink]`", config.mavlink.is_some()),
    ];
    if let Some((other, _)) = others.iter().find(|(_, is_there)| *is_there) {
        return Err(section.refuse(format!("there is a {other} too, and a trip has one or the other")));
    }
    if is_local {
        return Err(section.refuse("a trip in a local frame needs a mission file or a ground station"));
    }
    let planned = plan_sail_mission(route).map_err(|error| match error {
        PlanError::Config(config_error) => FlightError::Config(config_error),
        PlanError::File(file_error) => FlightError::File(file_error),
        other => section.refuse(other),
    })?;
    Ok(Orders::Planned(std::sync::Arc::new(planned)))
}

/// Sails as `config` says.
pub(crate) fn run(config: &SailConfig) -> Result<FlightSummary, FlightError> {
    run_with(config, Sources::All, orders_of(config)?, None)
}

pub(crate) fn run_with_warning(config: &SailConfig, warn: impl FnOnce(&str)) -> Result<FlightSummary, FlightError> {
    let orders = orders_of(config)?;
    if let Some(text) = warning_with(config, orders.clone())? {
        warn(&text);
    }
    run_with(config, Sources::All, orders, None)
}

/// [`run`], with an `extension` that takes part.
pub(crate) fn run_extended(
    config: &SailConfig,
    extension: &dyn Extension,
    table: Table,
) -> Result<FlightSummary, FlightError> {
    let guest = Guest { extension, table };
    run_with(config, Sources::All, orders_of(config)?, Some(&guest))
}

/// Asks the `guest` to take part in the trip of `config`, if there is one.
fn invite<'a>(config: &SailConfig, sources: Sources, guest: Option<&Guest<'a>>) -> Result<Invited<'a>, FlightError> {
    let Some(guest) = guest else {
        return Ok(Invited::default());
    };
    let source = water_source(&config.source)?;
    let plane = match &config.local_frame {
        Some(_) => TangentPlane::local(),
        None => Start::on_the_water(&start_of(config, &source)?)?.plane,
    };
    let start = RunStart {
        kind: RunKind::Trip,
        seed: source.seed,
        plane,
        has_errors: sources.has(ErrorSource::Extension),
    };
    Ok(Invited::new(guest, start))
}

/// [`run`], with only these `sources` of errors, the mission already chosen, and a `guest` that takes part.
pub(crate) fn run_with(
    config: &SailConfig,
    sources: Sources,
    orders: Orders<'_>,
    guest: Option<&Guest<'_>>,
) -> Result<FlightSummary, FlightError> {
    run_as(config, sources, orders, invite(config, sources, guest)?)
}

fn run_as(
    config: &SailConfig,
    sources: Sources,
    orders: Orders<'_>,
    invited: Invited<'_>,
) -> Result<FlightSummary, FlightError> {
    let setup = setup(config, sources)?;
    match config.vehicle.kind {
        BoatKind::TwoPropellers => mission::fly::<Otter>(setup, orders, invited),
    }
}

/// Refuses what [`run`] would refuse. Nothing is written.
pub(crate) fn check(config: &SailConfig) -> Result<(), FlightError> {
    check_with(config, orders_of(config)?)
}

pub(crate) fn check_with(config: &SailConfig, orders: Orders<'_>) -> Result<(), FlightError> {
    let setup = setup(config, Sources::All)?;
    match config.vehicle.kind {
        BoatKind::TwoPropellers => mission::check::<Otter>(&setup, orders),
    }
}

/// How long the trip takes and how large its log gets, if it is a long one. Returns `Ok(None)` when `config` replays a
/// recording or records hardware.
pub(crate) fn warning(config: &SailConfig) -> Result<Option<String>, FlightError> {
    if matches!(
        config.source,
        SailSource::Recording { .. } | SailSource::Hardware { .. }
    ) {
        return Ok(None);
    }
    warning_with(config, orders_of(config)?)
}

fn warning_with(config: &SailConfig, orders: Orders<'_>) -> Result<Option<String>, FlightError> {
    let source = water_source(&config.source)?;
    let source_fields = source;
    let still = Velocity::default();
    let (origin, speed) = if config.local_frame.is_some() {
        (FenceOrigin::OfTheFrame, otter::harbour_manoeuvres().line_speed)
    } else {
        let start = Start::on_the_water(&start_of(config, &source_fields)?)?;
        (FenceOrigin::At(start.place), Otter::mission_style().speed)
    };
    let expected: Time = match config.vehicle.kind {
        BoatKind::TwoPropellers => mission::expected::<Otter>(origin, speed, still, orders)?,
    };
    let warnings = [
        no_position_warning(config),
        warning_for("trip", expected, &config.output),
    ];
    let warnings: Vec<_> = warnings.into_iter().flatten().collect();
    Ok((!warnings.is_empty()).then(|| warnings.join(". Also, ")))
}

/// What to say if nothing shows the boat where it is.
fn no_position_warning(config: &SailConfig) -> Option<String> {
    let sensors = config.sensors_on_board();
    let from_outside = MavlinkConfig::gives_positions(config.mavlink.as_ref());
    let (is_shown, missing) = match &config.local_frame {
        Some(frame) => (
            frame.pose.is_some() || from_outside,
            "Add `[navigation.pose]`, such as motion capture, tags or a lidar",
        ),
        None => (sensors.gnss.is_some() || from_outside, "Add `[sensors.gnss]`"),
    };
    let log = if sensors.odometry.is_empty() {
        ", or `[[sensors.odometry]]` to get farther"
    } else {
        ""
    };
    (!is_shown).then(|| {
        format!(
            "nothing shows the boat its position, so that gets more uncertain until `[failsafe]` stops the boat. {missing}{log}"
        )
    })
}

/// Where the boat is moored on the Earth.
fn start_of(config: &SailConfig, source: &WaterFields) -> Result<StartConfig, FlightError> {
    let faults = [("gnss_outage", source.gnss_outage.is_some())];
    stated(source.start, || {
        LocalFrame::would_take(&config.estimator, &config.arming, config.sensors.as_ref(), &faults)
    })
}

/// What steers the boat.
fn law(config: &SailConfig) -> Result<PidSteering, FlightError> {
    let tuning = gains::steering(&config.vehicle.steering)?;
    otter::steering_with(&tuning).map_err(|fault| Section::new("[vehicle.steering]").refuse(fault))
}

/// A boat has no camera yet, because that sees no water.
fn refuse_camera(on_board: &SensorsConfig) -> Result<(), FlightError> {
    if on_board.camera.is_none() {
        return Ok(());
    }
    Err(Section::new("[sensors]").refuse("camera: a boat can't use one yet, because it sees no water"))
}

pub(super) fn setup(config: &SailConfig, sources: Sources) -> Result<Setup<'_, Otter>, FlightError> {
    let source_fields = water_source(&config.source)?;
    if let Some(frame) = &config.local_frame {
        return setup_in_a_harbour(
            config,
            &LocalFrame::new(frame, config.mavlink.as_ref())?,
            &source_fields,
            sources,
        );
    }
    let start = Start::on_the_water(&start_of(config, &source_fields)?)?;
    let surroundings = surroundings(&source_fields)?;
    let water = water(
        &surroundings,
        &source_fields,
        start.plane,
        &Water::sea(start.place.height()),
    )?;
    let current = water.current.norm();
    check_current(current, Otter::mission_style().speed, &source_fields)?;
    let on_board = config.sensors_on_board();
    refuse_camera(&on_board)?;
    let shown = Shown::on_the_earth(&on_board, MavlinkConfig::gives_positions(config.mavlink.as_ref()));
    let suite = sensors::suite(&on_board, sources, source_fields.seed)?;
    let source = Section::new("[source]");
    let magnetic_field = earth_magnetic_field(&start.place.to_ecef(), date(source_fields.date)?)
        .map_err(|error| source.refuse(error))?;
    let calm = Environment {
        earth: Earth::wgs84(),
        wind: Wind::Calm,
        magnetic_field,
    };
    let (below, stopped) = (start.below(), SVector::zeros());
    let boat = Boat::otter().map_err(|error| source.refuse(error))?;
    let moored = FlightDynamics::afloat(boat, calm, water.clone(), below, start.course, stopped, Micros(0))
        .map_err(|error| source.refuse(error))?
        .moored();
    let world = Simulator::new(moored, suite, BoatActuators::default(), SimulatorConfig::default())
        .map_err(|error| source.refuse(error))?;
    let around = Around {
        surroundings,
        plane: start.plane,
        ground: start.place.height(),
        body: Otter::body(),
        water: Some(water),
    };
    let pilot = PropellerBoat::new(&otter::properties())
        .and_then(|boat| PropellerBoatPilot::new(boat, otter::manoeuvres()))
        .map_err(|fault| Section::new("[vehicle]").refuse(fault))?;
    let start_sigmas = start_uncertainty::at_rest(&config.start_uncertainty, shown, &on_board.imu)?;
    Ok(Setup {
        site: Site::OnTheEarth(start, Box::new(pilot)),
        world,
        around,
        law: law(config)?,
        sources,
        outages: Outages::new(source_fields.gnss_outage, None)?,
        imu_failures: ImuFailures::default(),
        wind_speed: current,
        estimator: estimator_setup(config, on_board, source_fields.date),
        arming: &config.arming,
        failsafe: &config.failsafe,
        shown,
        start_sigmas,
        guidance: &config.guidance,
        signals: config.signals.as_ref(),
        output: &config.output,
        seed: source_fields.seed,
    })
}

/// The same where there is no Earth.
fn setup_in_a_harbour<'a>(
    config: &'a SailConfig,
    frame: &LocalFrame,
    source_fields: &WaterFields,
    sources: Sources,
) -> Result<Setup<'a, Otter>, FlightError> {
    LocalFrame::check_faults(&[("gnss_outage", source_fields.gnss_outage.is_some())])?;
    let vehicle = Section::new("[vehicle]");
    let on_board = config.sensors_on_board();
    refuse_camera(&on_board)?;
    let shown = Shown::all(frame.shows_start());
    let surroundings = surroundings(source_fields)?;
    let water = water(
        &surroundings,
        source_fields,
        TangentPlane::local(),
        &Water::fresh(frame.ground),
    )?;
    let current = water.current.norm();
    let style = harbour_style().map_err(|fault| vehicle.refuse(fault))?;
    check_current(current, style.speed, source_fields)?;
    let calm = Environment {
        earth: Earth::local(),
        wind: Wind::Calm,
        magnetic_field: Vec3::zeros(),
    };
    let section = Section::new("[navigation]");
    let boat = Boat::otter().map_err(|error| section.refuse(error))?;
    let stopped = SVector::zeros();
    let moored = FlightDynamics::afloat(
        boat,
        calm,
        water.clone(),
        frame.place(),
        frame.heading,
        stopped,
        Micros(0),
    )
    .map_err(|error| section.refuse(error))?
    .moored();
    let suite = frame.suite(&on_board, source_fields.seed)?;
    let world = Simulator::new(moored, suite, BoatActuators::default(), SimulatorConfig::default())
        .map_err(|error| section.refuse(error))?;
    let site = LocalSite::new(frame, &on_board, world.state(), style)
        .map_err(|error| section.refuse(error))?
        .told_by(&config.start_uncertainty);
    Ok(Setup {
        site: Site::Local(Box::new(site)),
        world,
        around: Around {
            surroundings,
            plane: TangentPlane::local(),
            ground: Length::default(),
            body: Otter::body(),
            water: Some(water),
        },
        law: law(config)?,
        sources,
        outages: frame.outages(),
        imu_failures: ImuFailures::default(),
        wind_speed: current,
        estimator: estimator_setup(config, on_board, source_fields.date),
        arming: &config.arming,
        failsafe: &config.failsafe,
        shown,
        start_sigmas: start_uncertainty::in_a_harbour(&config.start_uncertainty, shown)?,
        guidance: &config.guidance,
        signals: config.signals.as_ref(),
        output: &config.output,
        seed: source_fields.seed,
    })
}

fn estimator_setup(config: &SailConfig, sensors: SensorsConfig, date: Option<Date>) -> EstimatorSetup<'_> {
    EstimatorSetup {
        config: &config.estimator,
        for_every_imu: &config.for_every_imu,
        sensors,
        date,
    }
}

fn harbour_style() -> Result<LocalStyle<PropellerBoatPilot>, ControlFault> {
    let manoeuvres = otter::harbour_manoeuvres();
    let boat = PropellerBoat::new(&otter::properties())?;
    Ok(LocalStyle {
        speed: manoeuvres.line_speed,
        pilot: PropellerBoatPilot::new(boat, manoeuvres)?,
        health: HealthLimits::default(),
        lost: otter::harbour_lost(),
        return_height: Length::default(),
        navigation: LocalNavigation::OnWater,
    })
}

/// What is around the boat, with the current and the waves of the `source`, whichever file says them.
fn surroundings(source: &WaterFields) -> Result<Surroundings, FlightError> {
    let section = Section::new("[source]");
    let mut surroundings = around::read_on_level_ground(source.surroundings.as_deref())
        .map_err(|error| section.refuse(format!("surroundings: {error}")))?;
    if surroundings.water.is_some() && states_water(source) {
        let problem = "surroundings: the file has a `[water]` too, so leave out `current` and `waves` here";
        return Err(section.refuse(problem));
    }
    surroundings.water.get_or_insert_with(|| water_of(source));
    Ok(surroundings)
}

const fn states_water(source: &WaterFields) -> bool {
    source.waves.is_some() || source.current.is_some()
}

/// What to call the `part` of the water, by the file that says it: `current` or `waves`.
fn section_of_water(source: &WaterFields, part: &str) -> Section {
    match &source.surroundings {
        Some(file) if !states_water(source) => Section::new(&format!("{part} in [water] of {}", file.display())),
        _ => Section::new(&format!("[source.{part}]")),
    }
}

fn water_of(source: &WaterFields) -> MovingWater {
    let CurrentConfig {
        to_north_m_s,
        to_east_m_s,
    } = source.current.unwrap_or_default();
    MovingWater {
        current: Current {
            to_north_m_s,
            to_east_m_s,
        },
        waves: source.waves.map(
            |WavesConfig {
                 height_m,
                 period_s,
                 towards_deg,
             }| WavesTowards {
                height_m,
                period_s,
                towards_deg,
            },
        ),
    }
}

/// This `water` with the current and the waves of the `surroundings`, which begin at the origin of the `plane`.
fn water(
    surroundings: &Surroundings,
    source: &WaterFields,
    plane: TangentPlane,
    water: &Water,
) -> Result<Water, FlightError> {
    let MovingWater { current, waves } = surroundings.water.unwrap_or_default();
    let section = section_of_water(source, "current");
    let current: Vec3<Ned, LinearVelocity> = Vec3::north_east_down::<velocity::meter_per_second>(
        section.finite("to_north_m_s", current.to_north_m_s)?,
        section.finite("to_east_m_s", current.to_east_m_s)?,
        0.0,
    );
    let waves = waves.map(|config| self::waves(config, plane, source)).transpose()?;
    Ok(Water {
        current,
        waves,
        ..water.clone()
    })
}

fn waves(config: WavesTowards, plane: TangentPlane, source: &WaterFields) -> Result<Waves, FlightError> {
    let section = section_of_water(source, "waves");
    let WavesTowards {
        height_m,
        period_s,
        towards_deg,
    } = config;
    let towards = Angle::new::<angle::degree>(section.within("towards_deg", towards_deg, &(-360.0..=360.0))?);
    let height = Length::new::<length::meter>(section.zero_or_more("height_m", height_m)?);
    let period = Time::new::<time::second>(section.more_than_zero("period_s", period_s)?);
    Waves::on_plane(plane, towards, height, period, Seed::single(source.seed)).map_err(|error| section.refuse(error))
}

/// Refuses a current against which the boat can't keep the `speed` of its missions.
fn check_current(current: Velocity, speed: Velocity, source: &WaterFields) -> Result<(), FlightError> {
    let number = |speed: Velocity| speed.get::<velocity::meter_per_second>();
    let (current, speed) = (number(current), number(speed));
    if current + speed <= FASTEST {
        return Ok(());
    }
    Err(section_of_water(source, "current").refuse(format!(
        "it flows at {current:.1} m/s. The boat goes {FASTEST:.1} m/s through the water at most, and its missions need \
         {speed:.1} m/s over the ground against it"
    )))
}

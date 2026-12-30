//! The Otter, a boat, and how it goes on a mission.

use brant_flight::{
    ControlFault, LostLimits, PathLaws, PidSteering, PropellerBoat, PropellerBoatPilot, PropellerSpeeds, otter,
};
use strapdown::nalgebra::SVector;
use strapdown::uom::si::f64::{Angle, Length, Time, Velocity};
use strapdown::uom::si::{angle, length, time, velocity};
use strapdown::{HealthLimits, LinearVelocity, Micros, Ned, TangentPlane, Vec3};
use strapdown_physics::{
    Boat, BoatActuators, Earth, Environment, FlightDynamics, Seed, Simulator, SimulatorConfig, Water, Waves, Wind,
};

use super::error::{FlightError, Section};
use super::flight_record::ActuatorSettings;
use super::imu_failure::ImuFailures;
use super::local::{LocalFrame, LocalNavigation, LocalSite, LocalStyle};
use super::mission::{self, FenceOrigin, Orders, Setup, Site};
use super::mission_total::Medium;
use super::mission_vehicle::{Hold, MissionVehicle};
use super::navigation::EstimatorSetup;
use super::sources::Sources;
use super::summary::FlightSummary;
use super::vehicle::MissionStyle;
use super::world::{Outages, Start, date, stated};
use super::{sensors, warning_for};
use crate::config::{
    BoatKind, CurrentConfig, Date, OutageConfig, SailConfig, SailSource, SensorsConfig, StartConfig, WavesConfig,
};
use crate::plan::{PlanError, plan_sail_mission};
use strapdown_cli::magnetic_field::earth_magnetic_field;

/// The fields of a simulated water source.
struct WaterFields {
    seed: u64,
    date: Option<Date>,
    start: Option<StartConfig>,
    current: CurrentConfig,
    waves: Option<WavesConfig>,
    gnss_outage: Option<OutageConfig>,
}

fn water_source(source: &SailSource) -> Result<WaterFields, FlightError> {
    match source {
        SailSource::Simulator {
            seed,
            date,
            start,
            current,
            waves,
            gnss_outage,
        } => Ok(WaterFields {
            seed: *seed,
            date: *date,
            start: *start,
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
struct Otter;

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

    fn pilot() -> Result<PropellerBoatPilot, ControlFault> {
        PropellerBoatPilot::new(PropellerBoat::new(&otter::properties())?, otter::manoeuvres())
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

/// Where the boat has its mission from: a mission file or a planned `[route]`.
pub(crate) fn orders_of(config: &SailConfig) -> Result<Orders<'_>, FlightError> {
    match (&config.mission, &config.route) {
        (Some(_), Some(_)) => {
            Err(Section::new("[route]").refuse("there is a `[mission]` too, and a trip has one or the other"))
        }
        (Some(mission), None) => Ok(Orders::File(mission)),
        (None, Some(route)) => {
            if config.local_frame.is_some() {
                return Err(Section::new("[route]").refuse("a trip in a local frame needs a mission file"));
            }
            let planned = plan_sail_mission(route).map_err(|error| match error {
                PlanError::Config(config_error) => FlightError::Config(config_error),
                PlanError::File(file_error) => FlightError::File(file_error),
                other => Section::new("[route]").refuse(other),
            })?;
            Ok(Orders::Planned(std::sync::Arc::new(planned)))
        }
        (None, None) => Err(Section::new("[mission]").refuse("a simulated trip needs `[mission]` or `[route]`")),
    }
}

/// Sails as `config` says.
pub(crate) fn run(config: &SailConfig) -> Result<FlightSummary, FlightError> {
    run_with(config, Sources::All, orders_of(config)?)
}

pub(crate) fn run_with_warning(config: &SailConfig, warn: impl FnOnce(&str)) -> Result<FlightSummary, FlightError> {
    let orders = orders_of(config)?;
    if let Some(text) = warning_with(config, orders.clone())? {
        warn(&text);
    }
    run_with(config, Sources::All, orders)
}

/// [`run`], with only these `sources` of errors and the mission already chosen.
pub(crate) fn run_with(
    config: &SailConfig,
    sources: Sources,
    orders: Orders<'_>,
) -> Result<FlightSummary, FlightError> {
    let setup = setup(config, sources)?;
    match config.vehicle.kind {
        BoatKind::TwoPropellers => mission::fly::<Otter>(setup, orders),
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
    Ok(warning_for("trip", expected, &config.output))
}

/// Where the boat is moored on the Earth.
fn start_of(config: &SailConfig, source: &WaterFields) -> Result<StartConfig, FlightError> {
    let outages = [("gnss_outage", source.gnss_outage)];
    stated(source.start, || {
        LocalFrame::would_take(&config.estimator, &config.arming, config.sensors.as_ref(), &outages)
    })
}

fn setup(config: &SailConfig, sources: Sources) -> Result<Setup<'_, Otter>, FlightError> {
    let source_fields = water_source(&config.source)?;
    if let Some(frame) = &config.local_frame {
        return setup_in_a_harbour(config, &LocalFrame::new(frame)?, &source_fields, sources);
    }
    let start = Start::on_the_water(&start_of(config, &source_fields)?)?;
    let water = water(&source_fields, start.plane, &Water::sea(start.place.height()))?;
    let current = water.current.norm();
    check_current(current, Otter::mission_style().speed)?;
    let on_board = config.sensors_on_board();
    sensors::check_for_mission(&on_board, false)?;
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
    let moored = FlightDynamics::afloat(boat, calm, water, below, start.course, stopped, Micros(0))
        .map_err(|error| source.refuse(error))?
        .moored();
    let world = Simulator::new(moored, suite, BoatActuators::default(), SimulatorConfig::default())
        .map_err(|error| source.refuse(error))?;
    Ok(Setup {
        site: Site::OnTheEarth(start),
        world,
        law: otter::steering().map_err(|fault| Section::new("[vehicle]").refuse(fault))?,
        sources,
        outages: Outages::new(source_fields.gnss_outage, None)?,
        imu_failures: ImuFailures::default(),
        wind_speed: current,
        estimator: estimator_setup(config, on_board, source_fields.date),
        arming: &config.arming,
        guidance: &config.guidance,
        output: &config.output,
    })
}

/// The same where there is no Earth.
fn setup_in_a_harbour<'a>(
    config: &'a SailConfig,
    frame: &LocalFrame,
    source_fields: &WaterFields,
    sources: Sources,
) -> Result<Setup<'a, Otter>, FlightError> {
    LocalFrame::check_outages(&[("gnss_outage", source_fields.gnss_outage)])?;
    let vehicle = Section::new("[vehicle]");
    let on_board = config.sensors_on_board();
    frame.check_afloat(&on_board)?;
    let water = water(source_fields, TangentPlane::local(), &Water::fresh(frame.ground))?;
    let current = water.current.norm();
    let style = harbour_style().map_err(|fault| vehicle.refuse(fault))?;
    check_current(current, style.speed)?;
    let calm = Environment {
        earth: Earth::local(),
        wind: Wind::Calm,
        magnetic_field: Vec3::zeros(),
    };
    let section = Section::new("[navigation]");
    let boat = Boat::otter().map_err(|error| section.refuse(error))?;
    let stopped = SVector::zeros();
    let moored = FlightDynamics::afloat(boat, calm, water, frame.place(), frame.heading, stopped, Micros(0))
        .map_err(|error| section.refuse(error))?
        .moored();
    let suite = frame.suite(&on_board, source_fields.seed)?;
    let world = Simulator::new(moored, suite, BoatActuators::default(), SimulatorConfig::default())
        .map_err(|error| section.refuse(error))?;
    let site = LocalSite::new(frame, world.state(), style).map_err(|error| section.refuse(error))?;
    Ok(Setup {
        site: Site::Local(Box::new(site)),
        world,
        law: otter::steering().map_err(|fault| vehicle.refuse(fault))?,
        sources,
        outages: frame.outages(),
        imu_failures: ImuFailures::default(),
        wind_speed: current,
        estimator: estimator_setup(config, on_board, source_fields.date),
        arming: &config.arming,
        guidance: &config.guidance,
        output: &config.output,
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

/// This `water` with the current and the waves of the `source`, which begin at the origin of the `plane`.
fn water(source: &WaterFields, plane: TangentPlane, water: &Water) -> Result<Water, FlightError> {
    let CurrentConfig {
        to_north_m_s,
        to_east_m_s,
    } = source.current;
    let section = Section::new("[source.current]");
    let current: Vec3<Ned, LinearVelocity> = Vec3::north_east_down::<velocity::meter_per_second>(
        section.finite("to_north_m_s", to_north_m_s)?,
        section.finite("to_east_m_s", to_east_m_s)?,
        0.0,
    );
    let waves = source
        .waves
        .map(|config| waves(config, plane, source.seed))
        .transpose()?;
    Ok(Water {
        current,
        waves,
        ..water.clone()
    })
}

fn waves(config: WavesConfig, plane: TangentPlane, seed: u64) -> Result<Waves, FlightError> {
    let section = Section::new("[source.waves]");
    let WavesConfig {
        height_m,
        period_s,
        towards_deg,
    } = config;
    let towards = Angle::new::<angle::degree>(section.within("towards_deg", towards_deg, &(-360.0..=360.0))?);
    let height = Length::new::<length::meter>(section.zero_or_more("height_m", height_m)?);
    let period = Time::new::<time::second>(section.more_than_zero("period_s", period_s)?);
    Waves::on_plane(plane, towards, height, period, Seed::single(seed)).map_err(|error| section.refuse(error))
}

/// Refuses a current against which the boat can't keep the `speed` of its missions.
fn check_current(current: Velocity, speed: Velocity) -> Result<(), FlightError> {
    let number = |speed: Velocity| speed.get::<velocity::meter_per_second>();
    let (current, speed) = (number(current), number(speed));
    if current + speed <= FASTEST {
        return Ok(());
    }
    Err(Section::new("[source.current]").refuse(format!(
        "it flows at {current:.1} m/s. The boat goes {FASTEST:.1} m/s through the water at most, and its missions need \
         {speed:.1} m/s over the ground against it"
    )))
}

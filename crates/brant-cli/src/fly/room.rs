//! The flight of a multirotor in a room, in a frame that is nowhere on the Earth.

use brant_flight::{ControlFault, MultirotorPilot, indoor_health_limits, indoor_lost_limits, x500};
use strapdown::nalgebra::SVector;
use strapdown::uom::si::f64::{Length, Time};
use strapdown::uom::si::length;
use strapdown::{Micros, TangentPlane, Vec3};
use strapdown_physics::{Earth, Environment, FlightDynamics, Ground, Multirotor, Simulator, SimulatorConfig};

use super::error::{FlightError, Section};
use super::gains;
use super::imu_failure::ImuFailures;
use super::local::{LocalFrame, LocalNavigation, LocalSite, LocalStyle};
use super::mission::{self, FenceOrigin, Orders, Setup, Site};
use super::navigation::EstimatorSetup;
use super::sources::Sources;
use super::start_uncertainty::Shown;
use super::summary::FlightSummary;
use super::vehicle::{SimulatedVehicle, X500};
use super::world::SimulatorFields;
use super::{check_wind, start_uncertainty, world};
use crate::around::Around;
use crate::config::{FlightConfig, FlightVehicleConfig, LocalFrameConfig, SensorsConfig, VehicleKind};
use crate::participation::Invited;

/// How high above the start a return is flown at least, in metres. It has to be below the ceiling.
const RETURN_HEIGHT: f64 = 1.5;

/// Flies as `config` says.
pub(super) fn fly(
    config: &FlightConfig,
    frame: &LocalFrameConfig,
    sources: Sources,
    invited: Invited<'_>,
) -> Result<FlightSummary, FlightError> {
    if sources != Sources::All {
        return Err(
            Section::new("[navigation]").refuse("a budget needs a flight on the Earth, and not in a local frame")
        );
    }
    let orders = orders_of(config)?;
    mission::fly(setup(config, frame)?, orders, invited)
}

/// Refuses what [`fly`] would refuse, and too much wind. Nothing is written.
pub(super) fn check(config: &FlightConfig, frame: &LocalFrameConfig) -> Result<(), FlightError> {
    let orders = orders_of(config)?;
    let source = world::simulator_source(&config.source)?;
    check_wind::<X500>(
        &config.vehicle,
        &source,
        Length::default(),
        x500::indoor_manoeuvres().line_speed,
    )?;
    mission::check(&setup(config, frame)?, orders)
}

/// How long the flight should take.
pub(super) fn expected(config: &FlightConfig) -> Result<Time, FlightError> {
    let source = world::simulator_source(&config.source)?;
    let wind_speed = world::mean_wind(&source.wind)?.norm();
    let speed = x500::indoor_manoeuvres().line_speed;
    mission::expected::<X500>(FenceOrigin::OfTheFrame, speed, wind_speed, orders_of(config)?)
}

/// What to say if a single sensor shows the height that is wrong over furniture or in other weather.
pub(super) fn height_warning(config: &FlightConfig, frame: &LocalFrameConfig) -> Option<String> {
    let sensors = config.sensors_on_board();
    if frame.pose.is_none_or(|pose| pose.shows_height) {
        return None;
    }
    let what = match (&sensors.range, &sensors.baro) {
        (Some(_), None) => {
            "only `[sensors.range]` shows the height, and it measures to whatever is below. Over a table, the vehicle climbs, and \
             often no failsafe notices. If one does, its descent can miss the landing, and the vehicle can climb again. Add \
             `[sensors.baro]`, or take a pose with a height"
        }
        (None, Some(_)) => {
            "only `[sensors.baro]` shows the height, and it changes with the weather, by as much as 20 cm in a minute. Add \
             `[sensors.range]`, or take a pose with a height"
        }
        _ => return None,
    };
    Some(format!("{what}. See \"Sources of positions\" in the guide for details"))
}

/// Whether a flight could be in a room, as far as its `config` for the Earth says. It would still need `[navigation.pose]`.
pub(super) fn would_do_for(config: &FlightConfig) -> bool {
    let Ok(source) = world::simulator_source(&config.source) else {
        return false;
    };
    let faults = faults_on_the_earth(&source);
    orders_of(config).is_ok()
        && LocalFrame::would_take(&config.estimator, &config.arming, config.sensors.as_ref(), &faults)
}

/// What a ground station calls the only vehicle that flies in a room.
const KIND: brant_mavlink::VehicleKind = brant_mavlink::VehicleKind::Multirotor;

/// The mission file, or the ground station.
pub(super) fn orders_of(config: &FlightConfig) -> Result<Orders<'_>, FlightError> {
    if config.vehicle.kind() != VehicleKind::Multirotor {
        return Err(Section::new("[vehicle]").refuse("kind: only the multirotor flies in a local frame"));
    }
    if !config.leg.is_empty() {
        return Err(Section::new("[[leg]]").refuse("a flight in a local frame has none"));
    }
    if config.route.is_some() {
        return Err(Section::new("[route]").refuse("a flight in a local frame needs a mission file"));
    }
    mission::orders(config.mission.as_ref(), config.mavlink.as_ref(), true, KIND)
}

/// Whether each fault is asked for that only means something on the Earth.
const fn faults_on_the_earth(source: &SimulatorFields<'_>) -> [(&'static str, bool); 3] {
    [
        ("gnss_outage", source.gnss_outage.is_some()),
        ("mag_outage", source.mag_outage.is_some()),
        ("gnss_drift", source.gnss_drift.is_some()),
    ]
}

pub(super) fn setup<'a>(config: &'a FlightConfig, frame: &LocalFrameConfig) -> Result<Setup<'a, X500>, FlightError> {
    let source = world::simulator_source(&config.source)?;
    LocalFrame::check_faults(&faults_on_the_earth(&source))?;
    let frame = LocalFrame::new(frame, config.mavlink.as_ref())?;
    let sensors = config.sensors_on_board();
    let shown = Shown::all(frame.shows_start());
    let world = at_rest(&source, &frame, &sensors)?;
    let vehicle = Section::new("[vehicle]");
    let style = style(&frame, &config.vehicle).map_err(gains::refuse)?;
    let site = LocalSite::new(&frame, &sensors, world.state(), style)
        .map_err(|error| vehicle.refuse(error))?
        .told_by(&config.start_uncertainty);
    Ok(Setup {
        site: Site::Local(Box::new(site)),
        world,
        around: Around {
            surroundings: world::surroundings_in_a_room(&source)?,
            plane: TangentPlane::local(),
            ground: Length::default(),
            body: X500::body(),
            water: None,
        },
        law: X500::attitude_law(config)?,
        sources: Sources::All,
        outages: frame.outages(),
        imu_failures: ImuFailures::new(config)?,
        wind_speed: world::mean_wind(&source.wind)?.norm(),
        estimator: EstimatorSetup::of(config, None),
        arming: &config.arming,
        failsafe: &config.failsafe,
        shown,
        start_sigmas: start_uncertainty::in_a_room(&config.start_uncertainty, shown)?,
        guidance: &config.guidance,
        signals: config.signals.as_ref(),
        output: &config.output,
        seed: source.seed,
    })
}

/// It stands on the floor with its rotors off.
fn at_rest(
    source: &world::SimulatorFields<'_>,
    frame: &LocalFrame,
    sensors: &SensorsConfig,
) -> Result<Simulator<Multirotor, 4>, FlightError> {
    let section = Section::new("[navigation]");
    let room = Environment {
        earth: Earth::local(),
        wind: world::wind(&source.wind, source.seed)?,
        magnetic_field: Vec3::zeros(),
    };
    let airframe = X500::airframe().map_err(|error| section.refuse(error))?;
    let (floor, off) = (Ground::grass(frame.ground), SVector::zeros());
    let dynamics = FlightDynamics::on_ground(airframe, room, floor, frame.place(), frame.heading, off, Micros(0))
        .map_err(|error| section.refuse(error))?;
    let suite = frame.suite(sensors, source.seed)?;
    Simulator::new(dynamics, suite, X500::actuators_off(), SimulatorConfig::default())
        .map_err(|error| section.refuse(error))
}

fn style(frame: &LocalFrame, vehicle: &FlightVehicleConfig) -> Result<LocalStyle<MultirotorPilot>, ControlFault> {
    let manoeuvres = x500::indoor_manoeuvres();
    Ok(LocalStyle {
        speed: manoeuvres.line_speed,
        pilot: MultirotorPilot::new(X500::control(vehicle)?, manoeuvres)?,
        health: indoor_health_limits(),
        lost: indoor_lost_limits(),
        return_height: Length::new::<length::meter>(RETURN_HEIGHT),
        navigation: LocalNavigation::AboveFloor(frame.ground),
    })
}

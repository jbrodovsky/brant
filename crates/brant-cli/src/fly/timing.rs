//! What the sensors and the filter of a flight or a trip do in a second, while the vehicle stands.

use strapdown::{Estimator, LocalConfig, Micros, NavError};

use super::boat::{self, Otter};
use super::error::{FlightError, Section};
use super::film::{self, Shutter};
use super::mission::{Setup, estimator_at_rest};
use super::mission_vehicle::{MissionVehicle, World};
use super::navigation::{EstimatorSetup, Navigation};
use super::sources::Sources;
use super::vehicle::{Aerosonde, SimulatedVehicle, X500};
use super::world::{self, Start, simulator_source};
use super::{SAMPLE, SAMPLES_PER_COMMAND, refuse_camera_on_legs, room, start_of, start_uncertainty};
use crate::config::{FlightConfig, SailConfig, VehicleKind};
use crate::timing::{DURATION, LoopTiming, SensorKind, Tally, Timing};

/// The timing of a flight.
///
/// # Errors
///
/// Returns the [`FlightError`] that a flight would return for its start, its sensors or its estimator.
pub(crate) fn of_a_flight(config: &FlightConfig) -> Result<Timing, FlightError> {
    if let Some(frame) = &config.local_frame {
        return of_a_setup(room::setup(config, frame)?);
    }
    match config.vehicle.kind() {
        VehicleKind::Multirotor => on_the_earth::<X500>(config),
        VehicleKind::FixedWing => on_the_earth::<Aerosonde>(config),
    }
}

/// The timing of a trip.
///
/// # Errors
///
/// As for [`of_a_flight`].
pub(crate) fn of_a_trip(config: &SailConfig) -> Result<Timing, FlightError> {
    of_a_setup::<Otter>(boat::setup(config, Sources::All)?)
}

fn on_the_earth<V: SimulatedVehicle>(config: &FlightConfig) -> Result<Timing, FlightError> {
    let source = simulator_source(&config.source)?;
    let start = Start::on_the_ground::<V>(&start_of(config, &source)?)?;
    let world = if config.leg.is_empty() {
        world::simulator_at_rest::<V>(config, &source, &start, Sources::All)?
    } else {
        refuse_camera_on_legs(config)?;
        // It is in the air from the start, and needs no sensor to get there.
        world::standing::<V>(&config.sensors_on_board(), &source, &start, Sources::All)?
    };
    let setup = EstimatorSetup::of(config, source.date);
    let sigmas = if config.leg.is_empty() {
        start_uncertainty::at_rest(&config.start_uncertainty)?
    } else {
        start_uncertainty::in_the_air(&config.start_uncertainty)?
    };
    let estimator_start = world::estimator_start(world.state(), &start.plane, Sources::All, sigmas);
    let estimator = setup.make(&estimator_start)?;
    let shutter = shutter_of(&setup)?;
    run(world, estimator, filter_of(&setup, false)?, shutter)
}

fn of_a_setup<V: MissionVehicle>(setup: Setup<'_, V>) -> Result<Timing, FlightError> {
    let estimator = estimator_at_rest(&setup)?;
    let filter = match &estimator {
        // It steps with each of its measurements.
        Navigation::Planar(_) => None,
        Navigation::Local(_) => filter_of(&setup.estimator, true)?,
        _ => filter_of(&setup.estimator, false)?,
    };
    let shutter = shutter_of(&setup.estimator)?;
    run(setup.world, estimator, filter, shutter)
}

/// When the camera takes its pictures, if there is one.
fn shutter_of(setup: &EstimatorSetup<'_>) -> Result<Option<Shutter>, FlightError> {
    setup.sensors.camera.as_ref().map(film::shutter).transpose()
}

/// The time between two steps of the filter without a measurement.
fn filter_of(setup: &EstimatorSetup<'_>, is_local: bool) -> Result<Option<Micros>, FlightError> {
    let config = setup.config.ins_config();
    let config = config.map_err(|error| Section::new("[estimator]").refuse(error))?;
    let interval = if is_local {
        LocalConfig::new(config.noise).filter_interval
    } else {
        config.filter_interval
    };
    Ok(Some(interval))
}

fn run(
    world: impl World,
    estimator: Navigation,
    filter: Option<Micros>,
    shutter: Option<Shutter>,
) -> Result<Timing, FlightError> {
    let commands = Micros(SAMPLE.0.saturating_mul(SAMPLES_PER_COMMAND.into()));
    let loops = [
        ("attitude control", Some(SAMPLE)),
        ("filter", filter),
        ("guidance", Some(commands)),
    ];
    let loops = loops
        .into_iter()
        .filter_map(|(name, interval)| Some(LoopTiming::new(name, interval?)));
    let tally = tally(world, estimator, shutter).map_err(|error| Section::new("[sensors]").refuse(error))?;
    Ok(tally.timing(loops.collect()))
}

fn tally(mut world: impl World, mut estimator: Navigation, mut shutter: Option<Shutter>) -> Result<Tally, NavError> {
    let mut tally = Tally::default();
    while world.time() < DURATION {
        world.advance(Micros(world.time().0.saturating_add(SAMPLE.0)))?;
        while let Some(event) = world.next()? {
            tally.add_event(&event);
            tally.estimate(|tally| estimator.handle(&event, &mut |report| tally.add_report(&report)))?;
        }
        // The pictures are for whoever looks at them, and no filter gets them. Nobody has to draw them to count them.
        let now = world.time();
        if shutter.as_mut().is_some_and(|shutter| shutter.opens(now)) {
            tally.add(SensorKind::CAMERA, 0, now, now);
        }
    }
    tally.estimate(|tally| estimator.finish(&mut |report| tally.add_report(&report)))?;
    Ok(tally)
}

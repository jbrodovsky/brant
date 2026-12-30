//! Flights with Brant, by the same code as `brant fly`.

use std::path::Path;

use brant_cli::config::{FlightConfig, FlightSource};
use brant_cli::fly::{self, FlightError, FlightSummary};
use strapdown::nalgebra::Vector3;
use strapdown::uom::si::{length, velocity};
use strapdown::{Geodetic, NavSolution};
use strapdown_cli::log::{FlightTruth, LogItem, LogReader};

use crate::CompareError;
use crate::degradation::{Degradation, lift_off};
use crate::flight::{Contact, Contender, EstimateError, Flight, Frame};

/// The time from one point of the log to the next, in seconds.
const INTERVAL: f64 = 0.02;

/// Flies the mission of `config` with this `seed`, and leaves the log in `folder`. The sensors are lost as `degradation`
/// says; what is worse from the start is already in the config.
///
/// To know when it lifts off, it flies twice: until a sensor is lost, both flights are the same.
///
/// # Errors
///
/// Returns a [`CompareError`] if the config can't be used, or if the log can't be written or read.
pub fn fly(config: &FlightConfig, degradation: &Degradation, seed: u64, folder: &Path) -> Result<Flight, CompareError> {
    let flight = fly_once(config, seed, folder)?;
    let Some(lift_off) = lift_off(&flight).filter(|_| degradation.has_losses()) else {
        return Ok(flight);
    };
    let mut config = config.clone();
    degradation.lose(&mut config, lift_off);
    fly_once(&config, seed, folder)
}

fn fly_once(config: &FlightConfig, seed: u64, folder: &Path) -> Result<Flight, CompareError> {
    let mut config = config.clone();
    if let FlightSource::Simulator { seed: config_seed, .. } = &mut config.source {
        *config_seed = seed;
    }
    config.output.solution_interval_s = INTERVAL;
    folder.clone_into(&mut config.output.folder);
    let start = Geodetic::from_ecef(&fly::multirotor_on_the_ground(&config)?.state().position)?;
    // The vehicle stands on its feet, and heights are from the ground.
    let frame = Frame::new(start);
    let (summary, log, mut problems) = match fly::run(&config) {
        Ok(summary) => (summary, folder.join("flight.mcap"), Vec::new()),
        Err(FlightError::EndedBadly {
            part,
            cause,
            summary,
            log: Ok(log),
            ..
        }) => (*summary, log, vec![format!("{part}: {cause}")]),
        Err(error) => return Err(error.into()),
    };
    problems.extend(failsafes(&summary));
    let mut flight = Flight {
        contender: Contender::Brant,
        seed,
        truth: Vec::new(),
        estimates: Vec::new(),
        contact: contact(&summary),
        problems,
        warnings: Vec::new(),
    };
    read(&log, &frame, &mut flight)?;
    Ok(flight)
}

fn failsafes(summary: &FlightSummary) -> Vec<String> {
    let mission = summary.mission.as_ref();
    let failsafes = mission.map_or(&[][..], |mission| mission.failsafes.as_slice());
    let words =
        |(time, failsafe): &(strapdown::Micros, _)| format!("failsafe at {:.1} s: {failsafe}", time.as_seconds());
    failsafes.iter().map(words).collect()
}

fn contact(summary: &FlightSummary) -> Option<Contact> {
    let touchdown = summary.mission.as_ref()?.touchdown?;
    Some(Contact {
        time: touchdown.time,
        sink_rate: touchdown.sink_rate.get::<velocity::meter_per_second>(),
    })
}

/// Adds the truth and the estimates of the log at `path` to `flight`.
fn read(path: &Path, frame: &Frame, flight: &mut Flight) -> Result<(), CompareError> {
    let mut last = None;
    for record in LogReader::open(path)? {
        match record?.item {
            LogItem::Solution { solution, .. } => last = Some(solution),
            LogItem::Truth(truth) => {
                flight.truth.push(frame.true_point(truth.time, &truth.state)?);
                if let Some(solution) = last.take().filter(|solution| solution.time == truth.time) {
                    flight.estimates.push(estimate_error(frame, &solution, &truth));
                }
            }
            _ => {}
        }
    }
    Ok(())
}

fn estimate_error(frame: &Frame, solution: &NavSolution, truth: &FlightTruth) -> EstimateError {
    EstimateError {
        time: solution.time,
        position: frame.difference(&solution.position, &truth.state.position),
        position_deviation: Vector3::from(solution.position_covariance.standard_deviations::<length::meter>()),
        velocity: frame.velocity(&solution.velocity) - frame.velocity(&truth.state.velocity),
        velocity_deviation: Vector3::from(
            solution
                .velocity_covariance
                .standard_deviations::<velocity::meter_per_second>(),
        ),
    }
}

//! What a flight can show its navigation filter, and where its errors come from at each time, from a single run.
//!
//! To the filter of a flight on the Earth each error adds a part of its own to the covariance, and how large it is doesn't matter for that. So one run
//! without any errors is enough: the vehicle flies the way of the config once, and strapdown's analyses go through its log. [`observe`] says which of
//! the filter's states the measurements show, and what the vehicle did that shows them. [`error_budget`] says how large the errors
//! are at each time, how large the filter says they are, and what they come from. [`budget`](crate::budget) measures the same with many flights,
//! without taking the filter to be linear, but only for the position and for the whole flight.

use std::path::Path;

use strapdown::uom::si::f64::Time;
use strapdown::uom::si::time::second;
use strapdown::{Geodetic, Micros, TangentPlane};
use strapdown_cli::log::{LogItem, LogReader};
use strapdown_cli::simulation::{
    BudgetReport, ObservabilityReport, SimulationError, error_budget_of_log, observability_of_log,
};

use crate::config::{Date, EstimatorConfig, FlightSource, SailSource, SensorsConfig};
use crate::fly::sensors::all_errors;
use crate::study::{OwnFolder, Study, StudyConfig, StudyError, without_errors};

/// About so many moments a budget has.
const MOMENTS: u64 = 100;

/// What the measurements of a run show.
#[derive(Clone, Debug, PartialEq)]
pub struct Observed {
    /// The states that they show, and what the vehicle does that shows them.
    pub report: ObservabilityReport,
    /// Where the vehicle is at each of the times of the report.
    pub places: Vec<PlaceAt>,
}

/// Where a vehicle is at one time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaceAt {
    /// The time since the start of the log.
    pub time: Micros,
    /// How far north, east and down of its start it is, in metres.
    pub ned_m: [f64; 3],
}

/// Says which states of the filter in `study` its measurements show, how well, and what the vehicle does that shows them.
///
/// It is about the filter of the first IMU. The output folder of the config is left alone.
///
/// # Errors
///
/// Returns a [`StudyError`] if the vehicle can't get to the end of its way, and if its filter can't be analysed: that needs an extended Kalman filter on
/// the Earth.
pub fn observe(study: &Study<'_>) -> Result<Observed, StudyError> {
    let filter = AnalysedFilter::of(study.config())?;
    let folder = OwnFolder::new();
    let run = without_errors(study, folder.path())?;
    let report = first(observability_of_log(&run.log, filter.date, &[filter.estimator])?)?;
    let places = places_at(&run.log, &report.times_s)?;
    Ok(Observed { report, places })
}

/// Where the vehicle in `log` is when each of these times has come.
fn places_at(log: &Path, times_s: &[f64]) -> Result<Vec<PlaceAt>, StudyError> {
    let mut places = Vec::new();
    let mut start = None;
    for record in LogReader::open(log).map_err(SimulationError::from)? {
        let LogItem::Truth(truth) = record.map_err(SimulationError::from)?.item else {
            continue;
        };
        let plane = match &start {
            Some(plane) => plane,
            None => start.insert(TangentPlane::new(
                Geodetic::from_ecef(&truth.state.position).map_err(|_| StudyError::OtherFilter)?,
            )),
        };
        if times_s
            .get(places.len())
            .is_some_and(|time_s| truth.time.as_seconds() >= *time_s)
        {
            let place = plane.to_local(&truth.state.position);
            places.push(PlaceAt {
                time: truth.time,
                ned_m: (*place.si()).into(),
            });
        }
    }
    Ok(places)
}

/// Says how large the errors of the filter in `study` are at each time, how large it says that they are, and what they come from.
///
/// There are about a hundred moments, a whole number of seconds apart. It is about the filter of the first IMU, and the output folder of the config is
/// left alone.
///
/// # Errors
///
/// Those of [`observe`], and if there are several receivers of GNSS or if the filter has a block of states of one's own.
pub fn error_budget(study: &Study<'_>) -> Result<BudgetReport, StudyError> {
    let filter = AnalysedFilter::of(study.config())?;
    let errors = all_errors(&filter.sensors)?;
    let folder = OwnFolder::new();
    let run = without_errors(study, folder.path())?;
    let whole_seconds = run.duration.0.div_ceil(1_000_000);
    let interval = Time::new::<second>(whole_seconds.div_ceil(MOMENTS).max(1) as f64);
    first(error_budget_of_log(
        &run.log,
        filter.date,
        &[filter.estimator],
        &errors,
        interval,
    )?)
}

fn first<R>(reports: Vec<R>) -> Result<R, StudyError> {
    let first = reports.into_iter().next();
    first.ok_or(StudyError::Analysis(SimulationError::NoEstimator))
}

/// What the analyses need of a config.
struct AnalysedFilter {
    estimator: EstimatorConfig,
    sensors: SensorsConfig,
    date: Option<Date>,
}

impl AnalysedFilter {
    fn of(config: &StudyConfig) -> Result<Self, StudyError> {
        let (sensors, estimators, date) = match config {
            StudyConfig::Flight(config) if config.local_frame.is_none() => {
                let date = match config.source {
                    FlightSource::Simulator { date, .. } => date,
                    _ => None,
                };
                (config.sensors_on_board(), config.estimators(), date)
            }
            StudyConfig::Sail(config) if config.local_frame.is_none() => {
                let date = match config.source {
                    SailSource::Simulator { date, .. } => date,
                    _ => None,
                };
                let sensors = config.sensors_on_board();
                let estimators = sensors.estimators(&config.estimator, &config.for_every_imu);
                (sensors, estimators, date)
            }
            _ => return Err(StudyError::OtherFilter),
        };
        let estimator = estimators.into_iter().next();
        Ok(Self {
            estimator: estimator.ok_or(StudyError::Analysis(SimulationError::NoEstimator))?,
            sensors,
            date,
        })
    }
}

/// The section of the config that sets the sensor behind a `source` of errors, such as `sensors.gnss` for `GNSS velocity noise`. `None` for the start and for the wind,
/// which no sensor makes.
pub fn section_of(source: &str) -> Option<&'static str> {
    const SECTIONS: [(&str, &str); 7] = [
        ("accelerometer", "sensors.imu"),
        ("gyroscope", "sensors.imu"),
        ("GNSS", "sensors.gnss"),
        ("barometer", "sensors.baro"),
        ("magnetometer", "sensors.mag"),
        ("airspeed", "sensors.airspeed"),
        ("range", "sensors.range"),
    ];
    let of_this_sensor = |(sensor, _): &&(&str, &str)| source.starts_with(sensor);
    SECTIONS.iter().find(of_this_sensor).map(|(_, section)| *section)
}

/// The tables of a `budget`, for a person. The first one has about ten of its moments.
pub fn text_of(budget: &BudgetReport) -> String {
    let step = budget.moments.len().div_ceil(10).max(1);
    // The last one is always there.
    let from_the_end = budget.moments.iter().rev().step_by(step).cloned();
    let mut moments: Vec<_> = from_the_end.collect();
    moments.reverse();
    BudgetReport {
        moments,
        ..budget.clone()
    }
    .to_string()
}

//! Whether an autopilot knows how wrong it is.
//!
//! Each axis counts on its own, with the variance that the autopilot states for it, because PX4 publishes no more than
//! those. With an error `e` and a stated standard deviation `s`, along north, east and down:
//!
//! ```text
//! NEES = mean of e^2 / s^2                       1 is right, more is too sure, less is too cautious
//! log score = mean of (ln(2 pi s^2) + e^2 / s^2) / 2      lower is better, and a vague filter doesn't get away
//! ```
//!
//! The distance of Wasserstein needs many flights. At one place of the route, their errors have a mean `m` and a
//! deviation `d`, and a filter that is right would have a mean of zero and `d = s`. Between the two normal distributions:
//!
//! ```text
//! W2^2 = m^2 + (s - d)^2                          in square metres, and 0 is right
//! ```
//!
//! With `n` flights, `m` and `d` are themselves uncertain by about `s / sqrt(n)`, so even a perfect filter isn't at 0.

use std::f64::consts::TAU;

use strapdown::nalgebra::Vector3;

use crate::flight::{EstimateError, Flight};
use crate::route::Passage;
use crate::score::Spread;

/// Every so many metres of the route count, so that neighbours aren't almost the same.
const EVERY: usize = 5;

/// How good one flight's estimates were along the route.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Honesty {
    /// The level error of the position, in metres.
    pub level: Option<Spread>,
    /// The error of the height, in metres.
    pub height: Option<Spread>,
    /// The NEES of the position.
    pub position_nees: Option<f64>,
    /// The NEES of the velocity.
    pub velocity_nees: Option<f64>,
    /// The log score of the position.
    pub position_log_score: Option<f64>,
}

impl Honesty {
    /// That of `flight` at its `passages` of the route.
    pub fn new(flight: &Flight, passages: &[Passage]) -> Self {
        let errors = errors_along(flight, passages);
        let position = |error: &EstimateError| (error.position, error.position_deviation);
        let velocity = |error: &EstimateError| (error.velocity, error.velocity_deviation);
        Self {
            level: Spread::of(errors.iter().map(|error| error.position.xy().norm())),
            height: Spread::of(errors.iter().map(|error| error.position.z)),
            position_nees: mean_over_axes(errors.iter().map(position), squared_deviations),
            velocity_nees: mean_over_axes(errors.iter().map(velocity), squared_deviations),
            position_log_score: mean_over_axes(errors.iter().map(position), log_score),
        }
    }
}

/// `error^2 / deviation^2`.
fn squared_deviations(error: f64, deviation: f64) -> f64 {
    (error / deviation).powi(2)
}

fn log_score(error: f64, deviation: f64) -> f64 {
    f64::midpoint((TAU * deviation * deviation).ln(), squared_deviations(error, deviation))
}

/// The mean of `score` over all axes of all `pairs` of an error and its stated deviation.
fn mean_over_axes(
    pairs: impl Iterator<Item = (Vector3<f64>, Vector3<f64>)>,
    score: impl Fn(f64, f64) -> f64,
) -> Option<f64> {
    mean(pairs.map(|(error, deviation)| error.zip_map(&deviation, &score).mean()))
}

fn mean(numbers: impl Iterator<Item = f64>) -> Option<f64> {
    let (count, sum) = numbers.fold((0.0, 0.0), |(count, sum), number| (count + 1.0, sum + number));
    (count > 0.0).then(|| sum / count)
}

/// The estimates at every fifth metre of the route.
fn errors_along(flight: &Flight, passages: &[Passage]) -> Vec<EstimateError> {
    let at = |passage: &Passage| {
        let time = flight.truth.get(passage.index)?.time;
        let next = flight.estimates.partition_point(|error| error.time < time);
        flight.estimates.get(next).copied()
    };
    passages.iter().step_by(EVERY).filter_map(at).collect()
}

/// The [distance of Wasserstein](self) between the errors that an autopilot states and those that it makes, in metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wasserstein {
    /// How many flights it is from.
    pub flights: usize,
    /// Of the level position: the root of the sum for north and east, as a mean over the route.
    pub level: f64,
    /// Of the height, as a mean over the route.
    pub height: f64,
}

impl Wasserstein {
    /// That over all `flights` of one autopilot, each with its passages. Only the part of the route that all of them
    /// flew counts. `None` if there are fewer than two flights.
    pub fn new(flights: &[(&Flight, &[Passage])]) -> Option<Self> {
        if flights.len() < 2 {
            return None;
        }
        let errors: Vec<_> = flights
            .iter()
            .map(|(flight, passages)| errors_along(flight, passages))
            .collect();
        let stations = errors.iter().map(Vec::len).min()?;
        let squares: Vec<_> = (0..stations)
            .map(|station| squares_at(errors.iter().filter_map(|errors| errors.get(station))))
            .collect();
        Some(Self {
            flights: flights.len(),
            level: mean(squares.iter().map(|square| (square.x + square.y).sqrt()))?,
            height: mean(squares.iter().map(|square| square.z.sqrt()))?,
        })
    }
}

/// `W2^2` for each axis, over the errors of several flights at one place.
fn squares_at<'a>(errors: impl Iterator<Item = &'a EstimateError> + Clone) -> Vector3<f64> {
    let count = errors.clone().map(|_| 1.0).sum::<f64>();
    let mean = errors.clone().map(|error| error.position).sum::<Vector3<f64>>() / count;
    let stated = errors
        .clone()
        .map(|error| error.position_deviation)
        .sum::<Vector3<f64>>()
        / count;
    let squares = errors
        .map(|error| (error.position - mean).map(|off| off * off))
        .sum::<Vector3<f64>>();
    let made = squares.map(|sum| (sum / (count - 1.0)).sqrt());
    mean.map(|mean| mean * mean) + (stated - made).map(|off| off * off)
}

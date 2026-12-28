//! What a source says of a vehicle that stands, for as long as it agrees with itself.

use strapdown::Micros;
use strapdown::estimate::consistency::nees;
use strapdown::nalgebra::{Matrix3, Vector3};

/// For how long a source has to be heard until it is believed, and how long it may be silent. The sentences of
/// [`SensorProblem`](strapdown::SensorProblem) say the same.
pub(super) const HEARD_ENOUGH: Micros = Micros(5_000_000);

/// The squares of three independent numbers with a deviation of 1 add up to more than this once in a million times.
const MOST_OF_THREE: f64 = 30.664_849_706_213_6;

/// The length of `difference`, if it is more than errors with this `covariance` explain.
pub(super) fn beyond_doubt(difference: &Vector3<f64>, covariance: &Matrix3<f64>) -> Option<f64> {
    let squares = nees(difference, covariance, &Vector3::zeros()).ok()?;
    (squares > MOST_OF_THREE).then(|| difference.norm())
}

/// Why a source can't be believed yet. The number is how far it was off, in SI units.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Disbelief {
    Silent,
    HeardFor(Micros),
    Disagrees(f64),
}

/// What has been heard without a long silence and without a contradiction.
#[derive(Debug, Clone, Copy)]
struct Heard {
    since: Micros,
    last_at: Micros,
    count: f64,
    /// The mean of about the last [`HEARD_ENOUGH`].
    mean: Vector3<f64>,
    /// How uncertain **one** measurement is. The errors of a source can last, so the mean is hardly better.
    covariance: Matrix3<f64>,
    /// The mean when the source had been heard for long enough. A vehicle that creeps away is found by it.
    first: Option<Vector3<f64>>,
}

impl Heard {
    fn is_enough(&self) -> bool {
        self.last_at.since(self.since).is_some_and(|time| time >= HEARD_ENOUGH)
    }

    /// Moves the mean towards a measurement that is `offset` away from it.
    fn average(&mut self, measured_at: Micros, offset: &Vector3<f64>, covariance: &Matrix3<f64>) {
        let interval = measured_at.since(self.last_at).unwrap_or_default();
        self.last_at = measured_at;
        self.count += 1.0;
        let share = (interval.as_seconds() / HEARD_ENOUGH.as_seconds()).max(self.count.recip());
        self.mean += offset * share;
        self.covariance += (covariance - self.covariance) * share;
        if self.first.is_none() && self.is_enough() {
            self.first = Some(self.mean);
        }
    }
}

/// Averages what one source measures, and starts over when that contradicts what it said before.
#[derive(Debug, Clone, Copy, Default)]
pub(super) struct Agreement {
    heard: Option<Heard>,
    /// How far off the measurement was that it started over with, if that was the reason.
    strayed: Option<f64>,
}

impl Agreement {
    pub(super) fn forget(&mut self) {
        *self = Self::default();
    }

    /// Takes in a measurement, if it is newer than the one before, and says whether it was.
    ///
    /// `offset_from` says how far it is from a given place, so that an angle can go round.
    pub(super) fn hear(
        &mut self,
        measured_at: Micros,
        offset_from: impl Fn(&Vector3<f64>) -> Vector3<f64>,
        covariance: &Matrix3<f64>,
    ) -> bool {
        if self.heard.is_some_and(|heard| measured_at <= heard.last_at) {
            return false;
        }
        let recent = self.heard.as_mut().filter(|heard| !is_silent(heard, measured_at));
        let mut off_by = None;
        if let Some(heard) = recent {
            let reference = heard.first.unwrap_or(heard.mean);
            off_by = beyond_doubt(&offset_from(&reference), &(covariance + heard.covariance));
            if off_by.is_none() {
                heard.average(measured_at, &offset_from(&heard.mean), covariance);
                return true;
            }
        }
        self.strayed = off_by;
        self.heard = Some(Heard {
            since: measured_at,
            last_at: measured_at,
            count: 1.0,
            mean: offset_from(&Vector3::zeros()),
            covariance: *covariance,
            first: None,
        });
        true
    }

    /// The mean, and how uncertain one measurement is.
    pub(super) fn result(&self, now: Micros) -> Result<(Vector3<f64>, Matrix3<f64>), Disbelief> {
        let heard = self.heard.filter(|heard| !is_silent(heard, now));
        let heard = heard.ok_or(Disbelief::Silent)?;
        if heard.is_enough() {
            return Ok((heard.mean, heard.covariance));
        }
        let time = heard.last_at.since(heard.since).unwrap_or_default();
        Err(self.strayed.map_or(Disbelief::HeardFor(time), Disbelief::Disagrees))
    }
}

fn is_silent(heard: &Heard, now: Micros) -> bool {
    now.since(heard.last_at).is_some_and(|silence| silence > HEARD_ENOUGH)
}

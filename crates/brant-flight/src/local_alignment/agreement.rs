//! What a source says of a vehicle that stands, for as long as it agrees with itself.

use strapdown::estimate::consistency::nees;
use strapdown::nalgebra::{Matrix3, Vector3};
use strapdown::{Micros, SensorEvent};

/// For how long a source has to be heard until it is believed, and how long it may be silent. The sentences of
/// [`SensorProblem`](strapdown::SensorProblem) say the same.
pub(super) const HEARD_ENOUGH: Micros = Micros(5_000_000);
const SECOND: Micros = Micros(1_000_000);
/// How many full seconds that takes.
const SECONDS: usize = 5;

/// The squares of three independent numbers with a deviation of 1 add up to more than this once in a million times.
const MOST_OF_THREE: f64 = 30.664_849_706_213_6;

/// The length of `difference`, unless errors with this `covariance` explain it. Numbers that can't be compared, such as those
/// whose squares are too large, are in doubt as well.
pub(super) fn beyond_doubt(difference: &Vector3<f64>, covariance: &Matrix3<f64>) -> Option<f64> {
    match nees(difference, covariance, &Vector3::zeros()) {
        Ok(squares) if squares <= MOST_OF_THREE => None,
        _ => Some(length(difference)),
    }
}

/// The length of a vector, whose square may be too large for a number.
fn length(vector: &Vector3<f64>) -> f64 {
    let largest = vector.amax();
    if largest > 0.0 {
        largest * (vector / largest).norm()
    } else {
        largest
    }
}

/// Why a source can't be believed yet. The number is how far it was off, in SI units.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Disbelief {
    Silent,
    HeardFor(Micros),
    Disagrees(f64),
}

/// What a measurement says beside those before.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum News {
    /// Nothing, because it isn't newer.
    Old,
    /// It counts, whether it goes on from those before or is the first of new ones.
    Counts,
    /// The newest seconds are this far from the first ones, so the vehicle moves slowly.
    Moved(f64),
}

/// How the errors of a source go from one measurement to the next.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Errors {
    /// Each measurement has one of its own, so a mean of many is better than one.
    Independent,
    /// They last, so a mean is no better than one measurement.
    Lasting,
}

/// Measurements added up.
#[derive(Debug, Clone, Copy)]
struct Mean {
    count: f64,
    /// Of how far they are from the reference.
    sum: Vector3<f64>,
    covariances: Matrix3<f64>,
}

impl Mean {
    fn zero() -> Self {
        Self {
            count: 0.0,
            sum: Vector3::zeros(),
            covariances: Matrix3::zeros(),
        }
    }

    fn add(&mut self, offset: &Vector3<f64>, covariance: &Matrix3<f64>) {
        self.count += 1.0;
        self.sum += offset;
        self.covariances += covariance;
    }

    fn of_all(parts: &[Self]) -> Self {
        parts.iter().fold(Self::zero(), |all, part| Self {
            count: all.count + part.count,
            sum: all.sum + part.sum,
            covariances: all.covariances + part.covariances,
        })
    }

    /// NaN if nothing was added.
    fn mean(&self) -> Vector3<f64> {
        self.sum / self.count
    }

    /// How uncertain **one** measurement is.
    fn covariance_of_one(&self) -> Matrix3<f64> {
        self.covariances / self.count
    }

    fn covariance(&self, errors: Errors) -> Matrix3<f64> {
        match errors {
            Errors::Independent => self.covariance_of_one() / self.count,
            Errors::Lasting => self.covariance_of_one(),
        }
    }
}

/// What has been heard without a long silence and without a contradiction.
#[derive(Debug, Clone, Copy)]
struct Heard {
    since: Micros,
    last_at: Micros,
    /// When the newest measurement came.
    came_at: Micros,
    /// The first measurement. All means are from there, so that an angle can go round.
    reference: Vector3<f64>,
    /// The first [`HEARD_ENOUGH`], to compare the newest with.
    first: Mean,
    /// The newest full seconds. Those that are still to come are empty, and at the front.
    seconds: [Mean; SECONDS],
    /// The one that goes on, and when it began.
    current: Mean,
    current_since: Micros,
}

impl Heard {
    /// What begins with this measurement.
    fn since(stamps: Stamps, reference: Vector3<f64>) -> Self {
        Self {
            since: stamps.measured_at,
            last_at: stamps.measured_at,
            came_at: stamps.came_at,
            reference,
            first: Mean::zero(),
            seconds: [Mean::zero(); SECONDS],
            current: Mean::zero(),
            current_since: stamps.measured_at,
        }
    }

    fn is_enough(&self) -> bool {
        self.last_at.since(self.since).is_some_and(|time| time >= HEARD_ENOUGH)
    }

    /// The mean of the newest seconds and of the one that goes on.
    fn newest(&self) -> Mean {
        Mean::of_all(&[Mean::of_all(&self.seconds), self.current])
    }

    fn add(&mut self, stamps: Stamps, offset: &Vector3<f64>, covariance: &Matrix3<f64>) {
        self.last_at = stamps.measured_at;
        self.came_at = stamps.came_at;
        self.current.add(offset, covariance);
    }

    /// Ends the seconds that are over by `now`, and says whether there were any.
    fn end_seconds(&mut self, now: Micros) -> bool {
        let mut has_ended = false;
        // No more than there can be without a long silence.
        for _ in 0..=SECONDS {
            let end = Micros(self.current_since.0.saturating_add(SECOND.0));
            if now < end {
                break;
            }
            if end.since(self.since).is_some_and(|time| time <= HEARD_ENOUGH) {
                self.first = Mean::of_all(&[self.first, self.current]);
            }
            self.seconds.rotate_left(1);
            let [.., newest] = &mut self.seconds;
            *newest = self.current;
            self.current = Mean::zero();
            self.current_since = end;
            has_ended = true;
        }
        has_ended
    }

    /// How far the mean of the newest seconds is from that of the first, if the errors don't explain it.
    fn moved(&self, errors: Errors) -> Option<f64> {
        let newest = Mean::of_all(&self.seconds);
        if !self.is_enough() || newest.count <= 0.0 {
            return None;
        }
        let covariance = newest.covariance(errors) + self.first.covariance(errors);
        beyond_doubt(&(newest.mean() - self.first.mean()), &covariance)
    }

    /// Whether nothing has come for long. If it came later than `now`, the clock has gone back, and it says nothing.
    fn is_silent(&self, now: Micros) -> bool {
        now.since(self.last_at).is_none_or(|silence| silence > HEARD_ENOUGH)
    }
}

/// When something was measured, and when it came.
#[derive(Debug, Clone, Copy)]
pub(super) struct Stamps {
    pub(super) measured_at: Micros,
    pub(super) came_at: Micros,
}

impl From<&SensorEvent> for Stamps {
    fn from(event: &SensorEvent) -> Self {
        Self {
            // A clock that is ahead must not make all that follows look old.
            measured_at: event.measured_at.min(event.available_at),
            came_at: event.available_at,
        }
    }
}

/// Averages what one source measures, and starts over when that contradicts what it said before.
#[derive(Debug, Clone, Copy)]
pub(super) struct Agreement {
    errors: Errors,
    heard: Option<Heard>,
    /// How far off the measurement was that it started over with, if that was the reason.
    strayed: Option<f64>,
}

impl Agreement {
    pub(super) const fn new(errors: Errors) -> Self {
        Self {
            errors,
            heard: None,
            strayed: None,
        }
    }

    pub(super) const fn forget(&mut self) {
        *self = Self::new(self.errors);
    }

    /// Whether a measurement with `stamps` is no newer than the one before on the same clock.
    pub(super) fn is_old(&self, stamps: Stamps) -> bool {
        let Some(heard) = self.heard.as_ref().filter(|heard| stamps.came_at >= heard.came_at) else {
            return false;
        };
        stamps.measured_at <= heard.last_at
    }

    /// Takes in a measurement, if it is newer than the one before.
    ///
    /// `offset_from` says how far it is from a given place, so that an angle can go round.
    pub(super) fn hear(
        &mut self,
        stamps: Stamps,
        offset_from: impl Fn(&Vector3<f64>) -> Vector3<f64>,
        covariance: &Matrix3<f64>,
    ) -> News {
        // If one comes before the last one came, the clock has gone back.
        let same_clock = self.heard.as_mut().filter(|heard| stamps.came_at >= heard.came_at);
        let mut moved = None;
        let mut strayed = None;
        if let Some(heard) = same_clock {
            if stamps.measured_at <= heard.last_at {
                return News::Old;
            }
            if !heard.is_silent(stamps.measured_at) {
                if heard.end_seconds(stamps.measured_at) {
                    moved = heard.moved(self.errors);
                }
                let newest = heard.newest();
                let off_by = offset_from(&(heard.reference + newest.mean()));
                strayed = moved.or_else(|| beyond_doubt(&off_by, &(covariance + newest.covariance_of_one())));
                if strayed.is_none() {
                    heard.add(stamps, &offset_from(&heard.reference), covariance);
                    return News::Counts;
                }
            }
        }
        self.strayed = strayed;
        let mut heard = Heard::since(stamps, offset_from(&Vector3::zeros()));
        heard.add(stamps, &Vector3::zeros(), covariance);
        self.heard = Some(heard);
        moved.map_or(News::Counts, News::Moved)
    }

    /// The mean of the newest seconds, and how uncertain one measurement is.
    pub(super) fn result(&self, now: Micros) -> Result<(Vector3<f64>, Matrix3<f64>), Disbelief> {
        let heard = self.heard.as_ref().filter(|heard| !heard.is_silent(now));
        let heard = heard.ok_or(Disbelief::Silent)?;
        if heard.is_enough() {
            let newest = heard.newest();
            return Ok((heard.reference + newest.mean(), newest.covariance_of_one()));
        }
        let time = heard.last_at.since(heard.since).unwrap_or_default();
        Err(self.strayed.map_or(Disbelief::HeardFor(time), Disbelief::Disagrees))
    }
}

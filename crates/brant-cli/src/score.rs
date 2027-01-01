//! How an estimator did in one run, as a study of many runs needs it.

use strapdown::nalgebra::{Matrix3, Vector3};
use strapdown::uom::si::f64::{Angle, Length, Velocity};
use strapdown::uom::si::{angle, length, velocity};
use strapdown::{Ecef, Frame, MeasurementReport, Micros, NavSolution, Observer, Rot};
use strapdown_cli::simulation::{ErrorOverRun, ErrorSizes, Nees, RunErrors, SensorNis};
use strapdown_physics::BodyState;

use crate::size::SizeTotal;

/// A study looks at the errors so often.
pub(crate) const EVERY: Micros = Micros(1_000_000);

/// The errors of an estimator over a run, and what it said of them.
#[derive(Clone, Debug, PartialEq)]
pub struct Score {
    /// How it was at each full second of the run.
    pub moments: Vec<ScoredMoment>,
    /// Its errors over the whole run.
    pub errors: RunErrors,
    /// How far its measurements were from what it expected, for each kind.
    pub measurements: Vec<SensorNis>,
}

/// How an estimator was at one time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScoredMoment {
    /// When.
    pub time: Micros,
    /// How large its errors were.
    pub sizes: ErrorSizes,
    /// How large it took them to be: the root of the variance over all directions.
    pub stated: ErrorSizes,
    /// The squares of its errors by the uncertainties that it stated.
    pub nees: Nees,
    /// In how many directions it stated an uncertainty, where that were the fewest: 3 in space, and 1 for the heading of a vehicle on a plane.
    pub directions: u8,
}

/// The errors of a solution along north, east and down, in SI units.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Offsets {
    pub(crate) position: Vector3<f64>,
    pub(crate) velocity: Vector3<f64>,
    pub(crate) attitude: Vector3<f64>,
}

impl Offsets {
    /// Of `solution` from `truth`. `to_ned` turns the frame of both into one that is north, east and down.
    pub(crate) fn new<D: Frame>(to_ned: &Rot<Ecef, D>, truth: &BodyState, solution: &NavSolution) -> Self {
        let turned = solution.attitude.raw() * truth.attitude.raw().inverse();
        Self {
            position: *(*to_ned * (solution.position - truth.position)).si(),
            velocity: *(*to_ned * (solution.velocity - truth.velocity)).si(),
            attitude: to_ned.raw() * turned.scaled_axis(),
        }
    }

    /// What is left of them without the directions that `solution` says nothing of, and the squares of that by the uncertainties that it states.
    pub(crate) fn by_what_it_states(&self, solution: &NavSolution) -> (Self, Nees) {
        let (position, of_position) = normalize(&self.position, solution.position_covariance.si());
        let (velocity, of_velocity) = normalize(&self.velocity, solution.velocity_covariance.si());
        let (attitude, of_attitude) = normalize(&self.attitude, solution.attitude_covariance.si());
        // As if each had three directions, so that the numbers of a vehicle on a plane mean the same as those of any other.
        let nees = |normalized: f64| 3.0 * normalized * normalized;
        let seen = Self {
            position,
            velocity,
            attitude,
        };
        let nees = Nees {
            position: nees(of_position),
            velocity: nees(of_velocity),
            attitude: nees(of_attitude),
            accel_bias: None,
            gyro_bias: None,
        };
        (seen, nees)
    }
}

/// An `error` that the estimator took to have this `covariance`, both in SI units, without the directions that it doesn't estimate; and how large that
/// is in standard deviations, as the RMS over the directions.
///
/// An estimator on a plane states a variance of zero in the directions that it doesn't estimate. They don't count.
pub(crate) fn normalize(error: &Vector3<f64>, covariance: &Matrix3<f64>) -> (Vector3<f64>, f64) {
    let ignored = covariance.diagonal().map(|variance| f64::from(variance == 0.0));
    let error = error.component_mul(&ignored.map(|ignored| 1.0 - ignored));
    let covariance = covariance + Matrix3::from_diagonal(&ignored);
    let directions = 3.0 - ignored.sum();
    // The square of a normalised error averages 1 for each of the directions.
    let normalized = if directions > 0.0 {
        covariance
            .try_inverse()
            .map_or(f64::NAN, |inverse| (error.dot(&(inverse * error)) / directions).sqrt())
    } else {
        0.0
    };
    (error, normalized)
}

/// In how many directions an estimator with this `covariance` states an uncertainty.
fn directions(covariance: &Matrix3<f64>) -> u8 {
    covariance
        .diagonal()
        .iter()
        .map(|variance| u8::from(*variance != 0.0))
        .sum()
}

/// The sizes of a position, a velocity and an attitude in SI units.
pub(crate) fn sizes([position, velocity, attitude]: [f64; 3]) -> ErrorSizes {
    ErrorSizes {
        position: Length::new::<length::meter>(position),
        velocity: Velocity::new::<velocity::meter_per_second>(velocity),
        attitude: Angle::new::<angle::radian>(attitude),
    }
}

/// Adds up a [`Score`], step by step.
#[derive(Clone, Debug, Default)]
pub(crate) struct ScoreTotal {
    moments: Vec<ScoredMoment>,
    horizontal: SizeTotal,
    height: SizeTotal,
    velocity: SizeTotal,
    tilt: SizeTotal,
    heading: SizeTotal,
    measurements: Vec<SensorNis>,
}

impl ScoreTotal {
    /// Adds how far off a `solution` is at `time`.
    pub(crate) fn add(&mut self, time: Micros, offsets: &Offsets, solution: &NavSolution) {
        let (offsets, nees) = offsets.by_what_it_states(solution);
        let Offsets {
            position,
            velocity,
            attitude,
        } = &offsets;
        self.horizontal.add(position.xy().norm());
        self.height.add(position.z);
        self.velocity.add(velocity.norm());
        self.tilt.add(attitude.xy().norm());
        self.heading.add(attitude.z);
        let second = |time: Micros| time.0.checked_div(EVERY.0);
        let is_due = self.moments.last().is_none_or(|last| second(last.time) < second(time));
        if is_due {
            self.moments.push(ScoredMoment {
                time,
                sizes: sizes([position, velocity, attitude].map(Vector3::norm)),
                stated: sizes([
                    solution.position_covariance.si().trace().sqrt(),
                    solution.velocity_covariance.si().trace().sqrt(),
                    solution.attitude_covariance.si().trace().sqrt(),
                ]),
                nees,
                directions: directions(solution.position_covariance.si())
                    .min(directions(solution.velocity_covariance.si()))
                    .min(directions(solution.attitude_covariance.si())),
            });
        }
    }

    /// Counts the measurement that `report` is about, if the estimator expected anything of it.
    pub(crate) fn add_report(&mut self, report: &MeasurementReport) {
        let Some(nis) = report.nis else {
            return;
        };
        let name = Observer::Measurement(report.kind).name();
        let degrees = u64::from(report.degrees_of_freedom);
        match self.measurements.iter_mut().find(|sensor| sensor.name == name) {
            Some(sensor) => {
                sensor.count = sensor.count.saturating_add(1);
                sensor.sum += nis;
                sensor.degrees_of_freedom = sensor.degrees_of_freedom.saturating_add(degrees);
            }
            None => self.measurements.push(SensorNis {
                name,
                count: 1,
                sum: nis,
                degrees_of_freedom: degrees,
            }),
        }
    }

    pub(crate) fn score(&self) -> Score {
        fn over_run<Q>(total: &SizeTotal, unit: impl Fn(f64) -> Q) -> ErrorOverRun<Q> {
            let size = total.size(unit);
            ErrorOverRun {
                rms: size.rms,
                largest: size.largest,
            }
        }
        let meters = Length::new::<length::meter>;
        let radians = Angle::new::<angle::radian>;
        Score {
            moments: self.moments.clone(),
            errors: RunErrors {
                horizontal: over_run(&self.horizontal, meters),
                height: over_run(&self.height, meters),
                velocity: over_run(&self.velocity, Velocity::new::<velocity::meter_per_second>),
                tilt: over_run(&self.tilt, radians),
                heading: over_run(&self.heading, radians),
            },
            measurements: self.measurements.clone(),
        }
    }
}

#[cfg(test)]
mod tests {
    use strapdown::nalgebra::{Matrix3, Vector3};
    use strapdown::{MeasurementKind, Outcome};

    use super::*;

    /// An estimator on a plane is 5 m wrong to the north, with a deviation of 5 m to the north and to the east. It says nothing of the
    /// height, which is 1 km off.
    #[test]
    fn what_a_plane_leaves_out_is_no_error() {
        let covariance = Matrix3::from_diagonal(&Vector3::new(25.0, 25.0, 0.0));
        let (error, normalized) = normalize(&Vector3::new(5.0, 0.0, 1000.0), &covariance);
        assert_eq!(directions(&covariance), 2);
        assert_eq!(error, Vector3::new(5.0, 0.0, 0.0));
        assert!((normalized - 0.5_f64.sqrt()).abs() < 1e-12);
    }

    #[test]
    fn the_measurements_that_were_compared_with_an_expectation_count() {
        let mut total = ScoreTotal::default();
        let mut report = MeasurementReport {
            measured_at: Micros(0),
            kind: MeasurementKind::GnssPosition,
            nis: Some(4.0),
            degrees_of_freedom: 3,
            outcome: Outcome::Rejected,
        };
        total.add_report(&report);
        report.nis = Some(1.0);
        total.add_report(&report);
        report.nis = None;
        total.add_report(&report);
        let [gnss] = total.score().measurements[..] else {
            panic!("one kind was measured");
        };
        assert_eq!((gnss.count, gnss.sum, gnss.degrees_of_freedom), (2, 5.0, 6));
    }
}

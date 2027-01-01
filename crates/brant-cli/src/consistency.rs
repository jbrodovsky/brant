//! Whether an estimator knows how wrong it is, over many runs, and what it costs to tell it a wrong number.
//!
//! An estimator says how large its errors may be. In a single run, nobody can tell whether that is true: a small error may be luck. [`consistency`]
//! makes many runs with other random numbers and compares the errors with what the estimator said of them. [`sensitivity`] does that for several
//! values of one number in the config.

use std::fmt;
use std::path::Path;

use strapdown::Micros;
use strapdown::estimate::consistency::chi_squared_bounds;
use strapdown::uom::si::{angle, length, velocity};
use strapdown_cli::simulation::{Batch, Consistency, ErrorSizes, Run, RunResult};
use strapdown_cli::table::table;

use crate::extension::Extension;
use crate::score::{EVERY, Score, ScoredMoment, sizes};
use crate::study::{Study, StudyError, StudyRun, run_many};

/// About so many moments of a run are looked at. With more, chance explains more in each.
const MOMENTS: usize = 20;
/// How many directions a vehicle has in space.
const IN_SPACE: u8 = 3;
/// How often an estimator that is as wrong as it says is called something else, as in strapdown.
const FALSE_ALARM: f64 = 0.05;

/// What many runs of a config say of its estimator. Its `Display` is what `brant doctor consistency` prints.
#[derive(Clone, Debug, PartialEq)]
pub struct ConsistencyStudy {
    /// The runs that came to their end. Their moments begin when the last of them had begun, and end with the first.
    pub batch: Batch,
    /// The others.
    pub failed: Vec<FailedRun>,
    /// The errors at each of the moments, beside what the estimator said.
    pub over_time: Vec<ErrorsBeside>,
    /// The same runs at every full second. What a study of them says at so many moments is by chance too often, but their errors show
    /// when the largest one was.
    pub each_second: Batch,
    /// In how many directions the estimator stated an uncertainty, where that were the fewest. See [`ScoredMoment::directions`].
    pub directions: u8,
}

/// A run that ended too early.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FailedRun {
    /// Its seed.
    pub seed: u64,
    /// What ended it.
    pub cause: String,
}

/// The errors at one time, over all runs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ErrorsBeside {
    /// When, from the beginning of the simulation on.
    pub time: Micros,
    /// How large the errors were, as the RMS over the runs.
    pub errors: ErrorSizes,
    /// How large the estimator said that they are, as the RMS over the runs.
    pub stated: ErrorSizes,
}

/// Runs the config of `study` with so many seeds, from its own on, and says whether the estimator was as wrong as it said.
///
/// It uses all cores of the computer, and the result is the same with any number of them. It leaves the output folder of the config alone. A run that
/// ends too early is in the result, but its errors don't count.
///
/// # Errors
///
/// Returns a [`StudyError`] if there are no runs, if the config can't be used, or if no run comes to its end.
///
/// # Examples
///
/// ```no_run
/// use std::path::Path;
///
/// use brant_cli::consistency::consistency;
/// use brant_cli::study::Study;
///
/// let study = consistency(&Study::read(Path::new("flight.toml"), None)?, 20)?;
/// println!("{study}");
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
pub fn consistency(study: &Study<'_>, runs: u32) -> Result<ConsistencyStudy, StudyError> {
    ConsistencyStudy::of(study.config().estimator_name(), run_many(study, runs)?)
}

impl ConsistencyStudy {
    /// Of `runs` whose estimator has this `name`.
    fn of(name: &str, runs: Vec<StudyRun>) -> Result<Self, StudyError> {
        let (mut finished, mut failed) = (Vec::new(), Vec::new());
        for StudyRun { seed, result } in runs {
            match result {
                Ok(score) => finished.push((seed, score)),
                Err(cause) => failed.push(FailedRun { seed, cause }),
            }
        }
        if finished.is_empty() {
            return Err(failed.into_iter().next().map_or(StudyError::NoRuns, |first| {
                let FailedRun { seed, cause } = first;
                StudyError::NoneFinished { seed, cause }
            }));
        }
        let every = common_seconds(&finished);
        let some = evenly_spread(&every);
        let (batch, looks) = batch_at(name, &finished, &some);
        Ok(Self {
            batch,
            failed,
            over_time: (0..some.len()).filter_map(|index| over_runs(&looks, index)).collect(),
            each_second: batch_at(name, &finished, &every).0,
            directions: looks
                .iter()
                .flatten()
                .map(|moment| moment.directions)
                .min()
                .unwrap_or(IN_SPACE),
        })
    }

    /// Whether the estimator was as wrong as it said, by the runs that came to their end.
    ///
    /// The square of an error in a single direction varies more than the average over three. So the range of chance is that of the number
    /// with the fewest [`directions`](Self::directions), and a little wide for the others.
    pub fn consistency(&self) -> Option<Consistency> {
        let mut consistency = self.batch.consistency(0)?;
        if self.directions < IN_SPACE {
            let runs = u32::try_from(self.batch.runs.len()).ok()?;
            // As in strapdown, each number has its part of the false alarms: a position, a velocity and an attitude at each moment.
            let numbers = consistency.moments.len().saturating_mul(3).max(1);
            let probability = 1.0 - FALSE_ALARM / numbers as f64;
            let squares = runs.saturating_mul(self.directions.max(1).into());
            consistency.range = chi_squared_bounds(squares, 1, probability).ok()?;
        }
        Some(consistency)
    }

    /// How many times as large as stated the errors of the position, the velocity and the attitude were, over all moments: 1 is right.
    pub fn ratios(&self) -> Option<[f64; 3]> {
        let consistency = self.consistency()?;
        let count = consistency.moments.len() as f64;
        let mean = |part: fn(&strapdown_cli::simulation::Nees) -> f64| {
            let sum: f64 = consistency.moments.iter().map(|moment| part(&moment.nees)).sum();
            (sum / count).sqrt()
        };
        Some([
            mean(|nees| nees.position),
            mean(|nees| nees.velocity),
            mean(|nees| nees.attitude),
        ])
    }

    /// The errors over all moments, beside what the estimator said.
    pub fn over_the_run(&self) -> Option<ErrorsBeside> {
        mean_square(&self.over_time)
    }
}

/// Which second of the simulation a moment is of.
const fn second_of(moment: &ScoredMoment) -> Option<u64> {
    moment.time.0.checked_div(EVERY.0)
}

/// The full seconds in which every run was under way.
fn common_seconds(finished: &[(u64, Score)]) -> Vec<u64> {
    let scores = || finished.iter().map(|(_, score)| score.moments.as_slice());
    // The first moment is in the middle of a second.
    let begin = scores().filter_map(|moments| second_of(moments.first()?)).max();
    let end = scores().filter_map(|moments| second_of(moments.last()?)).min();
    let (Some(begin), Some(end)) = (begin, end) else {
        return Vec::new();
    };
    (begin..=end).skip(1).collect()
}

/// Some of the seconds, with the same number of others between any two.
fn evenly_spread(seconds: &[u64]) -> Vec<u64> {
    let step = seconds.len().div_ceil(MOMENTS).max(1);
    let last = step.saturating_sub(1);
    seconds.iter().skip(last).step_by(step).copied().collect()
}

/// The runs at these `seconds`, and the moments of each.
fn batch_at(name: &str, finished: &[(u64, Score)], seconds: &[u64]) -> (Batch, Vec<Vec<ScoredMoment>>) {
    let looks: Vec<_> = finished.iter().map(|(_, score)| at_seconds(score, seconds)).collect();
    let results = finished.iter().zip(&looks).map(|((seed, score), looks)| Run {
        seed: *seed,
        results: vec![Ok(RunResult {
            errors: score.errors,
            nees: looks.iter().map(|moment| moment.nees).collect(),
            sizes: looks.iter().map(|moment| moment.sizes).collect(),
            nis: score.measurements.clone(),
        })],
    });
    let moments: Vec<_> = seconds
        .iter()
        .map(|second| Micros(second.saturating_mul(EVERY.0)))
        .collect();
    let batch = Batch {
        estimators: vec![name.to_owned()],
        duration: moments.last().copied().unwrap_or_default(),
        moments,
        runs: results.collect(),
    };
    (batch, looks)
}

/// The moments of `score` in these `seconds`.
fn at_seconds(score: &Score, seconds: &[u64]) -> Vec<ScoredMoment> {
    // Both are in the order of time, so one pass finds all.
    let mut moments = score.moments.iter().peekable();
    let in_it = |second: &u64| {
        while moments.next_if(|moment| second_of(moment) < Some(*second)).is_some() {}
        moments.next_if(|moment| second_of(moment) == Some(*second)).copied()
    };
    seconds.iter().filter_map(in_it).collect()
}

/// The errors of all runs at the moment with this index.
fn over_runs(looks: &[Vec<ScoredMoment>], index: usize) -> Option<ErrorsBeside> {
    let moments = looks.iter().filter_map(|run| run.get(index));
    let errors: Vec<_> = moments
        .map(|moment| ErrorsBeside {
            time: moment.time,
            errors: moment.sizes,
            stated: moment.stated,
        })
        .collect();
    mean_square(&errors)
}

/// The root of the mean square of all errors, at the earliest of their times. `None` if there are none.
fn mean_square(all: &[ErrorsBeside]) -> Option<ErrorsBeside> {
    let time = all.iter().map(|one| one.time).min()?;
    let rms = |number: fn(&ErrorsBeside) -> f64| {
        let sum: f64 = all.iter().map(|one| number(one).powi(2)).sum();
        (sum / all.len() as f64).sqrt()
    };
    Some(ErrorsBeside {
        time,
        errors: sizes([
            rms(|one| one.errors.position.value),
            rms(|one| one.errors.velocity.value),
            rms(|one| one.errors.attitude.value),
        ]),
        stated: sizes([
            rms(|one| one.stated.position.value),
            rms(|one| one.stated.velocity.value),
            rms(|one| one.stated.attitude.value),
        ]),
    })
}

impl ErrorsBeside {
    /// Each error, with the stated one in brackets.
    fn cells(&self) -> [String; 3] {
        let cell = |number: fn(&ErrorSizes) -> f64| {
            let (error, stated) = (number(&self.errors), number(&self.stated));
            format!("{error:.3} ({stated:.3})")
        };
        [
            cell(|sizes| sizes.position.get::<length::meter>()),
            cell(|sizes| sizes.velocity.get::<velocity::meter_per_second>()),
            cell(|sizes| sizes.attitude.get::<angle::degree>()),
        ]
    }
}

/// What the columns of a table with [`ErrorsBeside::cells`] are.
const HEADINGS: [&str; 3] = ["position (m)", "velocity (m/s)", "attitude (degrees)"];

impl fmt::Display for ConsistencyStudy {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let runs = &self.batch.runs;
        if let Some((first, last)) = runs.first().zip(runs.last()) {
            write!(
                f,
                "{} runs, with seeds {} to {}, up to {:.0} s, when the first was over.",
                runs.len(),
                first.seed,
                last.seed,
                self.batch.duration.as_seconds()
            )?;
        }
        writeln!(
            f,
            " The errors are the RMS over the runs, and in brackets is what the estimator says.\n"
        )?;
        let rows: Vec<_> = self
            .over_time
            .iter()
            .map(|moment| {
                let [position, velocity, attitude] = moment.cells();
                [format!("{:.0}", moment.time.as_seconds()), position, velocity, attitude]
            })
            .collect();
        let [position, velocity, attitude] = HEADINGS;
        writeln!(f, "{}", table(["at (s)", position, velocity, attitude], &rows))?;
        if let Some(consistency) = self.consistency() {
            write!(f, "{consistency}")?;
        }
        if let Some(FailedRun { seed, cause }) = self.failed.first() {
            write!(
                f,
                "\n{} more ended too early and don't count. The first has seed {seed}: {cause}\n",
                self.failed.len()
            )?;
        }
        Ok(())
    }
}

/// What an estimator does with several values of one number. Its `Display` is what `brant doctor sensitivity` prints.
#[derive(Clone, Debug, PartialEq)]
pub struct Sensitivity {
    /// The number, by the name that it has in the config, such as `estimator.imu_noise_scale`.
    pub key: String,
    /// What the runs say for each of its values.
    pub points: Vec<SensitivityPoint>,
}

/// One value of a number.
#[derive(Clone, Debug, PartialEq)]
pub struct SensitivityPoint {
    /// The value.
    pub number: f64,
    /// What the runs with it say. `Err` has the reason why there is nothing to say: none came to its end.
    pub study: Result<ConsistencyStudy, String>,
}

/// Studies the [consistency] of the config in the file at `path` for each of these `numbers` under `key`. The runs for each have the same seeds.
///
/// So `estimator.imu_noise_scale` finds out how much it costs to tell the estimator too little noise or too much, and with which number it is as wrong
/// as it says. A number under `sensors` changes the sensor instead.
///
/// # Errors
///
/// Returns a [`StudyError`] if there are no runs or no numbers, or if the config can't be used with one of them. That no run comes to its end with one of the
/// numbers is a result.
pub fn sensitivity(
    path: &Path,
    key: &str,
    numbers: &[f64],
    runs: u32,
    extension: Option<&dyn Extension>,
) -> Result<Sensitivity, StudyError> {
    if numbers.is_empty() {
        return Err(StudyError::NoRuns);
    }
    // First all of them, so that a number that can't be used is found before anything runs.
    let configs: Vec<_> = numbers
        .iter()
        .map(|number| Study::read_with(path, key, *number, extension))
        .collect::<Result<_, _>>()?;
    let mut points = Vec::new();
    for (number, config) in numbers.iter().zip(&configs) {
        let study = match consistency(config, runs) {
            Ok(study) => Ok(study),
            Err(cause @ StudyError::NoneFinished { .. }) => Err(cause.to_string()),
            Err(cause) => return Err(cause),
        };
        points.push(SensitivityPoint { number: *number, study });
    }
    Ok(Sensitivity {
        key: key.to_owned(),
        points,
    })
}

impl Sensitivity {
    /// The value with which the estimator is most nearly as wrong as it says.
    pub fn most_consistent(&self) -> Option<&SensitivityPoint> {
        // As far above 1 as below.
        let distance = |point: &SensitivityPoint| {
            let ratios = point.study.as_ref().ok()?.ratios()?;
            let sum: f64 = ratios.iter().map(|ratio| ratio.ln().powi(2)).sum();
            sum.is_finite().then_some(sum)
        };
        let known = self.points.iter().filter_map(|point| Some((point, distance(point)?)));
        known
            .min_by(|(_, one), (_, other)| one.total_cmp(other))
            .map(|(point, _)| point)
    }
}

impl fmt::Display for Sensitivity {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let finished = |point: &SensitivityPoint| point.study.as_ref().map_or(0, |study| study.batch.runs.len());
        writeln!(
            f,
            "The errors are the RMS over the runs and their time, and in brackets is what the estimator says. The ratios are how many times as large \
             as it says they were, in the order of the columns.\n"
        )?;
        let row = |point: &SensitivityPoint| {
            let study = point.study.as_ref().ok();
            let none = || [(); 3].map(|()| "-".to_owned());
            let [position, velocity, attitude] = study
                .and_then(ConsistencyStudy::over_the_run)
                .map_or_else(none, |errors| errors.cells());
            let ratios = study.and_then(ConsistencyStudy::ratios);
            let ratios = ratios.map_or_else(
                || "-".to_owned(),
                |ratios| ratios.map(|ratio| format!("{ratio:.2}")).join(" / "),
            );
            [
                point.number.to_string(),
                finished(point).to_string(),
                position,
                velocity,
                attitude,
                ratios,
            ]
        };
        let rows: Vec<_> = self.points.iter().map(row).collect();
        let [position, velocity, attitude] = HEADINGS;
        write!(
            f,
            "{}",
            table(
                [self.key.as_str(), "runs", position, velocity, attitude, "ratios"],
                &rows
            )
        )?;
        if let Some(best) = self.most_consistent() {
            writeln!(
                f,
                "\nThe estimator is most nearly as wrong as it says with {} = {}.",
                self.key, best.number
            )?;
        }
        for point in &self.points {
            match &point.study {
                Err(cause) => writeln!(f, "With {}, {cause}", point.number)?,
                Ok(study) => {
                    if let Some(FailedRun { seed, cause }) = study.failed.first() {
                        let count = study.failed.len();
                        writeln!(
                            f,
                            "With {}, {count} more ended too early. The first has seed {seed}: {cause}",
                            point.number
                        )?;
                    }
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use strapdown_cli::simulation::{ErrorOverRun, Nees, RunErrors};

    use super::*;

    /// A run whose estimator states something in so many `directions`, with an attitude of this `nees` at each of the `seconds`.
    fn score(seconds: &[u64], directions: u8, nees: f64) -> Score {
        let sizes = sizes([1.0; 3]);
        let moment = |second: &u64| ScoredMoment {
            time: Micros(second.saturating_mul(EVERY.0)),
            sizes,
            stated: sizes,
            nees: Nees {
                position: 3.0,
                velocity: 3.0,
                attitude: nees,
                accel_bias: None,
                gyro_bias: None,
            },
            directions,
        };
        Score {
            moments: seconds.iter().map(moment).collect(),
            errors: RunErrors {
                horizontal: ErrorOverRun::default(),
                height: ErrorOverRun::default(),
                velocity: ErrorOverRun::default(),
                tilt: ErrorOverRun::default(),
                heading: ErrorOverRun::default(),
            },
            measurements: Vec::new(),
        }
    }

    /// The square of an error in one direction varies more than the average over three, so chance explains more of it.
    #[test]
    fn chance_explains_more_of_a_heading_than_of_an_attitude() {
        let is_consistent = |directions| {
            let runs = (0..20).map(|seed| StudyRun {
                seed,
                result: Ok(score(&[0, 1], directions, 3.0 * 1.7)),
            });
            let study = ConsistencyStudy::of("one", runs.collect()).unwrap();
            let is_consistent = study.consistency().unwrap().is_consistent();
            // A program is told the same.
            let written = &crate::results::consistency(&study)["estimator"]["consistency"];
            assert_eq!(written["is_consistent"], is_consistent);
            is_consistent
        };
        assert!(is_consistent(1));
        assert!(!is_consistent(3));
    }

    #[test]
    fn a_second_without_a_moment_is_left_out() {
        let score = score(&[2, 3, 5, 6, 9], 3, 3.0);
        let found = at_seconds(&score, &[1, 3, 4, 5, 7, 9, 10]);
        let found: Vec<_> = found.iter().filter_map(second_of).collect();
        assert_eq!(found, [3, 5, 9]);
    }
}

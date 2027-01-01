//! Asks of a flight log: how far off would the navigation have been without GNSS?
//!
//! A filter runs through the log with all fixes. Now and then a copy of it goes on without any, and its distance from the
//! filter that still has them shows how far it drifts. One loss says little, as it depends on what the vehicle does at that
//! time. So there are many, spread over the flight.
//!
//! **The filter with all fixes isn't the truth.** It is as good as the receiver, and what it says of itself is in
//! [`Outages::reference`].

use std::fmt;
use std::path::{Path, PathBuf};

use brant::logs::{ConvertError, ReadError, Run, Span, is_within, read_flight, read_runs};
use strapdown::uom::si::length::meter;
use strapdown::{Estimator, Geodetic, Micros, NavError, NavSolution, SensorSample};
use strapdown_cli::config::{EstimatorConfig, EstimatorKind};
use strapdown_cli::plot::TimePlot;
use strapdown_cli::replay::AnyIns;
use strapdown_cli::table::table;
use thiserror::Error;

use crate::doctor::{self, DoctorError};

const SECOND: u64 = 1_000_000;

/// The filter has all fixes for so long before the first loss, to find its heading and the biases of the IMU.
const SETTLING: Micros = Micros(30 * SECOND);

/// If the log itself has no fix for longer than this, there is nothing to compare with.
const LONGEST_WAIT: Micros = Micros(2 * SECOND);

/// The seconds after a loss that get a row in the text, if the loss is that long.
const ROWS: [usize; 11] = [1, 2, 5, 10, 20, 30, 60, 120, 300, 600, 1_800];

/// How GNSS is lost.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OutageConfig {
    /// How long each loss is, in whole seconds.
    pub length_s: u32,
    /// The time from the beginning of one loss to that of the next, in whole seconds. They may overlap, as each is on its own.
    pub every_s: u32,
}

impl Default for OutageConfig {
    /// A minute without GNSS, beginning every 10 s.
    fn default() -> Self {
        Self {
            length_s: 60,
            every_s: 10,
        }
    }
}

/// Why nothing can be said about the losses.
#[derive(Debug, Error)]
#[non_exhaustive]
pub enum OutageError {
    /// The log could not be read, or lacks what a filter needs.
    #[error(transparent)]
    Log(#[from] ConvertError),
    /// The log says nothing on the flight.
    #[error(transparent)]
    Flight(#[from] ReadError),
    /// The log is in a local frame.
    #[error("{}: this log is in a local frame, nowhere on the Earth, so there is no GNSS to lose", .0.display())]
    LocalLog(PathBuf),
    /// The filter failed on the log.
    #[error("the filter failed at {:.1} s: {cause}", time.as_seconds())]
    Filter {
        /// The time in the log.
        time: Micros,
        /// What the filter said.
        cause: NavError,
    },
    /// The losses have no length, or no time between them.
    #[error("a loss has to be at least 1 s long, and at least 1 s after the one before")]
    Zero,
    /// No loss fits into the log.
    #[error(
        "no loss of {length_s} s fits into this log: it takes {} s in the air with fixes, from {} s after the start of the \
         filter on. Try a shorter one with --length-s",
        length_s,
        SETTLING.as_seconds()
    )]
    NoneFits {
        /// How long each loss was to be, in seconds.
        length_s: u32,
    },
}

/// How far off the navigation was at one time after a loss, over all of them. All are horizontal distances in metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Drift {
    /// Half of the losses are at most this far off.
    pub median: f64,
    /// Nine in ten are.
    pub nine_in_ten: f64,
    /// The largest.
    pub largest: f64,
    /// What the filter without GNSS says itself of how far off it is: the median of its standard deviations.
    pub stated: f64,
}

/// What came of all losses.
#[derive(Clone, Debug, PartialEq)]
pub struct Outages {
    /// How GNSS was lost.
    pub config: OutageConfig,
    /// How many losses there were.
    pub count: usize,
    /// The drift 1 s after the loss, 2 s after it, and so on.
    pub drift: Vec<Drift>,
    /// What the filter with all fixes says itself of how far off it is, in metres: the median of its horizontal standard
    /// deviations.
    pub reference: f64,
    /// Whether the log says when the vehicle was in the air. Only that time counts then.
    pub knows_flight: bool,
}

/// How far off one filter was, and what it said itself, in metres.
#[derive(Clone, Copy, Debug)]
struct Error {
    distance: f64,
    stated: f64,
}

/// A filter that goes on without GNSS.
struct Lost {
    ins: AnyIns,
    since: Micros,
    /// Once a second.
    errors: Vec<Error>,
    /// What the filter with all fixes said of itself at the same times. It counts only once the loss is over.
    reference: Vec<f64>,
}

/// Runs a filter through the `log` of PX4, ArduPilot or Brant, and takes GNSS away from copies of it.
///
/// `gnss_delay` is how long a fix was on its way, in seconds, if the log doesn't say it. The filter is the EKF of `strapdown`
/// with its default settings. The same log gives the same numbers each time.
///
/// # Errors
///
/// Returns an [`OutageError`] if the log can't be read, is nowhere on the Earth, lacks what a filter needs, or is too short for
/// one loss, or if the filter fails.
pub fn examine(log: &Path, config: OutageConfig, gnss_delay: Option<f64>) -> Result<Outages, OutageError> {
    if config.length_s == 0 || config.every_s == 0 {
        return Err(OutageError::Zero);
    }
    let runs = read_runs(log, gnss_delay)?;
    if runs.iter().any(|run| run.is_local) {
        return Err(OutageError::LocalLog(log.to_owned()));
    }
    let airborne = read_flight(log)?.airborne;
    let mut losses = Losses {
        config,
        airborne: airborne.as_deref(),
        finished: Vec::new(),
        reference: Vec::new(),
    };
    for run in &runs {
        losses.add_run(run)?;
    }
    if losses.finished.is_empty() {
        return Err(OutageError::NoneFits {
            length_s: config.length_s,
        });
    }
    Ok(losses.summary())
}

/// Writes the [`plot`](Outages::plot) of the `outages` of the `log` to `path`.
///
/// # Errors
///
/// Returns [`DoctorError::Write`] if the file can't be written, and [`DoctorError::IsTheLog`] if it is the log.
pub fn write_plot(outages: &Outages, log: &Path, path: &Path) -> Result<(), DoctorError> {
    doctor::write(log, path, &outages.plot())
}

/// The losses so far.
struct Losses<'a> {
    config: OutageConfig,
    airborne: Option<&'a [Span]>,
    /// The errors of each loss, once a second.
    finished: Vec<Vec<Error>>,
    /// What the filter with all fixes said of itself, each time that another was compared with it.
    reference: Vec<f64>,
}

impl Losses<'_> {
    fn add_run(&mut self, run: &Run) -> Result<(), OutageError> {
        let failed = |time| move |cause| OutageError::Filter { time, cause };
        let filter = EstimatorConfig {
            // Both filters had the same fixes, so the errors that last are in both, and not in the distance between them.
            gnss_lasting_error_ned_m: Some([0.0; 3]),
            ..EstimatorConfig::new(EstimatorKind::Ekf)
        };
        let mut ins = AnyIns::new(&filter, &run.start, None).map_err(failed(run.start.time))?;
        let mut lost: Vec<Lost> = Vec::new();
        let mut last_fix = run.start.time;
        let mut next_loss = after(run.start.time, SETTLING);
        // Nothing is late in hindsight.
        let mut events = run.events.clone();
        events.sort_by_key(|event| event.measured_at);
        for event in &events {
            let now = event.measured_at;
            ins.handle(event, &mut |_| {}).map_err(failed(now))?;
            if matches!(event.sample, SensorSample::Gnss(_)) {
                last_fix = now;
                continue;
            }
            for lost in lost.iter_mut().filter(|_| is_from_an_imu(&event.sample)) {
                lost.ins.handle(event, &mut |_| {}).map_err(failed(now))?;
            }
            if after(last_fix, LONGEST_WAIT) < now {
                // Nobody knows any more where the vehicle is.
                lost.clear();
                continue;
            }
            self.compare(&ins.solution(), &mut lost);
            if now >= next_loss {
                next_loss = after(now, seconds(self.config.every_s));
                if self.is_in_the_air(now) {
                    lost.push(Lost {
                        ins: ins.clone(),
                        since: now,
                        errors: Vec::new(),
                        reference: Vec::new(),
                    });
                }
            }
        }
        Ok(())
    }

    /// Whether the vehicle flies during the whole loss that begins at `now`, as far as the log says.
    fn is_in_the_air(&self, now: Micros) -> bool {
        let (begin, end) = (now.as_seconds(), after(now, seconds(self.config.length_s)).as_seconds());
        self.airborne.is_none_or(|airborne| {
            airborne
                .iter()
                .any(|span| is_within(&[*span], begin) && is_within(&[*span], end))
        })
    }

    /// Compares those that are due with `reference`, and takes out those that are over.
    fn compare(&mut self, reference: &NavSolution, lost: &mut Vec<Lost>) {
        for lost in lost.iter_mut() {
            let next = SECOND.saturating_mul(lost.errors.len().saturating_add(1) as u64);
            if reference.time < after(lost.since, Micros(next)) {
                continue;
            }
            lost.errors.extend(error(&lost.ins.solution(), reference));
            lost.reference.push(stated(reference));
        }
        let length = self.config.length_s as usize;
        let is_over = |lost: &mut Lost| lost.errors.len() >= length;
        for lost in lost.extract_if(.., is_over) {
            self.finished.push(lost.errors);
            self.reference.extend(lost.reference);
        }
    }

    fn summary(mut self) -> Outages {
        let seconds = 0..self.config.length_s as usize;
        let drift = seconds.map(|second| {
            let at = |number: fn(&Error) -> f64| {
                let errors = self.finished.iter().filter_map(|errors| errors.get(second));
                let mut numbers: Vec<f64> = errors.map(number).collect();
                numbers.sort_unstable_by(f64::total_cmp);
                numbers
            };
            let distances = at(|error| error.distance);
            Drift {
                median: percentile(&distances, 50),
                nine_in_ten: percentile(&distances, 90),
                largest: percentile(&distances, 100),
                stated: percentile(&at(|error| error.stated), 50),
            }
        });
        let drift = drift.collect();
        self.reference.sort_unstable_by(f64::total_cmp);
        Outages {
            config: self.config,
            count: self.finished.len(),
            drift,
            reference: percentile(&self.reference, 50),
            knows_flight: self.airborne.is_some(),
        }
    }
}

/// A filter that has lost GNSS gets nothing else, or a position from something else would hide how far it drifts.
const fn is_from_an_imu(sample: &SensorSample) -> bool {
    matches!(
        sample,
        SensorSample::Imu(_) | SensorSample::SpareImu(_) | SensorSample::ImuGap { .. }
    )
}

const fn after(time: Micros, wait: Micros) -> Micros {
    Micros(time.0.saturating_add(wait.0))
}

fn seconds(count: u32) -> Micros {
    Micros(u64::from(count).saturating_mul(SECOND))
}

/// How far `lost` is from `reference`. At the Earth's centre, nothing is horizontal.
fn error(lost: &NavSolution, reference: &NavSolution) -> Option<Error> {
    let to_ned = Geodetic::from_ecef(&reference.position).ok()?.ned_to_ecef().inverse();
    let off = (to_ned * (lost.position - reference.position)).get::<meter>();
    Some(Error {
        distance: off.x.hypot(off.y),
        stated: stated(lost),
    })
}

/// What the filter says of how far off it is horizontally, in metres.
fn stated(solution: &NavSolution) -> f64 {
    let [north, east, _] = solution.position_covariance.standard_deviations::<meter>();
    north.hypot(east)
}

/// The smallest of the `sorted` numbers that is at least as large as this many `percent` of them.
fn percentile(sorted: &[f64], percent: usize) -> f64 {
    let place = percent.saturating_mul(sorted.len()).div_ceil(100);
    sorted.get(place.saturating_sub(1)).copied().unwrap_or(f64::NAN)
}

impl Outages {
    /// The drift over the time since the loss, as an SVG file.
    pub fn plot(&self) -> String {
        let names = [
            "half of the losses",
            "nine in ten",
            "the worst",
            "what the filter says itself",
        ];
        let mut plot = TimePlot::new("Without GNSS").with_panel("Horizontal error (m)", &names, Micros(1));
        for (time, drift) in (SECOND..).step_by(1_000_000).map(Micros).zip(&self.drift) {
            for (line, number) in [drift.median, drift.nine_in_ten, drift.largest, drift.stated]
                .into_iter()
                .enumerate()
            {
                plot.add(0, line, time, number);
            }
        }
        plot.svg()
    }
}

impl fmt::Display for Outages {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let OutageConfig { length_s, every_s } = self.config;
        writeln!(
            f,
            "GNSS lost {} times for {length_s} s, every {every_s} s{}.\n",
            self.count,
            if self.knows_flight { " in the air" } else { "" }
        )?;
        let is_last = |second: usize| second == self.drift.len();
        let rows: Vec<[String; 5]> = (1..)
            .zip(&self.drift)
            .filter(|(second, _)| ROWS.contains(second) || is_last(*second))
            .map(|(second, drift)| {
                let metres = |number: f64| format!("{number:.1}");
                [
                    format!("{second} s"),
                    metres(drift.median),
                    metres(drift.nine_in_ten),
                    metres(drift.largest),
                    metres(drift.stated),
                ]
            })
            .collect();
        f.write_str(&table(
            [
                "horizontal error in m after",
                "half",
                "9 in 10",
                "worst",
                "filter's own",
            ],
            &rows,
        ))?;
        writeln!(
            f,
            "\nIt is the distance from the same filter with all fixes, which takes itself to be {:.1} m off.",
            self.reference
        )?;
        if !self.knows_flight {
            writeln!(
                f,
                "The log doesn't say when the vehicle was in the air, so time on the ground counts too."
            )?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use brant::logs::{Run, Span};
    use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, MagneticFluxDensity, Velocity};
    use strapdown::uom::si::{acceleration, angle, angular_velocity, length, velocity};
    use strapdown::{
        Covariance, FixVelocity, Geodetic, GnssFix, ImuIncrement, LatitudeLongitude, Micros, PositionFix, Rot,
        SensorEvent, SensorSample, SourceId, StartBiases, StartSigmas, StartState, Vec3,
    };

    use super::{Losses, OutageConfig, Outages, percentile};

    /// The IMU measures this often, in microseconds.
    const STEP: u64 = 10_000;

    fn place() -> Geodetic {
        let place = LatitudeLongitude {
            latitude: Angle::new::<angle::degree>(0.0),
            longitude: Angle::new::<angle::degree>(20.0),
        };
        Geodetic::new(place, Length::new::<length::meter>(100.0)).unwrap()
    }

    /// A vehicle that stands in the air for two minutes. From `slips_at` on, its accelerometer reads 0.1 m/s² too much to the
    /// north, and it has fixes where `has_fix`. All times are in seconds.
    fn run(slips_at: f64, has_fix: impl Fn(f64) -> bool) -> Run {
        let start = StartState {
            time: Micros(0),
            position: place().to_ecef(),
            velocity: Vec3::zeros(),
            attitude: place().ned_to_ecef() * Rot::level_north(),
            biases: StartBiases::default(),
            sigmas: StartSigmas {
                position: Length::new::<length::meter>(0.1),
                velocity: Velocity::new::<velocity::meter_per_second>(0.1),
                tilt: Angle::new::<angle::degree>(0.1),
                heading: Angle::new::<angle::degree>(0.1),
                accel_bias: Acceleration::new::<acceleration::meter_per_second_squared>(1e-3),
                gyro_bias: AngularVelocity::new::<angular_velocity::radian_per_second>(1e-5),
                baro_bias: Length::default(),
                mag_bias: MagneticFluxDensity::default(),
            },
        };
        let mut events = Vec::new();
        for time in (STEP..=120_000_000).step_by(10_000) {
            let seconds = Micros(time).as_seconds();
            let step = Micros(STEP).as_seconds();
            let slip = if seconds > slips_at { 0.1 } else { 0.0 };
            // At the equator, 100 m up, and turning with the Earth.
            let imu = ImuIncrement {
                angle: Vec3::forward_right_down::<angle::radian>(7.292_115e-5 * step, 0.0, 0.0),
                velocity: Vec3::forward_right_down::<velocity::meter_per_second>(slip * step, 0.0, -9.780_02 * step),
                interval: Micros(STEP),
            };
            let event = |sample| SensorEvent {
                measured_at: Micros(time),
                available_at: Micros(time),
                sample,
            };
            events.push(event(SensorSample::Imu(imu)));
            if time % 1_000_000 == 0 && has_fix(seconds) {
                events.push(event(SensorSample::Gnss(GnssFix {
                    position: start.position,
                    position_covariance: Covariance::from_standard_deviations::<length::meter>([0.5; 3]),
                    has_height: true,
                    velocity: FixVelocity::Full {
                        velocity: Vec3::zeros(),
                        covariance: Covariance::from_standard_deviations::<velocity::meter_per_second>([0.1; 3]),
                    },
                })));
            }
        }
        Run {
            is_local: false,
            start,
            events,
        }
    }

    fn outages(run: &Run, airborne: Option<&[Span]>) -> Outages {
        losses(run, airborne).summary()
    }

    fn losses<'a>(run: &Run, airborne: Option<&'a [Span]>) -> Losses<'a> {
        let config = OutageConfig {
            length_s: 20,
            every_s: 10,
        };
        let mut losses = Losses {
            config,
            airborne,
            finished: Vec::new(),
            reference: Vec::new(),
        };
        losses.add_run(run).unwrap();
        losses
    }

    #[test]
    fn a_sensor_without_errors_does_not_drift() {
        let found = outages(&run(f64::INFINITY, |_| true), None);
        // At 30 s, 40 s and so on to 100 s.
        assert_eq!((found.count, found.drift.len()), (8, 20));
        assert!(found.drift.iter().all(|drift| drift.largest < 0.1), "{found}");
        assert!(found.drift.iter().all(|drift| drift.stated > 0.0));
    }

    #[test]
    fn an_error_of_the_accelerometer_grows_with_the_square_of_the_time() {
        // The loss at 60 s doesn't know it, and so nothing corrects it.
        let found = outages(&run(60.0, |_| true), None);
        for (second, expected) in [(10, 5.0), (20, 20.0)] {
            let worst = found.drift[second - 1].largest;
            assert!((worst / expected - 1.0).abs() < 0.15, "{worst} m after {second} s");
        }
    }

    #[test]
    fn only_losses_in_the_air_count() {
        let airborne = [Span { start: 45.0, end: 85.0 }];
        // Those at 50 s and 60 s. The one at 70 s ends on the ground.
        assert_eq!(outages(&run(f64::INFINITY, |_| true), Some(&airborne)).count, 2);
    }

    #[test]
    fn where_the_log_has_no_fixes_there_is_nothing_to_compare_with() {
        // Those at 50 s, 60 s and 70 s go on without a reference.
        let found = outages(&run(f64::INFINITY, |time| !(65.0..75.0).contains(&time)), None);
        assert_eq!(found.count, 5);
    }

    #[test]
    fn what_the_reference_says_during_a_loss_that_does_not_count_does_not_count_either() {
        let found = losses(&run(f64::INFINITY, |time| !(65.0..75.0).contains(&time)), None);
        assert_eq!((found.finished.len(), found.reference.len()), (5, 5 * 20));
    }

    /// As from motion capture. If the filters without GNSS got them, they wouldn't drift.
    #[test]
    fn positions_from_something_else_are_lost_too() {
        let mut run = run(60.0, |_| true);
        let positions: Vec<_> = run
            .events
            .iter()
            .filter(|event| matches!(event.sample, SensorSample::Gnss(_)))
            .map(|event| SensorEvent {
                sample: SensorSample::Position(PositionFix {
                    source: SourceId(1),
                    position: run.start.position,
                    covariance: Covariance::from_standard_deviations::<length::meter>([0.5; 3]),
                    lever_arm: Vec3::zeros(),
                    is_reference: false,
                }),
                ..*event
            })
            .collect();
        run.events.extend(positions);
        let worst = outages(&run, None).drift[19].largest;
        assert!((worst / 20.0 - 1.0).abs() < 0.15, "{worst} m");
    }

    #[test]
    fn a_percentile_is_one_of_the_numbers() {
        let numbers = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0];
        assert_eq!(
            [50, 90, 100].map(|percent| percentile(&numbers, percent).to_bits()),
            [5.0, 9.0, 10.0].map(f64::to_bits)
        );
        assert!(percentile(&[], 50).is_nan());
    }
}

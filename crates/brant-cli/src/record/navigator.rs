//! The estimator of a recording, and the log of what it gets.

use std::fs::{self, File};
use std::io::ErrorKind;
use std::path::Path;

use brant_logs::raw_item;
use strapdown::uom::si::acceleration::meter_per_second_squared;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::angular_velocity::degree_per_second;
use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, MagneticFluxDensity};
use strapdown::{
    Aligner, AlignmentConfig, BiasSigmas, Estimator, HeadingOrigin, InsConfig, MeasurementReport, Micros, NavError,
    NavSolution, NotAligned, Outcome, SelfAlignment, SensorEvent, StatedHeading,
};
use strapdown_cli::config::EstimatorConfig;
use strapdown_cli::log::{LogItem, LogWriter, SolutionInterval};
use strapdown_cli::replay::AnyIns;
use strapdown_physics::VehicleId;

use super::{RecordError, RecordSummary};
use crate::config::RecordConfig;

/// The only vehicle of a recording.
const VEHICLE: VehicleId = VehicleId(0);

/// The least time between two solutions in the log.
const SOLUTION_INTERVAL: Micros = Micros(100_000);

/// A chip that nobody calibrated can be off by so much, by its datasheet and after it was soldered.
const ACCEL_BIAS: f64 = 0.2;
const GYRO_BIAS: f64 = 0.5;

/// The least time between two searches for a start. Each looks at all of the way.
const START_INTERVAL: Micros = Micros(500_000);

/// What the recording is doing.
enum Phase {
    /// The vehicle has to stand, or to speed up and turn.
    Waiting(Box<SelfAlignment>),
    Running(Box<AnyIns>, SolutionInterval),
}

/// Finds a start, navigates from there, and logs it.
pub(super) struct Navigator {
    settings: EstimatorConfig,
    /// What the log calls the estimator.
    name: String,
    /// One that nothing has been told yet.
    alignment: Box<SelfAlignment>,
    /// When a start was looked for.
    last_search: Option<Micros>,
    /// What the start lacked then.
    missing: Option<NotAligned>,
    phase: Phase,
    log: LogWriter,
    summary: RecordSummary,
    /// Why the last run ended, until somebody asks.
    failure: Option<NavError>,
}

impl Navigator {
    pub(super) fn new(config: &RecordConfig, output: &Path) -> Result<Self, RecordError> {
        let settings = config.estimator.clone();
        let alignment = Box::new(alignment(config)?);
        if let Some(folder) = output.parent().filter(|folder| !folder.as_os_str().is_empty()) {
            std::fs::create_dir_all(folder).map_err(|cause| RecordError::File {
                path: folder.to_owned(),
                cause,
            })?;
        }
        let file = File::create_new(output).map_err(|cause| match cause.kind() {
            ErrorKind::AlreadyExists => RecordError::Exists {
                path: output.to_owned(),
            },
            _ => RecordError::File {
                path: output.to_owned(),
                cause,
            },
        })?;
        Ok(Self {
            name: settings.name().to_owned(),
            settings,
            phase: Phase::Waiting(alignment.clone()),
            alignment,
            last_search: None,
            missing: None,
            log: LogWriter::start(output, file)?,
            summary: RecordSummary {
                path: output.to_owned(),
                ..RecordSummary::default()
            },
            failure: None,
        })
    }

    /// Takes the next measurement of a device.
    pub(super) fn handle(&mut self, event: &SensorEvent) -> Result<(), RecordError> {
        let (ins, interval) = match &mut self.phase {
            Phase::Waiting(alignment) => {
                // What it can't use, it leaves out, and says later what is missing.
                alignment.handle(event).ok();
                return self.keep(event);
            }
            Phase::Running(ins, interval) => (ins, interval),
        };
        let mut reports = Vec::new();
        if let Err(failure) = ins.handle(event, &mut |report| reports.push(report)) {
            self.failure = Some(failure);
            self.phase = Phase::Waiting(self.alignment.clone());
            self.last_search = None;
            self.missing = None;
            // A replay fails with the event with which the estimator failed, so that isn't one of its run.
            return self.keep(event);
        }
        let solution = ins.solution();
        let is_due = interval.is_due(&solution);
        self.log.write(VEHICLE, &LogItem::Event(*event))?;
        self.summary.count(event);
        self.log_reports(reports)?;
        if is_due {
            self.log_solution(&solution)?;
        }
        Ok(())
    }

    /// Logs what no estimator got, so that somebody can find another start in it, or see why there was none.
    fn keep(&mut self, event: &SensorEvent) -> Result<(), RecordError> {
        if let Some(item) = raw_item(event) {
            self.log.write(VEHICLE, &item)?;
            self.summary.raw_measurements = self.summary.raw_measurements.saturating_add(1);
        }
        Ok(())
    }

    /// Starts the estimator if everything for it is known.
    pub(super) fn start_if_ready(&mut self, now: Micros) -> Result<(), RecordError> {
        let Phase::Waiting(alignment) = &self.phase else {
            return Ok(());
        };
        let is_new = |search: Micros| now.since(search).is_some_and(|age| age < START_INTERVAL);
        if self.last_search.is_some_and(is_new) {
            return Ok(());
        }
        self.last_search = Some(now);
        let start = match alignment.start(now) {
            Ok(start) => start,
            Err(missing) => {
                self.missing = Some(missing);
                return Ok(());
            }
        };
        let ins = AnyIns::new(&self.settings, &start, None).map_err(RecordError::setting("[estimator]"))?;
        self.log.write(VEHICLE, &LogItem::Start(start))?;
        self.summary.runs = self.summary.runs.saturating_add(1);
        self.phase = Phase::Running(Box::new(ins), SolutionInterval::new(SOLUTION_INTERVAL));
        Ok(())
    }

    /// Where the vehicle is, or what the start lacked when [`start_if_ready`](Self::start_if_ready) looked for it last. This never
    /// searches itself, so it can be asked at any rate.
    pub(super) fn solution(&self) -> Result<NavSolution, Option<NotAligned>> {
        match &self.phase {
            Phase::Waiting(_) => Err(self.missing),
            Phase::Running(ins, _) => Ok(ins.solution()),
        }
    }

    /// Why the last run ended, once.
    pub(super) const fn take_failure(&mut self) -> Option<NavError> {
        self.failure.take()
    }

    /// Ends the log, and removes it if there is nothing in it.
    pub(super) fn finish(mut self) -> Result<RecordSummary, RecordError> {
        if let Phase::Running(ins, interval) = &mut self.phase {
            let mut reports = Vec::new();
            // What still waits is only lost for the reports.
            ins.finish(&mut |report| reports.push(report)).ok();
            let solution = ins.solution();
            let is_missing = interval.lacks(&solution);
            self.log_reports(reports)?;
            if is_missing {
                self.log_solution(&solution)?;
            }
        }
        self.log.finish()?;
        if self.summary.runs == 0 && self.summary.raw_measurements == 0 {
            // An empty log would only be in the way of the next try.
            fs::remove_file(&self.summary.path).ok();
        }
        Ok(self.summary)
    }

    fn log_reports(&mut self, reports: Vec<MeasurementReport>) -> Result<(), RecordError> {
        for report in reports {
            if matches!(report.outcome, Outcome::Rejected | Outcome::Unused) {
                self.summary.unused_measurements = self.summary.unused_measurements.saturating_add(1);
            }
            let name = self.name.clone();
            self.log.write(VEHICLE, &LogItem::Report { name, report })?;
        }
        Ok(())
    }

    fn log_solution(&mut self, solution: &NavSolution) -> Result<(), RecordError> {
        let name = self.name.clone();
        Ok(self.log.write(
            VEHICLE,
            &LogItem::Solution {
                name,
                solution: *solution,
            },
        )?)
    }
}

/// What finds the start of a vehicle, whether it stands or moves.
fn alignment(config: &RecordConfig) -> Result<SelfAlignment, RecordError> {
    for (is_used, sensor) in [
        (config.estimator.baro, "baro: no barometer"),
        (config.estimator.mag, "mag: no magnetometer"),
    ] {
        if is_used {
            return Err(RecordError::Setting {
                section: "[estimator]",
                problem: format!("{sensor} can be recorded yet"),
            });
        }
    }
    let refused = RecordError::setting("[estimator]");
    let ins: InsConfig = config.estimator.ins_config().map_err(&refused)?;
    let biases = BiasSigmas {
        accel: Acceleration::new::<meter_per_second_squared>(ACCEL_BIAS),
        gyro: AngularVelocity::new::<degree_per_second>(GYRO_BIAS),
        // There is neither.
        baro: Length::default(),
        mag: MagneticFluxDensity::default(),
    };
    // Nobody knows the heading: any is as good as another.
    let (heading, sigma) = config
        .start
        .map_or((0.0, 180.0), |start| (start.heading_deg, start.heading_sigma_deg));
    let settings = AlignmentConfig {
        heading_from: HeadingOrigin::Stated(StatedHeading {
            heading: Angle::new::<degree>(heading),
            sigma: Angle::new::<degree>(sigma),
        }),
        needs_barometer: false,
        ..AlignmentConfig::new(&ins.noise, biases)
    };
    SelfAlignment::new(ins, settings).map_err(RecordError::setting("[start]"))
}

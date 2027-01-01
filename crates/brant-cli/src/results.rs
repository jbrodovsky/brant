//! What the commands found, as JSON for other programs. The Python package `brant` reads it.
//!
//! The name of each number ends in its unit, such as `rms_m`. What there is no number for is `null`, and so is one that isn't finite,
//! because JSON has no word for it. Each file is an object with a `format`, as the report of `brant doctor` is.

use std::fs;
use std::path::{Path, PathBuf};

use serde_json::{Value, json};
use strapdown::Micros;
use strapdown::uom::si::f64::{Angle, Length, Velocity};
use strapdown::uom::si::{angle, length, velocity};
use strapdown_cli::OutcomeCounts;
use strapdown_cli::replay::Summary;
use strapdown_cli::settings::EstimatorSettings;
use strapdown_cli::simulation::{BatchReport, BudgetReport, ErrorSizes, Parts};
use thiserror::Error;

use crate::board::Comparison;
use crate::budget::{Budget, Measure};
use crate::consistency::{ConsistencyStudy, ErrorsBeside, Sensitivity};
use crate::covariance::Observed;
use crate::covariance::section_of;
use crate::drive::{DriveReplaySummary, DriveSummary, why_gave_up, why_gave_up_dock};
use crate::extension::ExtensionSummary;
use crate::fly::{
    BadEnd, FlightSummary, LegSummary, Medium, MissionSummary, StageSummary, TouchdownSummary, kind_name, what_it_does,
};
use crate::imu_noise::ImuNoiseRecord;
use crate::outage::Outages;
use crate::record::RecordSummary;
use crate::settings::LOCK_FILE;
use crate::size::Size;
use crate::states::FilterOfImu;
use crate::timing::Timing;

/// The results are there, but couldn't be written.
#[derive(Debug, Error)]
#[non_exhaustive]
pub enum WriteError {
    /// The file could not be written.
    #[error("{}: {cause}", path.display())]
    Io {
        /// The file.
        path: PathBuf,
        /// What the operating system said.
        cause: std::io::Error,
    },
    /// The file would replace the input file.
    #[error("{}: this is the input file itself, so no results are written there", .0.display())]
    IsTheInput(PathBuf),
}

/// Counts up when a field changes its meaning or goes away, not when there is a new one. `python/src/brant/program.py` has the numbers
/// that it can read.
const FORMAT: u32 = 1;

/// Writes these `results` to `path`, replacing any file there.
///
/// # Errors
///
/// Returns a [`WriteError`] if the file can't be written.
pub fn write(results: &Value, path: &Path) -> Result<(), WriteError> {
    fs::write(path, format!("{results:#}\n")).map_err(|cause| WriteError::Io {
        path: path.to_owned(),
        cause,
    })
}

/// Writes these `results` to `path`, unless that is the `input` file.
///
/// # Errors
///
/// Returns [`WriteError::IsTheInput`] if `path` is the `input` file, or [`WriteError::Io`] if the file can't be
/// written.
pub fn write_without_replacing(results: &Value, input: &Path, path: &Path) -> Result<(), WriteError> {
    if is_same_file(input, path) {
        return Err(WriteError::IsTheInput(path.to_owned()));
    }
    write(results, path)
}

/// How a flight on a board compares with the one on this computer.
pub fn board(comparison: &Comparison) -> Value {
    json!({"format": FORMAT, "is_same": comparison.is_same(), "flights": comparison})
}

/// Which states the filters have, and what each measurement shows of them.
pub fn states(filters: &[FilterOfImu]) -> Value {
    json!({"format": FORMAT, "filters": filters})
}

/// What the filters work with, and the [`Cargo.lock`](crate::settings::LOCK_FILE) of the program that says so.
pub fn settings(filters: &[EstimatorSettings]) -> Value {
    json!({"format": FORMAT, "filters": filters, "lock_file": LOCK_FILE})
}

/// What `brant doctor settings` says for a log.
pub fn imu_noise(noise: &ImuNoiseRecord) -> Value {
    json!({"format": FORMAT, "imus": noise.imus})
}

/// What `brant doctor timing` found.
pub fn timing(timing: &Timing) -> Value {
    let Timing {
        duration_s,
        estimator_took_s,
        loops,
        sensors,
        measurements,
    } = timing;
    json!({
        "format": FORMAT,
        "estimator_took_s": estimator_took_s,
        "duration_s": duration_s,
        "loops": loops,
        "sensors": sensors,
        "measurements": measurements,
    })
}

/// Whether two paths resolve to the same file, including aliases through an existing parent directory.
pub fn is_same_file(first: &Path, second: &Path) -> bool {
    #[cfg(unix)]
    if let (Ok(first), Ok(second)) = (first.metadata(), second.metadata()) {
        use std::os::unix::fs::MetadataExt;
        return first.dev() == second.dev() && first.ino() == second.ino();
    }

    first == second || resolved(first).is_some_and(|first| Some(first) == resolved(second))
}

/// Whether a file at this `path` would be in the `folder` or anywhere below it, or replace a link that is right in it.
pub(crate) fn is_within(path: &Path, folder: &Path) -> bool {
    let beside = std::path::absolute(path).ok();
    let beside = beside.as_deref().and_then(Path::parent);
    let target = resolved(path);
    let above = target.as_deref().into_iter().flat_map(Path::ancestors).skip(1);
    beside
        .into_iter()
        .chain(above)
        .any(|parent| is_same_file(parent, folder))
}

/// Where a path leads, through links and even if nothing is there yet.
fn resolved(path: &Path) -> Option<PathBuf> {
    fn follow(path: &Path, remaining: usize) -> Option<PathBuf> {
        if remaining == 0 {
            return None;
        }
        let path = std::path::absolute(path).ok()?;
        if let Ok(target) = fs::read_link(&path) {
            return follow(&path.parent()?.join(target), remaining.saturating_sub(1));
        }
        if let Ok(existing) = path.canonicalize() {
            return Some(existing);
        }
        let parent = follow(path.parent()?, remaining.saturating_sub(1))?;
        match path.components().next_back()? {
            std::path::Component::ParentDir => Some(parent.parent()?.to_owned()),
            tail => Some(parent.join(tail)),
        }
    }

    follow(path, 256)
}

/// How a flight went. If it ended badly, `bad_end` says why, and the rest is about the flight until then.
pub fn flight(summary: &FlightSummary, bad_end: Option<&BadEnd>) -> Value {
    let FlightSummary {
        duration,
        legs,
        mission,
        position_error,
        velocity_error,
        attitude_error,
        // The studies of many runs show it.
        score: _,
        outage,
        noisy_imu,
        measurements,
        imu_switches,
        receivers_left_out,
        failures,
        extension,
    } = summary;
    let mut results = json!({
        "format": FORMAT,
        "bad_end": bad_end.map(ToString::to_string),
        "duration_s": duration.as_seconds(),
        "position_error_rms_m": meters(position_error.size.rms),
        "position_error_largest_m": meters(position_error.size.largest),
        "position_error_standard_deviations": position_error.standard_deviations,
        "velocity_error_rms_m_per_s": meters_per_second(velocity_error.size.rms),
        "velocity_error_largest_m_per_s": meters_per_second(velocity_error.size.largest),
        "velocity_error_standard_deviations": velocity_error.standard_deviations,
        "attitude_error_rms_deg": degrees(attitude_error.size.rms),
        "attitude_error_largest_deg": degrees(attitude_error.size.largest),
        "attitude_error_standard_deviations": attitude_error.standard_deviations,
        "outage": outage.map(|outage| json!({
            "begin_s": outage.begin.as_seconds(),
            "end_s": outage.end.as_seconds(),
            "position_error_largest_m": meters(outage.position_error),
            "position_error_largest_standard_deviations": outage.standard_deviations,
        })),
        "legs": legs.iter().map(leg).collect::<Vec<_>>(),
        "mission": mission.as_ref().map(whole_mission),
        "measurements": measurements
            .iter()
            .map(|summary| counts(kind_name(summary.kind), summary.counts))
            .collect::<Vec<_>>(),
        "noisy_imu": noisy_imu.map(|noisy| json!({
            "imu": noisy.imu.0,
            "accel_noise_over_stated": noisy.excess.accel,
            "gyro_noise_over_stated": noisy.excess.gyro,
        })),
        "imu_switches": imu_switches
            .iter()
            .map(|switch| json!({
                "time_s": switch.time.as_seconds(),
                "from": switch.from.0,
                "to": switch.to.0,
                "cause": switch.why(),
            }))
            .collect::<Vec<_>>(),
        "receivers_left_out": receivers_left_out
            .iter()
            .map(|left_out| json!({
                "receiver": left_out.receiver,
                "since_s": left_out.since.as_seconds(),
                "until_s": left_out.until.map(Micros::as_seconds),
            }))
            .collect::<Vec<_>>(),
        "failures": failures
            .iter()
            .map(|failure| json!({
                "part": failure.part,
                "first_s": failure.first.as_seconds(),
                "times": failure.times,
                "last_cause": failure.fault.to_string(),
            }))
            .collect::<Vec<_>>(),
    });
    insert_extension(&mut results, extension.as_ref());
    results
}

/// How a drive went. If it ended badly, `bad_end` says why, and the rest is about the drive until then.
///
/// As in the results of a flight, `position_error` is that of the navigation of the autopilot. `map_position_error` is how far off the
/// robot was on its map.
pub fn drive(summary: &DriveSummary) -> Value {
    let goals = summary.goals.iter().map(|goal| {
        json!({
            "north_m": goal.goal.x,
            "east_m": goal.goal.y,
            "end_s": goal.end.as_seconds(),
            "off_m": meters(goal.off),
            "gave_up": goal.gave_up.map(why_gave_up),
        })
    });
    let reached = summary.goals.iter().filter(|goal| goal.gave_up.is_none()).count();
    let mut results = json!({
        "format": FORMAT,
        "bad_end": summary.bad_end(),
        "duration_s": summary.duration.as_seconds(),
        "mapped_s": summary.mapped.as_seconds(),
        "knows_rooms": summary.knows_rooms,
        "has_gnss": summary.has_gnss,
        "goals_reached": reached,
        "goals": goals.collect::<Vec<_>>(),
        "driven_m": meters(summary.driven),
        "nearest_m": meters(summary.nearest),
        "touched": summary.touched.as_ref().map(ToString::to_string),
        "map_position_error_rms_m": meters(summary.position_error.rms),
        "map_position_error_largest_m": meters(summary.position_error.largest),
        "map_heading_error_rms_deg": degrees(summary.heading_error.rms),
        "map_heading_error_largest_deg": degrees(summary.heading_error.largest),
        "position_error_rms_m": meters(summary.navigation_position_error.rms),
        "position_error_largest_m": meters(summary.navigation_position_error.largest),
        "heading_error_rms_deg": degrees(summary.navigation_heading_error.rms),
        "heading_error_largest_deg": degrees(summary.navigation_heading_error.largest),
        "guard": {"slowed": summary.guard.slowed, "stopped": summary.guard.stopped},
        "floor": summary.floor.as_ref().map(|floor| json!({
            "tool_width_m": meters(floor.tool),
            "done": floor.done,
            "is_finished": floor.is_finished,
            "end_s": floor.end.as_seconds(),
        })),
        "dock": summary.docked.map(|dock| json!({
            "gave_up": dock.gave_up.map(why_gave_up_dock),
            "end_s": dock.end.as_seconds(),
            "ahead_m": meters(dock.off[0]),
            "right_m": meters(dock.off[1]),
            "askew_deg": degrees(dock.askew),
        })),
    });
    insert_extension(&mut results, summary.extension.as_ref());
    results
}

/// What the mapping made of a recorded drive. Without the truth in the recording, nobody knows the errors.
pub fn drive_replay(summary: &DriveReplaySummary) -> Value {
    json!({
        "format": FORMAT,
        "duration_s": summary.duration.as_seconds(),
        "scans": summary.scans,
        "map_position_error_rms_m": summary.position_error.map(|error| meters(error.rms)),
        "map_position_error_largest_m": summary.position_error.map(|error| meters(error.largest)),
        "map_heading_error_rms_deg": summary.heading_error.map(|error| degrees(error.rms)),
        "map_heading_error_largest_deg": summary.heading_error.map(|error| degrees(error.largest)),
    })
}

/// Adds what an extension says. Without one, the results don't mention any.
fn insert_extension(results: &mut Value, extension: Option<&(&'static str, ExtensionSummary)>) {
    if let (Some((name, said)), Some(results)) = (extension, results.as_object_mut()) {
        results.insert("extension".into(), json!({"name": name, "results": said.results}));
    }
}

/// The contents of a live hardware recording.
pub fn recording(summary: &RecordSummary) -> Value {
    json!({
        "format": FORMAT,
        "path": summary.path,
        "runs": summary.runs,
        "recorded_s": summary.recorded.as_seconds(),
        "imu_samples": summary.imu_samples,
        "imu_gaps": summary.imu_gaps,
        "gnss_fixes": summary.gnss_fixes,
        "raw_measurements": summary.raw_measurements,
        "unused_measurements": summary.unused_measurements,
    })
}

fn leg(summary: &LegSummary) -> Value {
    let LegSummary { end, distance, height } = summary;
    json!({
        "end_s": end.as_seconds(),
        "distance_rms_m": meters(distance.rms),
        "distance_largest_m": meters(distance.largest),
        "height_rms_m": meters(height.rms),
        "height_largest_m": meters(height.largest),
    })
}

fn whole_mission(mission: &MissionSummary) -> Value {
    let failsafe = |(time, failsafe): &(Micros, _)| json!({"time_s": time.as_seconds(), "cause": words(failsafe)});
    json!({
        "stages": mission.stages.iter().map(|summary| stage(mission.medium, summary)).collect::<Vec<_>>(),
        "touchdown": mission.touchdown.as_ref().map(touchdown),
        "failsafes": mission.failsafes.iter().map(failsafe).collect::<Vec<_>>(),
    })
}

fn words(value: &impl ToString) -> String {
    value.to_string()
}

fn stage(medium: Medium, summary: &StageSummary) -> Value {
    let part = |size: Option<Size<Length>>, number: fn(&Size<Length>) -> Length| size.map(|size| meters(number(&size)));
    json!({
        "item": summary.stage.item,
        "part": what_it_does(medium, &summary.stage),
        "end_s": summary.end.as_seconds(),
        "distance_rms_m": part(summary.distance, |size| size.rms),
        "distance_largest_m": part(summary.distance, |size| size.largest),
        "height_rms_m": part(summary.height, |size| size.rms),
        "height_largest_m": part(summary.height, |size| size.largest),
    })
}

fn touchdown(summary: &TouchdownSummary) -> Value {
    json!({
        "time_s": summary.time.as_seconds(),
        "along_m": summary.along.map(meters),
        "across_m": summary.across.map(meters),
        "sink_rate_m_per_s": meters_per_second(summary.sink_rate),
        "bank_deg": degrees(summary.bank),
    })
}

/// Which source of errors costs a run how much. The `section` of each is that of the config that has the sensor, and the `number` says which of several
/// it is.
pub fn budget(budget: &Budget) -> Value {
    let measure = match budget.measure {
        Measure::LargestInOutage => "largest_in_outage",
        Measure::OverFlight => "over_flight",
    };
    let parts = budget.parts.iter().map(|part| {
        json!({
            "source": part.source.name(),
            "section": part.source.section(),
            "number": part.source.number(),
            "alone_m": meters(part.alone),
            "share": budget.share(part),
            "whole_with_half_m": meters(budget.whole_with(part, 0.5)),
        })
    });
    json!({
        "format": FORMAT,
        "first_seed": budget.first_seed,
        "runs": budget.runs,
        "measure": measure,
        "whole_m": meters(budget.whole),
        "without_any_m": meters(budget.without_any),
        "left_over_share": budget.left_over(),
        "parts": parts.collect::<Vec<_>>(),
    })
}

/// How large the errors are at each time, and what each of them comes from. A `share` is of the variance, and the `section` of its source is that of
/// the config that has the sensor.
pub fn budget_over_time(budget: &BudgetReport) -> Value {
    let moments = budget.moments.iter().map(|moment| {
        let sources = moment.sources.iter().map(|share| {
            json!({
                "source": share.source,
                "section": section_of(share.source),
                "share": numbers(&share.parts),
            })
        });
        json!({
            "time_s": moment.time_s,
            "real": deviations(&moment.deviations),
            "stated": deviations(&moment.stated),
            "sources": sources.collect::<Vec<_>>(),
        })
    });
    json!({
        "format": FORMAT,
        "estimator": budget.name,
        "moments": moments.collect::<Vec<_>>(),
        "left_out": budget.left_out,
    })
}

fn numbers(parts: &Parts) -> Value {
    json!({
        "horizontal": parts.horizontal,
        "height": parts.height,
        "velocity": parts.velocity,
        "tilt": parts.tilt,
        "heading": parts.heading,
    })
}

fn deviations(parts: &Parts) -> Value {
    json!({
        "horizontal_m": parts.horizontal,
        "height_m": parts.height,
        "velocity_m_per_s": parts.velocity,
        "tilt_deg": parts.tilt,
        "heading_deg": parts.heading,
    })
}

/// Which states of a filter its measurements show, and what the vehicle does that shows them.
pub fn observability(observed: &Observed) -> Value {
    let places = observed.places.iter().map(|place| {
        let [north_m, east_m, down_m] = place.ned_m;
        json!({ "time_s": place.time.as_seconds(), "north_m": north_m, "east_m": east_m, "down_m": down_m })
    });
    let mut results = with_format(json!(observed.report));
    if let Some(results) = results.as_object_mut() {
        results.insert("places".to_owned(), json!(places.collect::<Vec<_>>()));
    }
    results
}

/// Whether an estimator knows how wrong it is, by many runs. The percentiles are over the runs.
pub fn consistency(study: &ConsistencyStudy) -> Value {
    let mut results = with_format(study_of_runs(study));
    if let Some(results) = results.as_object_mut() {
        results.insert("first_seed".to_owned(), json!(first_seed(study)));
    }
    results
}

/// The same for each value of a number.
pub fn sensitivity(sensitivity: &Sensitivity) -> Value {
    let points = sensitivity.points.iter().map(|point| {
        let (study, problem) = match &point.study {
            Ok(study) => (Some(study_of_runs(study)), None),
            Err(cause) => (None, Some(cause)),
        };
        json!({ "number": point.number, "study": study, "problem": problem })
    });
    json!({
        "format": FORMAT,
        "key": sensitivity.key,
        "most_consistent": sensitivity.most_consistent().map(|point| point.number),
        "points": points.collect::<Vec<_>>(),
    })
}

fn with_format(mut results: Value) -> Value {
    if let Some(results) = results.as_object_mut() {
        results.insert("format".to_owned(), json!(FORMAT));
    }
    results
}

/// The seed of the first run, whether it came to its end or not.
fn first_seed(study: &ConsistencyStudy) -> Option<u64> {
    let finished = study.batch.runs.iter().map(|run| run.seed);
    finished.chain(study.failed.iter().map(|run| run.seed)).min()
}

fn study_of_runs(study: &ConsistencyStudy) -> Value {
    let failed = study
        .failed
        .iter()
        .map(|run| json!({ "seed": run.seed, "cause": run.cause }));
    let over_time = study.over_time.iter().map(|moment| {
        let mut errors = errors_beside(moment);
        if let Some(errors) = errors.as_object_mut() {
            errors.insert("time_s".to_owned(), json!(moment.time.as_seconds()));
        }
        errors
    });
    let mut report = BatchReport::from(&study.batch);
    if let Some(estimator) = report.estimators.first_mut() {
        // With the range of chance for a vehicle on a plane.
        estimator.consistency = study.consistency().as_ref().map(Into::into);
    }
    let each_second = BatchReport::from(&study.each_second);
    let each_second = each_second.estimators.first().map(|one| &one.errors_over_time);
    json!({
        "runs": study.batch.runs.len(),
        "failed": failed.collect::<Vec<_>>(),
        "errors": study.over_the_run().as_ref().map(errors_beside),
        "ratios": study.ratios().map(|[position, velocity, attitude]| {
            json!({ "position": position, "velocity": velocity, "attitude": attitude })
        }),
        "over_time": over_time.collect::<Vec<_>>(),
        "each_second": each_second,
        "estimator": report.estimators.first(),
    })
}

/// The RMS of each error, and what the estimator said that it is.
fn errors_beside(errors: &ErrorsBeside) -> Value {
    let sizes = |sizes: &ErrorSizes| {
        json!({
            "position_m": meters(sizes.position),
            "velocity_m_per_s": meters_per_second(sizes.velocity),
            "attitude_deg": degrees(sizes.attitude),
        })
    };
    json!({ "rms": sizes(&errors.errors), "stated": sizes(&errors.stated) })
}

/// How far off the navigation was after losses of GNSS.
pub fn outages(outages: &Outages) -> Value {
    let drift = (1_u32..).zip(&outages.drift).map(|(second, drift)| {
        json!({
            "time_s": f64::from(second),
            "median_m": drift.median,
            "nine_in_ten_m": drift.nine_in_ten,
            "largest_m": drift.largest,
            "stated_m": drift.stated,
        })
    });
    json!({
        "format": FORMAT,
        "count": outages.count,
        "length_s": outages.config.length_s,
        "every_s": outages.config.every_s,
        "reference_m": outages.reference,
        "knows_flight": outages.knows_flight,
        "drift": drift.collect::<Vec<_>>(),
    })
}

/// How the estimators of a replay did.
pub fn replay(summaries: &[Summary]) -> Value {
    let row = |summary: &Summary| {
        let mut row = counts(&summary.name, summary.counts);
        let errors = summary.errors_at_recorded_fixes;
        let error = |number: fn(&strapdown_cli::score::ErrorSummary) -> Length| errors.as_ref().map(number).map(meters);
        let more = json!({
            "segments": summary.segments,
            "position_nis_per_degree_of_freedom": summary.position_nis_per_degree_of_freedom,
            "velocity_nis_per_degree_of_freedom": summary.velocity_nis_per_degree_of_freedom,
            "error_at_fixes_rms_m": error(|errors| errors.rms),
            "error_at_fixes_median_m": error(|errors| errors.median),
            "error_at_fixes_p95_m": error(|errors| errors.p95),
            "error_at_fixes_largest_m": error(|errors| errors.max),
        });
        if let (Some(row), Value::Object(more)) = (row.as_object_mut(), more) {
            row.extend(more);
        }
        row
    };
    json!({
        "format": FORMAT,
        "filters": summaries.iter().map(row).collect::<Vec<_>>(),
    })
}

fn counts(name: &str, counts: OutcomeCounts) -> Value {
    json!({
        "name": name,
        "accepted": counts.accepted,
        "forced": counts.forced,
        "rejected": counts.rejected,
        "unused": counts.unused,
    })
}

fn meters(value: Length) -> f64 {
    value.get::<length::meter>()
}

fn meters_per_second(value: Velocity) -> f64 {
    value.get::<velocity::meter_per_second>()
}

fn degrees(value: Angle) -> f64 {
    value.get::<angle::degree>()
}

#[cfg(all(test, unix))]
mod collision_tests {
    #[test]
    fn dangling_links_resolve_to_future_outputs() {
        let folder = std::env::temp_dir().join(format!("brant-dangling-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        let link = folder.join("report.json");
        std::os::unix::fs::symlink("new/replay.mcap", &link).unwrap();
        assert!(super::is_same_file(&link, &folder.join("new/replay.mcap")));
        std::fs::remove_dir_all(folder).unwrap();
    }
}

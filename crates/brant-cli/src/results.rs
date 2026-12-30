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
use thiserror::Error;

use crate::fly::{
    BadEnd, FlightSummary, LegSummary, Medium, MissionSummary, StageSummary, TouchdownSummary, kind_name, what_it_does,
};
use crate::outage::Outages;
use crate::size::Size;

/// The results are there, but couldn't be written.
#[derive(Debug, Error)]
#[error("{}: {cause}", path.display())]
pub struct WriteError {
    path: PathBuf,
    cause: std::io::Error,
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
    fs::write(path, format!("{results:#}\n")).map_err(|cause| WriteError {
        path: path.to_owned(),
        cause,
    })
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
        outage,
        noisy_imu,
        measurements,
        imu_switches,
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
    // Without an extension, the results don't mention any.
    if let (Some((name, said)), Some(results)) = (extension, results.as_object_mut()) {
        results.insert("extension".into(), json!({"name": name, "results": said.results}));
    }
    results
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

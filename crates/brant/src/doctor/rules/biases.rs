//! Rule 7: biases of the IMU that don't settle, or that are at their limit.

use crate::logs::{Bias, BiasOf, Flight, Series, Span};

use super::{Verdict, outcome, owned, well_in_the_air};
use crate::doctor::chart::Chart;
use crate::doctor::diagnosis::{Finding, Severity};
use crate::doctor::statistics::mean;

/// The shortest flight in which a bias should settle, in seconds.
const TIME_TO_SETTLE: f64 = 60.0;
/// From this share of its limit on, a bias counts as being at the limit.
const AT_THE_LIMIT: f64 = 0.9;

/// Rule 7.
pub(super) fn check(flight: &Flight) -> Verdict {
    if flight.biases.is_empty() {
        return Err("the log doesn't have the biases that the estimator learned".to_owned());
    }
    let flown = well_in_the_air(flight)?;
    let mut findings: Vec<Finding> = flight
        .biases
        .iter()
        .filter_map(|bias| at_limit(flight, bias, &flown))
        .collect();
    let time: f64 = flown.iter().map(Span::duration).sum();
    if time < TIME_TO_SETTLE {
        return if findings.is_empty() {
            Err(format!("{time:.0} s in the air are too short for a bias to settle"))
        } else {
            Ok(outcome(findings, String::new()))
        };
    }
    for of in [BiasOf::Gyro, BiasOf::Accelerometer] {
        findings.extend(drifting(flight, of, &flown));
    }
    Ok(outcome(
        findings,
        "The biases of the IMU settled in the air, and none is at its limit.".to_owned(),
    ))
}

/// The name of a sensor, its unit for people, and how many of them are one of the estimator's.
const fn words(of: BiasOf) -> (&'static str, &'static str, f64) {
    match of {
        BiasOf::Gyro => ("gyroscope", "degrees/s", 180.0 / std::f64::consts::PI),
        BiasOf::Accelerometer => ("accelerometer", "m/s²", 1.0),
    }
}

/// The finding on a bias that is as large as it can be.
fn at_limit(flight: &Flight, bias: &Bias, flown: &[Span]) -> Option<Finding> {
    let limit = bias.limit?;
    let numbers = bias.bias.during(flown);
    let is_there = |number: &&f64| number.abs() >= AT_THE_LIMIT * limit;
    let share = 100.0 * numbers.numbers().iter().filter(is_there).count() as f64 / numbers.len().max(1) as f64;
    if share < 5.0 {
        return None;
    }
    let (name, unit, scale) = words(bias.of);
    let chart = chart(flight, bias.of)
        .with_limit(limit * scale, "limit")
        .with_limit(-limit * scale, "");
    Some(Finding {
        severity: Severity::Serious,
        title: format!("The bias of the {name} along {} is at its limit", bias.axis),
        evidence: format!(
            "For {share:.0} % of the time in the air, the estimator wanted a bias of {:.2} {unit}, the largest that it \
             may have, or more. What is left over goes into the attitude, the velocity and the height.",
            limit * scale
        ),
        causes: causes(),
        actions: actions(),
        chart: Some(chart),
        at_s: None,
    })
}

/// The finding on the axis of a sensor whose bias changed the most late in the flight.
fn drifting(flight: &Flight, of: BiasOf, flown: &[Span]) -> Option<Finding> {
    let (name, unit, scale) = words(of);
    let (warning, serious) = match of {
        BiasOf::Gyro => (0.3, 1.0),
        BiasOf::Accelerometer => (0.15, 0.4),
    };
    let changes = flight.biases.iter().filter(|bias| bias.of == of).filter_map(|bias| {
        let change = late_change(&bias.bias.during(flown))? * scale;
        Some((bias, change))
    });
    let (bias, change) = changes.max_by(|one, other| one.1.abs().total_cmp(&other.1.abs()))?;
    let severity = match change.abs() {
        size if size > serious => Severity::Serious,
        size if size > warning => Severity::Warning,
        _ => return None,
    };
    Some(Finding {
        severity,
        title: format!("The bias of the {name} didn't settle"),
        evidence: format!(
            "Along {}, it was {change:+.2} {unit} different in the last third of the flight from what it was in the \
             second third. A change of {warning} is already much.",
            bias.axis
        ),
        causes: causes(),
        actions: actions(),
        chart: Some(chart(flight, of)),
        at_s: None,
    })
}

/// How different the mean of the last third of `numbers` is from that of the second third.
fn late_change(numbers: &Series) -> Option<f64> {
    let third = numbers.len() / 3;
    let mut thirds = numbers.numbers().rchunks(third.max(1));
    let last = mean(thirds.next()?)?;
    Some(last - mean(thirds.next()?)?)
}

/// The three axes of the bias of a sensor.
fn chart(flight: &Flight, of: BiasOf) -> Chart {
    let (name, unit, scale) = words(of);
    let axes: Vec<(&str, Series)> = flight
        .biases
        .iter()
        .filter(|bias| bias.of == of)
        .map(|bias| {
            (
                bias.axis,
                bias.bias.points().map(|(time, bias)| (time, bias * scale)).collect(),
            )
        })
        .collect();
    let lines: Vec<(&str, &Series)> = axes.iter().map(|(axis, bias)| (*axis, bias)).collect();
    let title = format!("Bias of the {name}, as the estimator learned it");
    Chart::over_time(&title, &format!("bias ({unit})"), flight.logged.start, &lines)
}

fn causes() -> Vec<String> {
    owned(&[
        "The IMU was still warming up.",
        "The IMU isn't calibrated, or its calibration is old.",
        "The estimator puts something else into the bias, such as vibration, a wrong delay or a wrong antenna position.",
    ])
}

fn actions() -> Vec<String> {
    owned(&[
        "Calibrate the gyroscope and the accelerometer, best also over temperature.",
        "Let the autopilot warm up before you take off.",
        "Rule out vibration first (rule 6).",
    ])
}

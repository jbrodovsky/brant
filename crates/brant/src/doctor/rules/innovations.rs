//! Rules 1 to 3: what the innovations say about the estimator.
//!
//! An innovation is how far a measurement was from what the estimator expected. Over the standard deviation that the
//! estimator expects of it, innovations of a consistent filter look like noise with a mean of 0 and a deviation of 1.

use crate::logs::{Flight, Innovations, Measurement, Series, Span};

use super::{Verdict, advice, name_of, outcome, owned, well_in_the_air};
use crate::doctor::chart::Chart;
use crate::doctor::diagnosis::{Finding, Severity};
use crate::doctor::statistics::{autocorrelation, mean, percentile, usual_distance};

/// How many innovations say anything.
const ENOUGH: usize = 40;
/// Half of all normally distributed numbers are closer to their mean than this many standard deviations.
const HALF: f64 = 0.674_5;

/// Rule 1: innovations are larger than the estimator says they should be.
pub(super) fn check_size(flight: &Flight) -> Verdict {
    let flown = well_in_the_air(flight)?;
    let mut findings = Vec::new();
    let mut checked = Vec::new();
    for innovations in &flight.innovations {
        let numbers = innovations.normalized.during(&flown);
        let Some(spread) = spread(innovations, &numbers) else {
            continue;
        };
        add_name(&mut checked, innovations);
        let severity = match spread {
            2.5.. => Severity::Serious,
            1.5.. => Severity::Warning,
            _ => continue,
        };
        findings.push((innovations, spread, too_large(flight, innovations, severity, spread)));
    }
    judged(
        worst_axes(findings),
        &checked,
        "are as large as the estimator expects, or smaller",
    )
}

/// How large innovations usually are, in the standard deviations that the estimator expects. Refused ones hardly count,
/// because they are few, and neither does an offset, which is rule 2.
fn spread(innovations: &Innovations, numbers: &Series) -> Option<f64> {
    if numbers.len() < ENOUGH {
        return None;
    }
    if innovations.has_sign {
        let middle = percentile(numbers.numbers(), 50)?;
        return Some(usual_distance(numbers.numbers(), middle)? / HALF);
    }
    // The size of two or three axes together is seldom near 0, so its median is larger.
    let expected = match innovations.measurement {
        Measurement::GnssPosition => 0.83,
        Measurement::GnssVelocity | Measurement::MagneticField => 0.89,
        _ => HALF,
    };
    Some(percentile(numbers.numbers(), 50)? / expected)
}

fn too_large(flight: &Flight, innovations: &Innovations, severity: Severity, spread: f64) -> Finding {
    let name = name_of(innovations);
    Finding {
        severity,
        title: format!("The {name} is off by more than the estimator thinks it can be"),
        evidence: format!(
            "In the air, the usual innovation is {spread:.1} times as large as the estimator expects. About 1 is right."
        ),
        causes: owned(&[
            "The noise that is set for the sensor is too small.",
            "The noise that is set for the IMU is too small, for example because the vehicle vibrates.",
            "The sensor itself is worse than it says.",
        ]),
        actions: owned(&[
            "Rule out vibration (rule 6) and a wrong delay (rule 10) first. More noise would only hide them.",
            "Then raise the noise that is set for this sensor by about the factor above, and fly again.",
        ]),
        chart: Some(normalized_chart(flight, innovations, &name)),
        at_s: None,
    }
}

/// The normalised innovations over time, with the limits that they should seldom pass.
fn normalized_chart(flight: &Flight, innovations: &Innovations, name: &str) -> Chart {
    let chart = Chart::over_time(
        &format!("Innovations of the {name}"),
        "innovation (standard deviations)",
        flight.logged.start,
        &[(name, &innovations.normalized)],
    )
    .with_limit(3.0, "3 standard deviations");
    if innovations.has_sign {
        chart.with_limit(-3.0, "")
    } else {
        chart
    }
}

/// Rule 2: the mean of the innovations isn't 0.
pub(super) fn check_mean(flight: &Flight) -> Verdict {
    let flown = well_in_the_air(flight)?;
    let mut findings = Vec::new();
    let mut checked = Vec::new();
    for innovations in signed(flight)? {
        let numbers = innovations.normalized.during(&flown);
        let Some(offset) = offset(numbers.numbers()) else {
            continue;
        };
        add_name(&mut checked, innovations);
        let severity = match offset.size.abs() {
            1.0.. if offset.is_sure => Severity::Serious,
            0.5.. if offset.is_sure => Severity::Warning,
            _ => continue,
        };
        let finding = off_to_one_side(flight, innovations, severity, offset.size, &flown);
        findings.push((innovations, offset.size.abs(), finding));
    }
    judged(worst_axes(findings), &checked, "have a mean near 0")
}

/// The innovations with a sign, or why there are none.
fn signed(flight: &Flight) -> Result<impl Iterator<Item = &Innovations>, String> {
    if flight.innovations.is_empty() {
        return Err("the log has no innovations".to_owned());
    }
    if flight.innovations.iter().all(|innovations| !innovations.has_sign) {
        return Err("the log has only the size of the innovations, not their direction".to_owned());
    }
    Ok(flight.innovations.iter().filter(|innovations| innovations.has_sign))
}

/// The mean of innovations.
struct Offset {
    /// The mean, in standard deviations.
    size: f64,
    /// Whether it is much more than what chance could do.
    is_sure: bool,
}

fn offset(numbers: &[f64]) -> Option<Offset> {
    if numbers.len() < ENOUGH {
        return None;
    }
    // One wild number shall not move the mean.
    let tame: Vec<f64> = numbers.iter().map(|number| number.clamp(-5.0, 5.0)).collect();
    let size = mean(&tame)?;
    let memory = autocorrelation(&tame).unwrap_or(0.0).clamp(0.0, 0.99);
    // Numbers that depend on each other say less than as many that don't.
    let independent = tame.len() as f64 * (1.0 - memory) / (1.0 + memory);
    let error = usual_distance(&tame, size)? / HALF / libm::sqrt(independent);
    Some(Offset {
        size,
        is_sure: size.abs() > 3.0 * error,
    })
}

fn off_to_one_side(
    flight: &Flight,
    innovations: &Innovations,
    severity: Severity,
    offset: f64,
    flown: &[Span],
) -> Finding {
    let name = name_of(innovations);
    let raw = mean(innovations.raw.during(flown).numbers()).map_or_else(String::new, |raw| {
        format!(", which is {:.2} {}", raw, innovations.measurement.unit())
    });
    let (causes, actions) = advice::for_offset(innovations.measurement);
    Finding {
        severity,
        title: format!("The estimator's {name} is always off to the same side"),
        evidence: format!(
            "In the air, the mean of the innovations is {offset:+.1} standard deviations{raw}. It should be near 0. The \
             sign is that of the prediction minus the measurement."
        ),
        causes: owned(causes),
        actions: owned(actions),
        chart: Some(normalized_chart(flight, innovations, &name).with_limit(offset, "mean")),
        at_s: None,
    }
}

/// Rule 3: an innovation says what the next one will be, so the estimator leaves something unused.
pub(super) fn check_memory(flight: &Flight) -> Verdict {
    let flown = well_in_the_air(flight)?;
    let mut findings = Vec::new();
    let mut checked = Vec::new();
    for innovations in signed(flight)? {
        let numbers = innovations.normalized.during(&flown);
        let Some((memory, spread)) = autocorrelation(numbers.numbers()).zip(spread(innovations, &numbers)) else {
            continue;
        };
        add_name(&mut checked, innovations);
        // What is small in comparison with the noise doesn't matter, however smooth it is.
        if memory < 0.7 || spread < 0.7 {
            continue;
        }
        findings.push((innovations, memory, with_memory(flight, innovations, memory)));
    }
    judged(worst_axes(findings), &checked, "look like noise, or are small")
}

fn with_memory(flight: &Flight, innovations: &Innovations, memory: f64) -> Finding {
    let name = name_of(innovations);
    Finding {
        severity: Severity::Note,
        title: format!("Errors of the {name} last from one measurement to the next"),
        evidence: format!(
            "In the air, each innovation has a correlation of {memory:.2} with the next one in the log. Noise would \
             have 0."
        ),
        causes: owned(&[
            "Something is missing in the estimator's model, such as a delay, a lever arm or a bias.",
            "The noise that is set for the IMU is too small, so the estimator follows its sensors too slowly.",
        ]),
        actions: owned(&[
            "By itself, this is no reason for alarm. With a finding of rule 1 or 2 for the same sensor, start there.",
        ]),
        chart: Some(normalized_chart(flight, innovations, &name)),
        at_s: None,
    }
}

/// One finding for each measurement: the one on its worst axis, which names the others. `findings` has each with how bad
/// it is.
fn worst_axes(findings: Vec<(&Innovations, f64, Finding)>) -> Vec<Finding> {
    let mut worst: Vec<(&Innovations, f64, Finding, Vec<&str>)> = Vec::new();
    for (innovations, size, finding) in findings {
        let same = worst
            .iter_mut()
            .find(|(other, ..)| other.measurement == innovations.measurement);
        match same {
            Some((axis, largest, kept, others)) if size > *largest => {
                others.push(axis.axis);
                (*axis, *largest, *kept) = (innovations, size, finding);
            }
            Some((_, _, _, others)) => others.push(innovations.axis),
            None => worst.push((innovations, size, finding, Vec::new())),
        }
    }
    worst
        .into_iter()
        .map(|(_, _, mut finding, others)| {
            if !others.is_empty() {
                let others: Vec<String> = others.into_iter().map(str::to_owned).collect();
                let evidence = finding.evidence;
                finding.evidence = format!("{evidence} It is similar, but less, for {}.", listed(&others));
            }
            finding
        })
        .collect()
}

/// Adds what was measured to the names of what was `checked`. Its axes have one name together.
fn add_name(checked: &mut Vec<String>, innovations: &Innovations) {
    let name = innovations.measurement.to_string();
    if !checked.contains(&name) {
        checked.push(name);
    }
}

/// The outcome for the innovations that could be `checked`.
fn judged(findings: Vec<Finding>, checked: &[String], well: &str) -> Verdict {
    if checked.is_empty() {
        return Err(format!("no sensor has {ENOUGH} innovations in the air in this log"));
    }
    Ok(outcome(
        findings,
        format!("The innovations of {} {well}.", listed(checked)),
    ))
}

/// The `names` in a sentence.
fn listed(names: &[String]) -> String {
    match names {
        [first @ .., last] if !first.is_empty() => format!("{} and {last}", first.join(", ")),
        _ => names.concat(),
    }
}

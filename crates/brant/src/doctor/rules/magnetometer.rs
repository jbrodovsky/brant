//! Rule 8: a magnetometer that measures the motors' currents.

use crate::logs::{Flight, Series, Span};

use super::{EDGE, Verdict, outcome, owned, pairs, well_in_the_air};
use crate::doctor::chart::{Chart, Marks};
use crate::doctor::diagnosis::{Finding, Severity};
use crate::doctor::statistics::{Fit, fit, percentile};

/// The smallest correlation that counts.
const CORRELATED: f64 = 0.6;

/// How hard the motors worked.
pub(super) struct Load<'a> {
    /// What stands for it.
    pub(super) name: &'static str,
    /// It with its unit.
    pub(super) label: &'static str,
    pub(super) series: &'a Series,
    /// How much it changed in the air: from what it was below for 5 % of the time to what it was above for 5 %.
    pub(super) range: f64,
}

/// The current of the battery if it changed enough in the air, and else the throttle.
pub(super) fn load<'a>(flight: &'a Flight, flown: &[Span]) -> Result<Load<'a>, String> {
    let range = |series: &Series| {
        let numbers = series.during(flown);
        let (low, high) = (percentile(numbers.numbers(), 5)?, percentile(numbers.numbers(), 95)?);
        Some(high - low)
    };
    if let Some(range) = range(&flight.current).filter(|range| *range >= 3.0) {
        return Ok(Load {
            name: "current",
            label: "current of the battery (A)",
            series: &flight.current,
            range,
        });
    }
    match range(&flight.throttle) {
        Some(range) if range >= 0.1 => Ok(Load {
            name: "throttle",
            label: "throttle (0 to 1)",
            series: &flight.throttle,
            range,
        }),
        Some(_) => Err("the throttle hardly changed in the air".to_owned()),
        None => Err("the log has neither the current nor the throttle".to_owned()),
    }
}

/// Rule 8.
pub(super) fn check(flight: &Flight) -> Verdict {
    if flight.magnetic_strengths.is_empty() {
        return Err("the log has no magnetometer".to_owned());
    }
    let flown = well_in_the_air(flight)?;
    let step = step(flight, &flown);
    let load = match load(flight, &flown) {
        Ok(load) => load,
        Err(why) if step.is_none() => return Err(why),
        Err(_) => return Ok(outcome(step.into_iter().map(|(_, step)| step).collect(), String::new())),
    };
    let dependences: Vec<(usize, Dependence)> = flight
        .magnetic_strengths
        .iter()
        .enumerate()
        .filter_map(|(number, strength)| Some((number, dependence(&strength.during(&flown), &load)?)))
        .collect();
    let Some((number, worst)) = worst_of(&dependences) else {
        let why = "the magnetometer has too few measurements in the air";
        return step
            .map(|(_, step)| outcome(vec![step], String::new()))
            .ok_or_else(|| why.to_owned());
    };
    let severity = match worst.share {
        _ if !worst.is_correlated() => None,
        30.0.. => Some(Severity::Serious),
        8.0.. => Some(Severity::Warning),
        _ => None,
    };
    let finding = severity.map(|severity| (*number, finding(severity, *number, worst.clone(), &load)));
    Ok(outcome(
        without_repeats(finding, step),
        format!(
            "Over the range of the {} in the air, the strength of the field changed by {:.0} % along with it.",
            load.name, worst.share
        ),
    ))
}

/// Both findings, each with the number of its magnetometer. If they are on the same one, they have the same cause, and only
/// the worse one stays, or else the one with the load.
fn without_repeats(with_load: Option<(usize, Finding)>, step: Option<(usize, Finding)>) -> Vec<Finding> {
    match (with_load, step) {
        (Some((one, with_load)), Some((other, step))) if one == other => {
            vec![if step.severity > with_load.severity {
                step
            } else {
                with_load
            }]
        }
        (with_load, step) => with_load.into_iter().chain(step).map(|(_, finding)| finding).collect(),
    }
}

/// The finding that the field is another one in the air than on the ground before, where the motors were off or slow, and
/// the number of the magnetometer.
fn step(flight: &Flight, flown: &[Span]) -> Option<(usize, Finding)> {
    let take_off = flown.first()?.start;
    let ground = [Span {
        start: flight.logged.start,
        end: flight.airborne.as_ref()?.first()?.start - EDGE,
    }];
    let changes = flight
        .magnetic_strengths
        .iter()
        .enumerate()
        .filter_map(|(number, strength)| {
            let before = strength.during(&ground);
            let before = percentile(before.numbers(), 50).filter(|usual| *usual > 0.0)?;
            let after = percentile(strength.during(flown).numbers(), 50)?;
            Some((number, before, after, 100.0 * (after - before) / before))
        });
    let (number, before, after, change) = changes.max_by(|one, other| one.3.abs().total_cmp(&other.3.abs()))?;
    let severity = match change.abs() {
        30.0.. => Severity::Serious,
        15.0.. => Severity::Warning,
        _ => return None,
    };
    let strength = flight.magnetic_strengths.get(number)?;
    let finding = Finding {
        severity,
        title: format!("Magnetometer {number} measures another field in the air than on the ground"),
        evidence: format!(
            "The strength of the field was {before:.2} gauss before the take-off and {after:.2} gauss in the air, which \
             is {change:+.0} %. The Earth's field doesn't change with height like that."
        ),
        causes: owned(&[
            "The currents of the motors disturb the magnetometer.",
            "The vehicle started close to steel, as on a car or on concrete with steel in it.",
        ]),
        actions: owned(&[
            "Start the motors on the ground without propellers, and see if the field changes. If so, move the \
             magnetometer away from the wires, for example onto a mast.",
            "If the motors change nothing, start somewhere else.",
        ]),
        chart: Some(
            Chart::over_time(
                "Strength of the magnetic field",
                "field (gauss)",
                flight.logged.start,
                &[("field", strength)],
            )
            .with_spans(
                &[Span {
                    start: take_off,
                    end: flown.last()?.end,
                }],
                flight.logged.start,
            ),
        ),
        at_s: None,
    };
    Some((number, finding))
}

/// How the strength of the field depends on the load.
#[derive(Clone, Debug)]
struct Dependence {
    points: Vec<(f64, f64)>,
    line: Fit,
    /// How much the strength changes over the range of the load, in percent.
    share: f64,
}

impl Dependence {
    /// Whether the strength follows the load at all.
    fn is_correlated(&self) -> bool {
        self.line.correlation.abs() >= CORRELATED
    }
}

/// The magnetometer that follows the load the most, or if none does, the one whose field changed the most.
fn worst_of(dependences: &[(usize, Dependence)]) -> Option<&(usize, Dependence)> {
    dependences.iter().max_by(|(_, one), (_, other)| {
        let by_share = one.share.total_cmp(&other.share);
        one.is_correlated().cmp(&other.is_correlated()).then(by_share)
    })
}

fn dependence(strength: &Series, load: &Load<'_>) -> Option<Dependence> {
    let points = pairs(load.series, strength);
    if points.len() < 40 {
        return None;
    }
    let line = fit(&points)?;
    let usual = percentile(strength.numbers(), 50).filter(|usual| *usual > 0.0)?;
    let share = 100.0 * (line.slope * load.range).abs() / usual;
    Some(Dependence { points, line, share })
}

fn finding(severity: Severity, number: usize, found: Dependence, load: &Load<'_>) -> Finding {
    Finding {
        severity,
        title: format!("Magnetometer {number} follows the {}", load.name),
        evidence: format!(
            "Over the range of the {} in the air, the strength of the field changes by {:.0} %, with a correlation of \
             {:.2}. The Earth's field is the same everywhere within a flight. The heading turns with this error.",
            load.name, found.share, found.line.correlation
        ),
        causes: owned(&[
            "The magnetometer is close to the wires between battery, speed controllers and motors.",
            "The wires to and from the battery aren't twisted, so their fields don't cancel.",
            "The magnetometer isn't calibrated, and the vehicle tilts more when the motors work harder.",
        ]),
        actions: owned(&[
            "Move the magnetometer away from the wires, for example onto a mast, and twist the battery's wires.",
            "If it can't move, use the autopilot's calibration against current or throttle.",
            "Calibrate again and fly again.",
        ]),
        chart: Some(scatter(
            "Strength of the magnetic field",
            "field (gauss)",
            load,
            found.points,
            found.line,
        )),
        at_s: None,
    }
}

/// Points of `y` over the load, with the line through them.
pub(super) fn scatter(title: &str, y_label: &str, load: &Load<'_>, points: Vec<(f64, f64)>, line: Fit) -> Chart {
    let step = points.len().div_ceil(800).max(1);
    Chart {
        title: format!("{title} against the {}", load.name),
        x_label: load.label.to_owned(),
        y_label: y_label.to_owned(),
        marks: Marks::Points {
            points: points.into_iter().step_by(step).collect(),
            line: (line.slope, line.offset),
        },
        limits: Vec::new(),
        spans: Vec::new(),
    }
}

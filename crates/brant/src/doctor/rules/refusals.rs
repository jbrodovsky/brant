//! Rule 4: measurements that the estimator refused, and what followed.

use crate::logs::{Event, EventKind, Flight, Refusals, Series, Span};

use super::{Verdict, capitalized, clock, counted, in_the_air, outcome, owned, since_start};
use crate::doctor::chart::Chart;
use crate::doctor::diagnosis::{Finding, Severity};

/// Refusals that are at most this many seconds apart belong together.
const TOGETHER: f64 = 1.0;
/// Without a word for more than this many seconds, nobody knows if the refusals went on. Some logs have one row a second.
const SILENCE: f64 = 3.0;
/// What happens within this many seconds after refusals followed from them.
const AFTER: f64 = 5.0;

/// Rule 4.
pub(super) fn check(flight: &Flight) -> Verdict {
    if flight.refusals.is_empty() {
        return Err("the log doesn't say which measurements were refused".to_owned());
    }
    let flown = in_the_air(flight)?;
    let mut findings = Vec::new();
    let mut seen: Vec<Vec<Span>> = Vec::new();
    for refusals in &flight.refusals {
        let refused = refusals.refused.during(&flown);
        // What was refused before a landing doesn't go on after the next take-off.
        let runs: Vec<Span> = flown.iter().flat_map(|span| runs(&refused.during(&[*span]))).collect();
        // The field and the heading of a magnetometer are refused together.
        if !runs.is_empty() && !seen.contains(&runs) {
            findings.push(finding(flight, refusals, &refused, &runs));
            seen.push(runs);
        }
    }
    Ok(outcome(
        findings,
        format!(
            "The estimator refused nothing in the air, of {}.",
            counted(flight.refusals.len(), "kind of measurement", "kinds of measurements")
        ),
    ))
}

/// The times in which measurements were refused. Each lasts until the first one that wasn't, or until the log falls
/// silent.
fn runs(refused: &Series) -> Vec<Span> {
    let mut runs: Vec<Span> = Vec::new();
    let mut was_refused = false;
    for (time, number) in refused.points() {
        let is_refused = number > 0.0;
        match runs.last_mut() {
            Some(run) if was_refused && time - run.end <= SILENCE => run.end = time,
            Some(run) if is_refused && time - run.end <= TOGETHER => run.end = time,
            _ if is_refused => runs.push(Span { start: time, end: time }),
            _ => {}
        }
        was_refused = is_refused;
    }
    runs
}

fn finding(flight: &Flight, refusals: &Refusals, refused: &Series, runs: &[Span]) -> Finding {
    let count = refused.numbers().iter().filter(|number| **number > 0.0).count();
    let share = 100.0 * count as f64 / refused.len() as f64;
    let longest = runs
        .iter()
        .max_by(|one, other| one.duration().total_cmp(&other.duration()));
    let (duration, start) = longest.map_or((0.0, 0.0), |run| (run.duration(), run.start));
    let followed = followed(flight, runs);
    let severity = match duration {
        _ if followed.is_some() && duration >= TOGETHER => Severity::Serious,
        10.0.. => Severity::Serious,
        1.0.. => Severity::Warning,
        _ => Severity::Note,
    };
    let after = followed.map_or_else(String::new, |event| {
        format!(" At {}, this followed: {}.", clock(flight, event.time), event.text)
    });
    let what = refusals.measurement;
    Finding {
        severity,
        title: format!("The estimator refused the {what}"),
        evidence: format!(
            "In the air, {share:.1} % of it was too far from what the estimator expected, {}. The longest lasted \
             {duration:.1} s and began at {}.{after}",
            match runs.len() {
                1 => "all at one time".to_owned(),
                count => format!("at {count} different times"),
            },
            clock(flight, start)
        ),
        causes: owned(&[
            "The sensor was wrong for a while, as after a GNSS jump or near a magnetic disturbance.",
            "The estimator itself was wrong, so it refused good measurements. Then other sensors are refused too.",
            "The noise that is set for the sensor or for the IMU is too small.",
        ]),
        actions: owned(&[
            "A few single refusals are normal: this is how an estimator gets past bad measurements.",
            "If they last, see what the sensor said at that time, and don't widen the limit before you know why.",
        ]),
        chart: Some(chart(flight, refusals, runs)),
        at_s: longest.map(|run| since_start(flight, run.start)),
    }
}

/// The first event that followed one of the `runs`.
fn followed<'a>(flight: &'a Flight, runs: &[Span]) -> Option<&'a Event> {
    let is_consequence = |event: &&Event| {
        event.kind != EventKind::Fault
            && runs
                .iter()
                .any(|run| (run.start..run.end + AFTER).contains(&event.time))
    };
    flight
        .events
        .iter()
        .filter(is_consequence)
        .find(|event| match event.kind {
            // Tiny resets are common.
            EventKind::Reset { of, by } => by >= super::events::notable(of),
            _ => true,
        })
}

/// The innovations of the refused measurement, or if the log doesn't have them, when it was refused.
fn chart(flight: &Flight, refusals: &Refusals, runs: &[Span]) -> Chart {
    let start = flight.logged.start;
    let innovations: Vec<(&str, &Series)> = flight
        .innovations
        .iter()
        .filter(|innovations| innovations.measurement == refusals.measurement)
        .map(|innovations| (innovations.axis, &innovations.normalized))
        .collect();
    let name = capitalized(&refusals.measurement.to_string());
    if innovations.is_empty() {
        let title = format!("{name}: 1 where it was refused");
        return Chart::over_time(&title, "refused", start, &[("", &refusals.refused)]).with_spans(runs, start);
    }
    let title = format!("{name}: innovations, and when it was refused");
    Chart::over_time(&title, "innovation (standard deviations)", start, &innovations).with_spans(runs, start)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn refusals_that_are_close_belong_together() {
        let numbers = [0.0, 1.0, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0];
        let refused = (0..).zip(numbers).map(|(row, number)| (f64::from(row) / 2.0, number));
        let runs = runs(&refused.collect());
        assert_eq!(runs, [Span { start: 0.5, end: 2.5 }, Span { start: 5.0, end: 5.5 }]);
    }

    #[test]
    fn the_last_refusal_counts_and_silence_does_not() {
        let at_the_end = [(0.0, 1.0), (0.5, 0.0), (1.0, 1.0)].into_iter().collect();
        assert_eq!(runs(&at_the_end), [Span { start: 0.0, end: 1.0 }]);
        let silent = [(0.0, 1.0), (0.5, 1.0), (60.0, 0.0), (61.0, 1.0)].into_iter().collect();
        assert_eq!(
            runs(&silent),
            [Span { start: 0.0, end: 0.5 }, Span { start: 61.0, end: 61.0 }]
        );
    }
}

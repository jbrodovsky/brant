//! The twelve rules.

mod advice;
mod barometer;
mod biases;
mod delay;
mod events;
mod gnss;
mod innovations;
mod magnetometer;
mod refusals;
mod timestamps;
mod vibration;

use crate::logs::{Flight, Innovations, Series, Span};

use crate::doctor::diagnosis::{Finding, Outcome};

/// What a rule returns: an outcome, or why it could not check.
type Verdict = Result<Outcome, String>;

/// The name of a rule, and what does it.
type Rule = (&'static str, fn(&Flight) -> Verdict);

/// Every rule with its name, in the order of their numbers.
pub(super) const ALL: [Rule; 12] = [
    ("Innovations larger than expected", innovations::check_size),
    ("Innovations off to one side", innovations::check_mean),
    ("Innovations that depend on the last ones", innovations::check_memory),
    ("Refused measurements", refusals::check),
    ("Resets and faults", events::check),
    ("Vibration and clipping", vibration::check),
    ("IMU biases that don't settle", biases::check),
    ("Magnetometer that follows the motors", magnetometer::check),
    ("Barometer that follows the throttle or the ground", barometer::check),
    ("Delay of the GNSS receiver", delay::check),
    ("Timestamps and lost samples", timestamps::check),
    ("GNSS quality and jumps", gnss::check),
];

/// The shortest time in the air that says anything, in seconds.
const SHORTEST_FLIGHT: f64 = 10.0;
/// What is left out after a take-off and before a landing, in seconds. The estimator settles, and the ground disturbs
/// the sensors.
const EDGE: f64 = 3.0;

/// When the vehicle was in the air.
fn in_the_air(flight: &Flight) -> Result<Vec<Span>, String> {
    let spans = flight
        .airborne
        .as_ref()
        .ok_or("the log doesn't say when the vehicle was in the air")?;
    long_enough(spans.clone())
}

/// Says why there is nothing to check on GNSS if the log is nowhere on the Earth.
fn on_the_earth(flight: &Flight) -> Result<(), String> {
    if flight.is_local {
        return Err("there is no GNSS in a local frame".to_owned());
    }
    Ok(())
}

/// When the vehicle was in the air, without the moments after a take-off and before a landing.
fn well_in_the_air(flight: &Flight) -> Result<Vec<Span>, String> {
    let shorter = in_the_air(flight)?.into_iter().map(|span| Span {
        start: span.start + EDGE,
        end: span.end - EDGE,
    });
    long_enough(shorter.filter(|span| span.duration() > 0.0).collect())
}

/// The `spans` if they are long enough together to say anything.
fn long_enough(spans: Vec<Span>) -> Result<Vec<Span>, String> {
    let total: f64 = spans.iter().map(Span::duration).sum();
    if total == 0.0 {
        return Err("the vehicle wasn't in the air".to_owned());
    }
    if total < SHORTEST_FLIGHT {
        return Err(format!("the vehicle was in the air for only {total:.0} s"));
    }
    Ok(spans)
}

/// The outcome with these `findings`, or that nothing is wrong with what was `checked`.
fn outcome(mut findings: Vec<Finding>, checked: String) -> Outcome {
    if findings.is_empty() {
        return Outcome::Clear { checked };
    }
    findings.sort_by_key(|finding| std::cmp::Reverse(finding.severity));
    Outcome::Found { findings }
}

/// The seconds from the start of the log to `time`.
fn since_start(flight: &Flight, time: f64) -> f64 {
    (time - flight.logged.start).max(0.0)
}

/// The time since the start of the log in minutes and seconds, such as `2:05`.
fn clock(flight: &Flight, time: f64) -> String {
    let seconds = libm::round(since_start(flight, time));
    format!("{:.0}:{:02.0}", libm::floor(seconds / 60.0), seconds % 60.0)
}

/// The `texts` as strings of their own.
fn owned(texts: &[&str]) -> Vec<String> {
    texts.iter().map(|text| (*text).to_owned()).collect()
}

/// What was measured, with its axis, such as `GNSS velocity east`.
fn name_of(innovations: &Innovations) -> String {
    format!("{} {}", innovations.measurement, innovations.axis)
        .trim_end()
        .to_owned()
}

/// `text` with a capital letter at its start.
pub(super) fn capitalized(text: &str) -> String {
    let mut letters = text.chars();
    letters
        .next()
        .map_or_else(String::new, |first| first.to_uppercase().chain(letters).collect())
}

/// `name` with `count`, such as `1 fix` or `3 fixes`.
fn counted(count: usize, one: &str, many: &str) -> String {
    format!("{count} {}", if count == 1 { one } else { many })
}

/// Pairs of what `x` and `y` were at the same time, which is each time of `y`. `x` counts only between two of its
/// numbers that are at most a second apart.
fn pairs(x: &Series, y: &Series) -> Vec<(f64, f64)> {
    y.points()
        .filter_map(|(time, number)| Some((x.at(time, 1.0)?, number)))
        .collect()
}

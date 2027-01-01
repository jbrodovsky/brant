//! Rule 5: resets and faults of the estimator, in words.

use crate::logs::{Event, EventKind, Flight, Span, State, is_within};

use super::{Verdict, clock, counted, in_the_air, outcome, owned, since_start};
use crate::doctor::diagnosis::{Finding, Severity};

/// How long after a take-off an estimator may still align its heading, in seconds.
const ALIGNING: f64 = 20.0;
/// The longest time without a source of velocity or position that does little harm, in seconds.
const HARMLESS: f64 = 2.0;

/// The states that can jump, with their names and units.
const STATES: [(State, &str, &str); 5] = [
    (State::HorizontalPosition, "horizontal position", "m"),
    (State::Height, "height", "m"),
    (State::HorizontalVelocity, "horizontal velocity", "m/s"),
    (State::VerticalVelocity, "vertical velocity", "m/s"),
    (State::Heading, "heading", "degrees"),
];

/// The smallest jump of a state that is worth a word, in its unit.
pub(super) const fn notable(state: State) -> f64 {
    match state {
        State::HorizontalPosition | State::Height | State::HorizontalVelocity | State::VerticalVelocity => 1.0,
        // 10 degrees.
        State::Heading => 0.175,
    }
}

/// Rule 5.
pub(super) fn check(flight: &Flight) -> Verdict {
    if !flight.has_events {
        return Err("the log has no status of the estimator".to_owned());
    }
    let flown = in_the_air(flight)?;
    // What lasts can have begun before the take-off.
    let is_in_the_air = |event: &&Event| {
        is_within(&flown, event.time)
            || flown
                .iter()
                .any(|span| (event.time..event.time + event.duration).contains(&span.start))
    };
    let mut events: Vec<&Event> = flight.events.iter().filter(is_in_the_air).collect();
    // Without GNSS, most vehicles run on the IMU alone. That says it all.
    if events.iter().any(|event| event.kind == EventKind::DeadReckoning) {
        events.retain(|event| event.kind != EventKind::WithoutGnss);
    }
    let mut findings: Vec<Finding> = STATES
        .iter()
        .filter_map(|state| jumps(flight, &events, &flown, state))
        .collect();
    findings.extend(others(flight, &events, &flown));
    Ok(outcome(
        findings,
        "The estimator made no notable jump in the air, and reported no fault.".to_owned(),
    ))
}

/// The finding on the jumps of one state.
fn jumps(
    flight: &Flight,
    events: &[&Event],
    flown: &[Span],
    (state, name, unit): &(State, &str, &str),
) -> Option<Finding> {
    let jumps: Vec<(f64, f64)> = events
        .iter()
        .filter_map(|event| match event.kind {
            EventKind::Reset { of, by } if of == *state && by >= notable(of) => Some((event.time, by)),
            _ => None,
        })
        .collect();
    let (time, largest) = jumps.iter().copied().max_by(|one, other| one.1.total_cmp(&other.1))?;
    let is_aligning = *state == State::Heading
        && jumps.iter().all(|(time, _)| {
            let is_soon_after = |span: &Span| (span.start..span.start + ALIGNING).contains(time);
            flown.iter().any(is_soon_after)
        });
    let times = notable(*state);
    let severity = match largest / times {
        _ if is_aligning && largest < 4.5 * times => Severity::Note,
        5.0.. if !is_aligning => Severity::Serious,
        _ => Severity::Warning,
    };
    let shown = if *state == State::Heading {
        largest.to_degrees()
    } else {
        largest
    };
    let first = "An estimator may align its heading after the take-off, when it is away from steel in the ground.";
    let causes = [
        "The estimator had drifted, and then took over a measurement that it had refused or lacked.",
        "It changed to another sensor, such as from the barometer to GNSS.",
        "Its heading was wrong, so its position ran away until it began anew.",
    ];
    Some(Finding {
        severity,
        title: format!("The {name} jumped in the air"),
        evidence: format!(
            "It jumped {}, by up to {shown:.1} {unit} at {}.",
            counted(jumps.len(), "time", "times"),
            clock(flight, time)
        ),
        causes: is_aligning
            .then_some(first)
            .into_iter()
            .chain(causes)
            .map(str::to_owned)
            .collect(),
        actions: owned(&[
            "See which measurements were refused or missing before the jump (rules 4 and 12).",
            "Check how the controllers took it. A jump of the position can make the vehicle dash to a place.",
        ]),
        chart: None,
        at_s: Some(since_start(flight, time)),
    })
}

/// The findings on everything but jumps. What says the same is one finding.
fn others(flight: &Flight, events: &[&Event], flown: &[Span]) -> Vec<Finding> {
    let mut texts: Vec<&str> = Vec::new();
    for event in events {
        let is_reset = matches!(event.kind, EventKind::Reset { .. });
        if !is_reset && !texts.contains(&event.text.as_str()) {
            texts.push(&event.text);
        }
    }
    texts
        .into_iter()
        .filter_map(|text| {
            let same: Vec<&Event> = events.iter().filter(|event| event.text == text).copied().collect();
            repeated(flight, &same, flown)
        })
        .collect()
}

/// The finding on events that all say the same.
fn repeated(flight: &Flight, events: &[&Event], flown: &[Span]) -> Option<Finding> {
    let first = events.first()?;
    let total: f64 = events.iter().map(|event| time_in(event, flown)).sum();
    let in_the_air: Vec<&Event> = events
        .iter()
        .filter(|event| is_within(flown, event.time))
        .copied()
        .collect();
    let longest = in_the_air.iter().map(|event| time_in(event, flown)).fold(0.0, f64::max);
    let began_on_the_ground = in_the_air.is_empty();
    let severity = match first.kind {
        EventKind::Reaction => Severity::Serious,
        EventKind::DeadReckoning | EventKind::WithoutGnss if began_on_the_ground => Severity::Note,
        EventKind::DeadReckoning if longest > HARMLESS => Severity::Serious,
        _ => Severity::Warning,
    };
    let lasted = if total > 0.0 {
        format!(", for {total:.1} s in all")
    } else {
        String::new()
    };
    let since = in_the_air.first().map_or_else(
        || "It was so before the take-off.".to_owned(),
        |event| {
            let at = clock(flight, event.time);
            if in_the_air.len() == events.len() {
                format!("The first time was at {at}.")
            } else {
                format!("It was so before a take-off, and the first time that it began in the air was at {at}.")
            }
        },
    );
    let (causes, actions) = explanation(first.kind, began_on_the_ground);
    Some(Finding {
        severity,
        title: first.text.clone(),
        evidence: format!("{} in the air{lasted}. {since}", counted(events.len(), "time", "times")),
        causes: owned(causes),
        actions: owned(actions),
        chart: None,
        at_s: in_the_air.first().map(|event| since_start(flight, event.time)),
    })
}

/// How long `event` lasted in the air, in seconds.
fn time_in(event: &Event, flown: &[Span]) -> f64 {
    let end = event.time + event.duration;
    flown
        .iter()
        .map(|span| (end.min(span.end) - event.time.max(span.start)).max(0.0))
        .sum()
}

/// The likely causes, and what to do.
const fn explanation(kind: EventKind, began_on_the_ground: bool) -> (&'static [&'static str], &'static [&'static str]) {
    match kind {
        EventKind::DeadReckoning | EventKind::WithoutGnss if began_on_the_ground => (
            &[
                "The vehicle has no GNSS receiver, or flew without a fix, as indoors.",
                "The receiver didn't pass the estimator's checks before the take-off.",
            ],
            &["If you meant to fly with GNSS, wait for a position before you take off."],
        ),
        EventKind::DeadReckoning | EventKind::WithoutGnss => (
            &[
                "The receiver lost its fix or sent nothing: see rule 12.",
                "The estimator refused what the receiver sent: see rule 4.",
            ],
            &[
                "Check the receiver, its cable, its antenna and what could have jammed it.",
                "Try in a simulator what your autopilot does when GNSS is lost.",
            ],
        ),
        EventKind::Handover => (
            &["One IMU or compass is worse than the others: it vibrates, clips or is badly calibrated."],
            &["Compare the sensors of the two estimators, and calibrate or replace the bad one."],
        ),
        EventKind::Reaction => (
            &["The estimator's errors passed the limit of the failsafe. The other findings say why."],
            &["Repair the cause before the next flight. Don't switch the failsafe off."],
        ),
        EventKind::Fault | EventKind::Reset { .. } => (
            &["The sensor or the estimate was bad at that time. The other findings can say why."],
            &["Look at the data of that sensor at that time."],
        ),
    }
}

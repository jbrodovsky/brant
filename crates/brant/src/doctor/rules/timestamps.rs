//! Rule 11: timestamps that go backwards, and samples that are missing.

use crate::logs::{Flight, Loss, Span, Stream, is_within};

use super::{Verdict, clock, counted, in_the_air, outcome, owned, since_start};
use crate::doctor::diagnosis::{Finding, Severity};
use crate::doctor::timing::{backwards, gaps, interval};

/// The longest time without IMU data that does no harm, in seconds.
const HARMLESS: f64 = 0.02;
/// The shortest time without IMU data that is serious, in seconds. Shorter ones are often only missing in the log.
const SERIOUS: f64 = 0.5;
/// The longest usual interval of a log that has all of the IMU's samples, in seconds.
const EVERY_SAMPLE: f64 = 0.012;

/// Rule 11.
pub(super) fn check(flight: &Flight) -> Verdict {
    if flight.streams.is_empty() {
        return Err("the log has no sensor data".to_owned());
    }
    let mut findings: Vec<Finding> = flight
        .streams
        .iter()
        .filter_map(|stream| going_backwards(flight, stream))
        .collect();
    let complete: Vec<&Stream> = flight
        .streams
        .iter()
        .filter(|stream| has_every_sample(stream))
        .collect();
    let flown = in_the_air(flight);
    if let Ok(flown) = &flown {
        findings.extend(complete.iter().filter_map(|stream| missing(flight, stream, flown)));
        findings.extend(logger_losses(flight, flown));
    }
    let gaps = match flown {
        Err(why) => format!("Gaps weren't checked, because {why}."),
        Ok(_) if complete.is_empty() => {
            "Gaps weren't checked, because the log doesn't keep every sample of the IMU.".to_owned()
        }
        Ok(_) => "No IMU data are missing in the air.".to_owned(),
    };
    Ok(outcome(findings, format!("No timestamp goes backwards. {gaps}")))
}

/// Whether `stream` has every sample of an IMU.
fn has_every_sample(stream: &Stream) -> bool {
    stream.is_imu && stream.is_complete && interval(stream).is_some_and(|usual| usual < EVERY_SAMPLE)
}

fn going_backwards(flight: &Flight, stream: &Stream) -> Option<Finding> {
    let steps: Vec<Span> = backwards(stream).collect();
    let first = steps.first()?;
    let largest = steps.iter().map(|step| step.start - step.end).reduce(f64::max)?;
    // The samples of two IMUs aren't taken at the same time.
    let is_change = largest < 0.9 * interval(stream)?;
    // In a damaged file, the time itself can be wrong.
    let is_damaged = flight.damage.skipped_bytes > 0;
    Some(Finding {
        severity: match (is_damaged || is_change, stream.is_imu) {
            (true, _) => Severity::Note,
            (false, false) => Severity::Warning,
            (false, true) => Severity::Serious,
        },
        title: format!("The timestamps of {} go backwards", stream.name),
        evidence: format!(
            "They do so {}, by up to {:.1} ms and first after {}.{}",
            counted(steps.len(), "time", "times"),
            largest * 1e3,
            clock(flight, first.start),
            if is_damaged {
                " The file is damaged, which can be the reason."
            } else {
                ""
            }
        ),
        causes: owned(&[
            "The autopilot changed to another IMU. By less than one sample, this does no harm.",
            "A driver stamps its data when they arrive, and they arrive out of order.",
            "Two drivers publish the same data.",
            "The file is damaged.",
        ]),
        actions: owned(&[
            "Check that each sensor has one driver only.",
            "Test the SD card, and copy the log again.",
        ]),
        chart: None,
        at_s: Some(since_start(flight, first.start)),
    })
}

/// The finding on gaps in the IMU's data in the air that aren't the logger's.
fn missing(flight: &Flight, stream: &Stream, flown: &[Span]) -> Option<Finding> {
    // A logger that stops between two flights leaves a gap from one into the other.
    let is_in_one_flight = |gap: &Span| {
        flown
            .iter()
            .any(|span| span.contains(gap.start) && span.contains(gap.end))
    };
    let gaps: Vec<Span> = gaps(stream)
        .into_iter()
        .filter(|gap| gap.duration() > HARMLESS && is_in_one_flight(gap))
        .filter(|gap| !is_loggers(flight, gap))
        .collect();
    let longest = gaps
        .iter()
        .max_by(|one, other| one.duration().total_cmp(&other.duration()))?;
    let is_damaged = flight.damage.skipped_bytes > 0;
    let severity = match longest.duration() {
        _ if is_damaged => Severity::Note,
        SERIOUS.. => Severity::Serious,
        _ => Severity::Warning,
    };
    Some(Finding {
        severity,
        title: format!("Data of the IMU are missing in {}", stream.name),
        evidence: format!(
            "In the air, there are {} of more than {:.0} ms. The longest is {:.0} ms, at {}.{}",
            counted(gaps.len(), "gap", "gaps"),
            HARMLESS * 1e3,
            longest.duration() * 1e3,
            clock(flight, longest.start),
            if is_damaged {
                " The file is damaged, which can be the reason."
            } else {
                ""
            }
        ),
        causes: owned(&[
            "The logger lost data without saying so, for example because the SD card is slow.",
            "The processor was too busy to read the sensor in time.",
            "The sensor failed for a moment.",
        ]),
        actions: owned(&[
            "Log less, or use a faster SD card, and see if the gaps stay.",
            "If they stay, look at the load of the processor, and switch off what you don't need.",
        ]),
        chart: None,
        at_s: Some(since_start(flight, longest.start)),
    })
}

/// Whether `gap` can come from the logger, which lost data at that time. They wait in a buffer before they are written,
/// so the times are rough.
pub(super) fn is_loggers(flight: &Flight, gap: &Span) -> bool {
    const ROUGHLY: f64 = 1.0;
    let overlaps = |loss: &Loss| gap.end > loss.time - loss.duration - ROUGHLY && gap.start < loss.time + ROUGHLY;
    flight.losses.iter().any(overlaps)
}

/// The finding that the logger lost data in the air.
fn logger_losses(flight: &Flight, flown: &[Span]) -> Option<Finding> {
    let losses: Vec<&Loss> = flight
        .losses
        .iter()
        .filter(|loss| is_within(flown, loss.time))
        .collect();
    let total: f64 = losses.iter().map(|loss| loss.duration).sum();
    let longest = losses.iter().map(|loss| loss.duration).reduce(f64::max)?;
    let severity = if longest > 1.0 {
        Severity::Warning
    } else {
        Severity::Note
    };
    Some(Finding {
        severity,
        title: "The logger lost data".to_owned(),
        evidence: format!(
            "In the air, it did so {}, for {total:.1} s in all and for up to {longest:.2} s. The flight itself had the \
             data, but the other rules don't see them.",
            counted(losses.len(), "time", "times")
        ),
        causes: owned(&[
            "The SD card is too slow or worn out.",
            "More is logged than the card can take.",
        ]),
        actions: owned(&["Use a fast SD card from a known maker, or log fewer topics."]),
        chart: None,
        at_s: None,
    })
}

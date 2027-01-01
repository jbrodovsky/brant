//! Rule 6: vibration, and accelerometers at the end of their range.

use crate::logs::{Autopilot, Flight, Series, Vibration};

use super::{Verdict, outcome, owned, well_in_the_air};
use crate::doctor::chart::Chart;
use crate::doctor::diagnosis::{Finding, Severity};
use crate::doctor::statistics::percentile;

/// From where on each autopilot's measure of vibration is raised, and from where on it is bad, in m/s².
struct Limits {
    raised: (f64, Severity),
    bad: (f64, Severity),
    /// Whose numbers these are.
    source: &'static str,
}

const fn limits(autopilot: Autopilot) -> Option<Limits> {
    match autopilot {
        Autopilot::Px4 => Some(Limits {
            // Flights that their pilots call good are often above both.
            raised: (4.905, Severity::Note),
            bad: (9.81, Severity::Warning),
            source: "PX4's Flight Review",
        }),
        Autopilot::ArduPilot => Some(Limits {
            raised: (30.0, Severity::Warning),
            bad: (60.0, Severity::Serious),
            source: "ArduPilot's guide",
        }),
        _ => None,
    }
}

/// Rule 6.
pub(super) fn check(flight: &Flight) -> Verdict {
    let flown = well_in_the_air(flight)?;
    if flight.vibrations.is_empty() && flight.computed_vibration.is_empty() {
        return Err("the log doesn't say how much the IMU vibrated".to_owned());
    }
    let levels = |vibration: &Vibration| vibration.level.during(&flown);
    let worst = flight
        .vibrations
        .iter()
        .filter_map(|vibration| Some((vibration, percentile(levels(vibration).numbers(), 95)?)))
        .max_by(|one, other| one.1.total_cmp(&other.1));
    let mut findings = Vec::new();
    let computed = percentile(flight.computed_vibration.during(&flown).numbers(), 95).map(|level| Shaking {
        name: "the IMU".to_owned(),
        numbers: &flight.computed_vibration,
        level,
        is_computed: true,
    });
    let worst = worst.map(|(vibration, level)| Shaking {
        name: format!("IMU {}", vibration.imu),
        numbers: &vibration.level,
        level,
        is_computed: false,
    });
    let checked = worst.or(computed).zip(limits(flight.autopilot)).map_or_else(
        || "The log doesn't say how much the IMU vibrated.".to_owned(),
        |(worst, limits)| {
            findings.extend(shaking(flight, &worst, &limits));
            format!(
                "For 95 % of the flight, the vibration was below {:.1} m/s². {} warns from {:.1} m/s² on.",
                worst.level, limits.source, limits.raised.0
            )
        },
    );
    findings.extend(flight.vibrations.iter().filter_map(|vibration| {
        // Between two flights, a hard landing can clip too.
        let clipped = flown
            .iter()
            .map(|span| clipped_in(&vibration.clipped.during(&[*span])))
            .sum();
        clipping(flight, vibration, clipped)
    }));
    Ok(outcome(
        findings,
        format!("{checked} No accelerometer reached the end of its range in the air."),
    ))
}

/// The vibration of the IMU that shook the most.
struct Shaking<'a> {
    /// What to call the IMU.
    name: String,
    numbers: &'a Series,
    /// It was below this for 95 % of the time in the air, in m/s².
    level: f64,
    /// Whether it isn't the autopilot's own number.
    is_computed: bool,
}

fn shaking(flight: &Flight, worst: &Shaking<'_>, limits: &Limits) -> Option<Finding> {
    let level = worst.level;
    let severity = match level {
        _ if level > limits.bad.0 => limits.bad.1,
        _ if level > limits.raised.0 => limits.raised.1,
        _ => return None,
    };
    let chart = Chart::over_time(
        "Vibration",
        "vibration (m/s²)",
        flight.logged.start,
        &[(&worst.name, worst.numbers)],
    )
    .with_limit(limits.raised.0, "raised")
    .with_limit(limits.bad.0, "bad");
    Some(Finding {
        severity,
        title: "The IMU vibrates too much".to_owned(),
        evidence: format!(
            "For 5 % of the time in the air, the vibration of {} was above {level:.1} m/s². {} warns from {:.1} on, \
             and calls {:.1} bad.{}",
            worst.name,
            limits.source,
            limits.raised.0,
            limits.bad.0,
            if worst.is_computed {
                " This release doesn't log it, so it is computed from the accelerometer."
            } else {
                ""
            }
        ),
        causes: owned(&[
            "Propellers or motors are out of balance or damaged.",
            "The autopilot is mounted too hard, or too soft, or a cable pulls on it.",
            "A loose part or an arm of the frame resonates.",
        ]),
        actions: owned(&[
            "Balance or change the propellers, and look for loose screws and worn bearings.",
            "Mount the autopilot on foam or dampers, with some slack in the cables.",
            "Fly again and compare this number.",
        ]),
        chart: Some(chart),
        at_s: None,
    })
}

/// How many samples were clipped from the start to the end of `counted`, which counts up.
fn clipped_in(counted: &Series) -> f64 {
    match counted.numbers() {
        [first, .., last] => last - first,
        _ => 0.0,
    }
}

fn clipping(flight: &Flight, vibration: &Vibration, clipped: f64) -> Option<Finding> {
    let severity = match clipped {
        100.0.. => Severity::Serious,
        1.0.. => Severity::Warning,
        _ => return None,
    };
    let imu = vibration.imu;
    Some(Finding {
        severity,
        title: format!("Accelerometer {imu} reached the end of its range"),
        evidence: format!(
            "It did so for {clipped:.0} samples in the air, not counting the take-off and the landing. The estimator \
             gets a wrong acceleration then, and its height and velocity drift."
        ),
        causes: owned(&[
            "Strong vibration, often at a frequency that the average doesn't show.",
            "Something hit the vehicle, or a part near the IMU is loose.",
        ]),
        actions: owned(&[
            "Treat it like vibration: balance the propellers and mount the autopilot more softly.",
            "If there is a parameter for the range of the accelerometer, choose a larger one.",
        ]),
        chart: Some(Chart::over_time(
            "Samples at the end of the range, since the start",
            "samples",
            flight.logged.start,
            &[(&format!("IMU {imu}"), &vibration.clipped)],
        )),
        at_s: None,
    })
}

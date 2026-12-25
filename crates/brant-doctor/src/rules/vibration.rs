//! Rule 6: vibration, and accelerometers at the end of their range.

use brant_logs::{Autopilot, Flight, Series, Vibration};

use super::{Verdict, outcome, owned, well_in_the_air};
use crate::chart::Chart;
use crate::diagnosis::{Finding, Severity};
use crate::statistics::percentile;

/// From where on each autopilot's measure of vibration is a warning, and from where on it is serious, in m/s².
struct Limits {
    warning: f64,
    serious: f64,
    /// Whose numbers these are.
    source: &'static str,
}

const fn limits(autopilot: Autopilot) -> Option<Limits> {
    match autopilot {
        Autopilot::Px4 => Some(Limits {
            warning: 4.905,
            serious: 9.81,
            source: "PX4's Flight Review",
        }),
        Autopilot::ArduPilot => Some(Limits {
            warning: 30.0,
            serious: 60.0,
            source: "ArduPilot's guide",
        }),
        _ => None,
    }
}

/// Rule 6.
pub(super) fn check(flight: &Flight) -> Verdict {
    let flown = well_in_the_air(flight)?;
    if flight.vibrations.is_empty() {
        return Err("the log doesn't say how much the IMU vibrated".to_owned());
    }
    let levels = |vibration: &Vibration| vibration.level.during(&flown);
    let worst = flight
        .vibrations
        .iter()
        .filter_map(|vibration| Some((vibration, percentile(levels(vibration).numbers(), 95)?)))
        .max_by(|one, other| one.1.total_cmp(&other.1));
    let mut findings = Vec::new();
    let checked = worst.zip(limits(flight.autopilot)).map_or_else(
        || "This release logs vibration in a unit that nobody has limits for.".to_owned(),
        |((vibration, level), limits)| {
            findings.extend(shaking(flight, vibration, level, &limits));
            format!(
                "For 95 % of the flight, the vibration was below {level:.1} m/s². {} warns from {:.1} m/s² on.",
                limits.source, limits.warning
            )
        },
    );
    findings.extend(flight.vibrations.iter().filter_map(|vibration| {
        let clipped = clipped_in(&vibration.clipped.during(&flown));
        clipping(flight, vibration, clipped)
    }));
    Ok(outcome(
        findings,
        format!("{checked} No accelerometer reached the end of its range in the air."),
    ))
}

fn shaking(flight: &Flight, vibration: &Vibration, level: f64, limits: &Limits) -> Option<Finding> {
    let severity = match level {
        _ if level > limits.serious => Severity::Serious,
        _ if level > limits.warning => Severity::Warning,
        _ => return None,
    };
    let chart = Chart::over_time(
        "Vibration",
        "vibration (m/s²)",
        flight.logged.start,
        &[(&format!("IMU {}", vibration.imu), &vibration.level)],
    )
    .with_limit(limits.warning, "warning")
    .with_limit(limits.serious, "serious");
    Some(Finding {
        severity,
        title: "The IMU vibrates too much".to_owned(),
        evidence: format!(
            "For 5 % of the time in the air, the vibration of IMU {} was above {level:.1} m/s². {} warns from {:.1} on, \
             and calls {:.1} bad.",
            vibration.imu, limits.source, limits.warning, limits.serious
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
    })
}

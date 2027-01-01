//! Rule 10: how late the fixes of the GNSS receiver are, against what the autopilot takes them to be.
//!
//! The velocity that the estimator makes of the IMU has hardly any delay. The velocity of the receiver is moved back in
//! time until the two match best.

use crate::logs::{Flight, GnssFix, Series, SetDelay, Span, is_within};

use super::{Verdict, on_the_earth, outcome, owned, well_in_the_air};
use crate::doctor::chart::{Chart, Marks};
use crate::doctor::diagnosis::{Finding, Severity};
use crate::doctor::statistics::deviation;

/// The delays that are tried, in hundredths of a second.
const TRIED: std::ops::RangeInclusive<i32> = -10..=60;
/// How far apart they are, in seconds.
const STEP: f64 = 0.01;
/// How far on both sides of the best delay the parabola is measured, in seconds.
const WIDTH: f64 = 0.05;
/// The fewest fixes that say anything.
const ENOUGH: usize = 40;
/// The largest uncertainty of the delay with which a rule can work, in seconds.
const SURE: f64 = 0.02;
/// From this difference on, the delay that is set is wrong, in seconds.
const WRONG: f64 = 0.06;

/// Rule 10.
pub(super) fn check(flight: &Flight) -> Verdict {
    on_the_earth(flight)?;
    let flown = well_in_the_air(flight)?;
    let fixes: Vec<(f64, [f64; 2])> = flight
        .gnss
        .first()
        .ok_or("the log has no GNSS fixes")?
        .iter()
        .filter(|fix| fix.is_3d && is_within(&flown, fix.time))
        .filter_map(|fix: &GnssFix| fix.velocity.map(|[north, east, _]| (fix.time, [north, east])))
        .collect();
    if flight.velocity.iter().any(Series::is_empty) {
        return Err("the log doesn't have the estimator's velocity".to_owned());
    }
    if fixes.len() < ENOUGH {
        return Err("the log has too few fixes with a velocity in the air".to_owned());
    }
    let measured = measure(flight, &fixes)?;
    let set = flight.gnss_delay.as_ref().ok_or_else(|| {
        format!(
            "the log doesn't say which delay the autopilot uses. The fixes look {:.0} ms late",
            measured.delay * 1e3
        )
    })?;
    let difference = measured.delay - set.delay;
    let checked = format!(
        "The fixes look {:.0} ms late, and {} is set to {:.0} ms.",
        measured.delay * 1e3,
        set.parameter,
        set.delay * 1e3
    );
    let is_wrong = difference.abs() > WRONG.max(3.0 * measured.uncertainty);
    let findings = if is_wrong {
        vec![finding(&measured, set)]
    } else {
        Vec::new()
    };
    Ok(outcome(findings, checked))
}

/// The delay of the fixes as the log shows it.
struct Measured {
    /// The delay, in seconds.
    delay: f64,
    /// Its standard deviation, in seconds.
    uncertainty: f64,
    /// How far the velocities are apart for each delay that was tried.
    apart: Vec<(f64, f64)>,
}

/// Finds the delay with which the velocities of the `fixes` match those of the estimator best.
fn measure(flight: &Flight, fixes: &[(f64, [f64; 2])]) -> Result<Measured, String> {
    let apart: Vec<(f64, f64)> = TRIED
        .map(|step| f64::from(step) * STEP)
        .filter_map(|delay| Some((delay, distance(flight, fixes, delay)?)))
        .collect();
    let (rough, _) = apart
        .iter()
        .copied()
        .min_by(|one, other| one.1.total_cmp(&other.1))
        .ok_or("the times of the fixes don't match those of the estimator")?;
    // Around the best delay, the square of the distance is a parabola.
    let square = |delay: f64| Some(distance(flight, fixes, delay)?.powi(2));
    let neighbours = [rough - WIDTH, rough, rough + WIDTH].map(square);
    let [Some(before), Some(here), Some(after)] = neighbours else {
        return Err("the times of the fixes don't match those of the estimator".to_owned());
    };
    let curvature = (before - 2.0 * here + after) / (WIDTH * WIDTH);
    let vague = "the vehicle accelerated too little to tell the delay of the fixes";
    if curvature <= 0.0 {
        return Err(vague.to_owned());
    }
    // The errors of neighbouring fixes are alike, so they say as much as a tenth as many.
    let independent = 2.0 * fixes.len() as f64 / 10.0;
    let uncertainty = libm::sqrt(2.0 * here / (curvature * independent));
    if uncertainty > SURE {
        return Err(vague.to_owned());
    }
    let delay = rough - (after - before) / (2.0 * WIDTH * curvature);
    Ok(Measured {
        delay,
        uncertainty,
        apart,
    })
}

/// How far the velocities of the `fixes` are from those that the estimator had `delay` seconds earlier, in m/s. A
/// difference that stays the same doesn't count.
fn distance(flight: &Flight, fixes: &[(f64, [f64; 2])], delay: f64) -> Option<f64> {
    let [north, east, _] = &flight.velocity;
    let mut differences = (Vec::new(), Vec::new());
    for (time, [fix_north, fix_east]) in fixes {
        let then = time - delay;
        if let Some((north, east)) = north.at(then, 0.5).zip(east.at(then, 0.5)) {
            differences.0.push(fix_north - north);
            differences.1.push(fix_east - east);
        }
    }
    if differences.0.len() < ENOUGH {
        return None;
    }
    Some(libm::hypot(deviation(&differences.0)?, deviation(&differences.1)?))
}

fn finding(measured: &Measured, set: &SetDelay) -> Finding {
    let difference = measured.delay - set.delay;
    let severity = if difference.abs() > 2.0 * WRONG {
        Severity::Serious
    } else {
        Severity::Warning
    };
    let direction = if difference > 0.0 { "later" } else { "earlier" };
    let mut chart = Chart {
        title: "How badly the velocities of GNSS and of the estimator match, for each delay".to_owned(),
        x_label: "delay of the fixes (s)".to_owned(),
        y_label: "difference (m/s)".to_owned(),
        marks: Marks::Lines(vec![(String::new(), measured.apart.clone())]),
        limits: Vec::new(),
        spans: Vec::new(),
    };
    chart.spans.push(Span {
        start: measured.delay.min(set.delay),
        end: measured.delay.max(set.delay),
    });
    Finding {
        severity,
        title: "The delay that is set for the GNSS receiver doesn't fit".to_owned(),
        evidence: format!(
            "The fixes look {:.0} ms late, but {} is set to {:.0} ms. So they are {:.0} ms {direction} than the \
             estimator believes. At 10 m/s, that is {:.1} m.",
            measured.delay * 1e3,
            set.parameter,
            set.delay * 1e3,
            difference.abs() * 1e3,
            10.0 * difference.abs()
        ),
        causes: owned(&[
            "The parameter still has its default, but this receiver has another delay.",
            "The receiver sends too much for its serial line, so that messages wait.",
        ]),
        actions: vec![
            format!(
                "Set {} to about {:.0} ms, and fly again.",
                set.parameter,
                measured.delay * 1e3
            ),
            "If the delay is above 250 ms, raise the baud rate or switch messages off that nothing uses.".to_owned(),
        ],
        chart: Some(chart),
        at_s: None,
    }
}

//! Rule 9: a barometer that measures the air of the propellers.

use crate::logs::{Flight, Measurement, Series};

use super::magnetometer::{Load, load, scatter};
use super::{Verdict, in_the_air, outcome, owned, pairs, well_in_the_air};
use crate::doctor::chart::Chart;
use crate::doctor::diagnosis::{Finding, Severity};
use crate::doctor::statistics::{fit, mean};

/// The smallest correlation that counts.
const CORRELATED: f64 = 0.6;
/// Below this height above the start, the ground is near, in m.
const NEAR: f64 = 2.0;
/// Above this height, it is far away, in m.
const FAR: f64 = 5.0;

/// Rule 9.
pub(super) fn check(flight: &Flight) -> Verdict {
    let errors = flight
        .innovations
        .iter()
        .find(|innovations| innovations.measurement == Measurement::BaroHeight && !innovations.raw.is_empty())
        .map(|innovations| &innovations.raw)
        .ok_or("the log doesn't have how far the barometer was from the estimated height")?;
    let near_ground = near_ground(flight, errors)?;
    match (with_load(flight, errors), near_ground) {
        (Err(why), None) => Err(why),
        // What was found counts, whatever else could not be checked.
        (Err(_), Some(near_ground)) => Ok(outcome(vec![near_ground], String::new())),
        (Ok((load, follows_load)), near_ground) => Ok(outcome(
            follows_load.into_iter().chain(near_ground).collect(),
            format!("The barometer's innovations don't follow the {load}, and are no different near the ground."),
        )),
    }
}

/// What stands for the load of the motors, and the finding that the barometer follows it, if it does.
fn with_load(flight: &Flight, errors: &Series) -> Result<(&'static str, Option<Finding>), String> {
    let flown = well_in_the_air(flight)?;
    let load = load(flight, &flown)?;
    let pairs = pairs(load.series, &errors.during(&flown));
    if pairs.len() < 40 {
        return Err("the barometer has too few innovations in the air".to_owned());
    }
    Ok((load.name, follows_load(&load, pairs)))
}

fn follows_load(load: &Load<'_>, points: Vec<(f64, f64)>) -> Option<Finding> {
    let line = fit(&points)?;
    let change = line.slope * load.range;
    let severity = match change.abs() {
        _ if line.correlation.abs() < CORRELATED => return None,
        3.0.. => Severity::Serious,
        1.0.. => Severity::Warning,
        _ => return None,
    };
    Some(Finding {
        severity,
        title: format!("The barometer follows the {}", load.name),
        evidence: format!(
            "Over the range of the {} in the air, its innovations change by {change:+.1} m, with a correlation of \
             {:.2}. The true error is larger, because the estimator follows the barometer in part.",
            load.name, line.correlation
        ),
        causes: owned(&[
            "The propellers' air flows over the barometer or into its case.",
            "On a wing, the current follows the airspeed, and the airspeed changes the pressure in the fuselage.",
            "The case is closed too tightly or has holes on one side only, so its pressure changes with the wind.",
        ]),
        actions: owned(&[
            "Cover the barometer with open foam, and shield it from the propellers' air.",
            "If the autopilot has a compensation of the barometer for thrust, set it with this slope.",
        ]),
        chart: Some(scatter(
            "Innovation of the barometer's height",
            "innovation (m)",
            load,
            points,
            line,
        )),
        at_s: None,
    })
}

/// The finding that the barometer is wrong near the ground, if it is.
fn near_ground(flight: &Flight, errors: &Series) -> Result<Option<Finding>, String> {
    let flown = in_the_air(flight)?;
    let (mut near, mut far) = (Vec::new(), Vec::new());
    for (time, error) in errors.during(&flown).points() {
        match flight.height.at(time, 1.0) {
            Some(height) if height < NEAR => near.push(error),
            Some(height) if height > FAR => far.push(error),
            _ => {}
        }
    }
    let Some((near_mean, far_mean)) = mean(&near)
        .zip(mean(&far))
        .filter(|_| near.len() >= 5 && far.len() >= 20)
    else {
        return Ok(None);
    };
    let change = near_mean - far_mean;
    if change.abs() < 1.0 {
        return Ok(None);
    }
    Ok(Some(Finding {
        severity: Severity::Warning,
        title: "The barometer is wrong near the ground".to_owned(),
        evidence: format!(
            "Below {NEAR:.0} m, its innovations are {change:+.1} m different from those above {FAR:.0} m. Heights are \
             above the place of the start."
        ),
        causes: owned(&[
            "Near the ground, the propellers' air is held back, and its pressure rises around the vehicle.",
        ]),
        actions: owned(&[
            "Use a range finder for the height near the ground.",
            "If the autopilot has a parameter for the ground effect, set it.",
        ]),
        chart: Some(Chart::over_time(
            "Innovation of the barometer's height, and the height",
            "m",
            flight.logged.start,
            &[("innovation", errors), ("height above the start", &flight.height)],
        )),
        at_s: None,
    }))
}

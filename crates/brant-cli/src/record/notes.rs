//! What somebody who watches a recording gets to read.

use strapdown::uom::si::angle::degree;
use strapdown::uom::si::length::meter;
use strapdown::{Geodetic, Micros, NavSolution};

use super::devices::{Devices, Line, Sensor};
use super::navigator::Navigator;

/// The time from one line on the navigation to the next.
const INTERVAL: Micros = Micros(5_000_000);

/// A device gets so long before it counts as missing.
const PATIENCE: Micros = Micros(2_000_000);

/// Remembers what was said last, so that nothing is said twice.
#[derive(Debug, Default)]
pub(super) struct Notes {
    receiver_problem: Option<String>,
    imu_problem: Option<String>,
    mocap_problem: Option<String>,
    is_running: bool,
    told_at: Micros,
}

impl Notes {
    /// The lines that are due `now`.
    pub(super) fn lines<L: Line, S: Sensor>(
        &mut self,
        now: Micros,
        devices: &Devices<L, S>,
        navigator: &mut Navigator,
    ) -> Vec<String> {
        let mut lines = Vec::new();
        if now > PATIENCE {
            let problem = devices.receiver_problem(now);
            lines.extend(changed("GNSS receiver", &mut self.receiver_problem, problem));
            lines.extend(changed("IMU", &mut self.imu_problem, devices.imu_problem(now)));
            lines.extend(changed(
                "OptiTrack",
                &mut self.mocap_problem,
                devices.mocap_problem(now),
            ));
        }
        if let Some(failure) = navigator.take_failure() {
            lines.push(format!(
                "The estimator stopped: {failure}. It starts again once the vehicle stands, or speeds up and turns."
            ));
        }
        let state = navigator.solution();
        let has_changed = state.is_ok() != self.is_running;
        self.is_running = state.is_ok();
        let is_due = now.since(self.told_at).is_some_and(|passed| passed >= INTERVAL);
        if has_changed || is_due {
            self.told_at = now;
            lines.push(match state {
                Ok(solution) if now.since(solution.time).is_some_and(|age| age > PATIENCE) => {
                    format!("No position without the IMU since {:.1} s", solution.time.as_seconds())
                }
                Ok(solution) if has_changed => format!("Navigating. {}", described(&solution)),
                Ok(solution) => described(&solution),
                Err(missing) => {
                    let missing = missing.map_or_else(String::new, |missing| missing.to_string());
                    format!("Not navigating yet: {missing}")
                }
            });
        }
        lines
            .iter()
            .map(|line| format!("{:>7.1} s  {line}", now.as_seconds()))
            .collect()
    }
}

/// A line if the problem of a device isn't the one from before.
fn changed(device: &str, before: &mut Option<String>, problem: Option<String>) -> Option<String> {
    if *before == problem {
        return None;
    }
    let line = problem.as_ref().map_or_else(
        || format!("{device}: it works again"),
        |problem| format!("{device}: {problem}"),
    );
    *before = problem;
    Some(line)
}

/// Where the vehicle is, how fast, and where it points.
fn described(solution: &NavSolution) -> String {
    let Ok(place) = Geodetic::from_ecef(&solution.position) else {
        return "it is nowhere on the Earth".to_owned();
    };
    let to_ned = place.ned_to_ecef().inverse();
    let speed = (to_ned * solution.velocity).si().xy().norm();
    let heading = (to_ned * solution.attitude).roll_pitch_heading().heading;
    let heading_sigma = solution.attitude_covariance.si().m33.sqrt().to_degrees();
    let [north, east, _] = solution.position_covariance.standard_deviations::<meter>();
    let heading = if heading_sigma > UNKNOWN_HEADING {
        "heading not known yet".to_owned()
    } else {
        let heading = heading.get::<degree>().rem_euclid(360.0);
        format!("heading {heading:.0} deg (+-{heading_sigma:.0})")
    };
    format!(
        "{:.6}, {:.6}, {:.1} m (+-{:.1} m), {speed:.1} m/s, {heading}",
        place.latitude().get::<degree>(),
        place.longitude().get::<degree>(),
        place.height().get::<meter>(),
        north.hypot(east),
    )
}

/// With a larger deviation, in degrees, a heading says nothing.
const UNKNOWN_HEADING: f64 = 30.0;

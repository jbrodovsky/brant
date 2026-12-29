//! How far an armed vehicle can trust its navigation, also if that goes by its motion alone.

use strapdown::{
    Doubt, HealthLimits, MeasurementKind, MeasurementReport, Micros, NavError, NavHealth, NavQuantity, NavSolution,
    Outcome,
};

use crate::outside::LONGEST_SILENCE;
use crate::{Aid, OutsideAids, OutsideTrouble};

/// A [`NavHealth`] that knows when the age of the last measurement says something.
///
/// A vehicle that goes by its motion from an assigned pose may never hear a source, or only when it passes a tag. While it hears
/// none, no measurement can be missing, and only the uncertainty that the navigation states counts. While it hears one, the
/// solution should agree with it. If nothing of that is used for too long, one of the two is wrong.
#[derive(Debug, Clone)]
pub(crate) struct HealthWatch {
    health: NavHealth,
    /// The same without a limit on the age of the last measurement. `None` for a vehicle that always needs measurements.
    by_motion: Option<NavHealth>,
    hears_positions: bool,
    /// When the last heading from outside was measured.
    heading_at: Option<Micros>,
}

impl HealthWatch {
    /// Judges an estimator that starts with `solution`. With `goes_by_motion`, the times of the `limits` only count while a source
    /// is heard.
    ///
    /// # Errors
    ///
    /// Those of [`NavHealth::new`].
    pub(crate) fn new(limits: HealthLimits, solution: &NavSolution, goes_by_motion: bool) -> Result<Self, NavError> {
        let without_age = HealthLimits {
            silence: Micros(u64::MAX),
            attitude_silence: Micros(u64::MAX),
            ..limits
        };
        let by_motion = goes_by_motion.then(|| NavHealth::new(without_age, solution));
        Ok(Self {
            health: NavHealth::new(limits, solution)?,
            by_motion: by_motion.transpose()?,
            hears_positions: false,
            heading_at: None,
        })
    }

    /// Takes in what became of a measurement.
    pub(crate) fn add_report(&mut self, report: &MeasurementReport) {
        self.health.add_report(report);
        if let Some(by_motion) = &mut self.by_motion {
            by_motion.add_report(report);
        }
        if matches!(report.kind, MeasurementKind::Heading(_)) && report.outcome != Outcome::Unused {
            self.heading_at = self.heading_at.max(Some(report.measured_at));
        }
    }

    /// Takes in a solution, and which sources are heard at that time.
    pub(crate) fn add_solution(&mut self, solution: &NavSolution, outside: &OutsideAids) {
        self.health.add_solution(solution);
        if let Some(by_motion) = &mut self.by_motion {
            by_motion.add_solution(solution);
        }
        self.hears_positions = outside.iter().any(|entry| {
            let is_off = matches!(entry.trouble, Some(OutsideTrouble::Silent | OutsideTrouble::LeftOut));
            entry.aid == Aid::Position && !is_off
        });
    }

    /// Whether `quantity` can be trusted `now`.
    ///
    /// # Errors
    ///
    /// Returns the [`Doubt`] if it can't.
    pub(crate) fn check(&self, quantity: NavQuantity, now: Micros) -> Result<(), Doubt> {
        let is_heard = self.hears(quantity, now);
        let health = self.by_motion.as_ref().filter(|_| !is_heard).unwrap_or(&self.health);
        health.check(quantity, now)
    }

    /// Whether a source is heard that shows `quantity`. Positions show all but the heading.
    fn hears(&self, quantity: NavQuantity, now: Micros) -> bool {
        if quantity != NavQuantity::Heading {
            return self.hears_positions;
        }
        let is_recent = |heard| now.since(heard).is_none_or(|age| age <= LONGEST_SILENCE);
        self.heading_at.is_some_and(is_recent)
    }
}

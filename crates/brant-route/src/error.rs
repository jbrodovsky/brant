//! What can go wrong on the way.

use brant_map::MapError;
use strapdown::NavError;

/// Why a robot can't be brought to a goal.
#[derive(Debug, thiserror::Error)]
pub enum RouteError {
    /// The goal is in or too close to an obstacle, or not on the map.
    #[error("the robot doesn't fit where the goal is")]
    GoalTaken,
    /// The map can't be used.
    #[error(transparent)]
    Map(#[from] MapError),
    /// A number can't be used.
    #[error(transparent)]
    Number(#[from] NavError),
}

/// Checks that a number is finite and more than zero.
pub(crate) const fn check_positive(number: f64, what: &'static str) -> Result<(), NavError> {
    if !number.is_finite() {
        return Err(NavError::NonFinite { what });
    }
    if number <= 0.0 {
        return Err(NavError::Invalid { what });
    }
    Ok(())
}

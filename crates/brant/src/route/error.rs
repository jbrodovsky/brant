//! What can go wrong on the way.

use crate::map::MapError;
use strapdown::NavError;

/// Why a robot can't be brought to a goal.
#[derive(Debug, thiserror::Error)]
pub enum RouteError {
    /// The goal is in or too close to an obstacle, or not on the map.
    #[error("the robot doesn't fit where the goal is")]
    GoalTaken,
    /// The robot is in an obstacle by the map, or not on the map.
    #[error("the robot can't be where it starts")]
    StartTaken,
    /// No path leads to the goal.
    #[error("no way leads to the goal")]
    NoWay,
    /// No path was found in the time for it.
    #[error("found no way to the goal in time")]
    TooHard,
    /// The map can't be used.
    #[error(transparent)]
    Map(#[from] MapError),
    /// A number can't be used.
    #[error(transparent)]
    Number(#[from] NavError),
}

/// Checks that a number is finite and more than zero.
pub(super) const fn check_positive(number: f64, what: &'static str) -> Result<(), NavError> {
    if !number.is_finite() {
        return Err(NavError::NonFinite { what });
    }
    if number <= 0.0 {
        return Err(NavError::Invalid { what });
    }
    Ok(())
}

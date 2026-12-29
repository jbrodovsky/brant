//! How low and how high a vehicle may fly.

use core::fmt;

use strapdown::uom::si::f64::Length;

/// The lowest and the highest height that a vehicle may fly at. Either can be missing. Without both, it may fly at any.
///
/// Give them to [`Fences::with_height_limits`](crate::Fences::with_height_limits), which says what they are measured from.
///
/// **The limits themselves are forbidden**, and they have no margin: a vehicle is above its ceiling as soon as its navigation says
/// so. So put the ceiling as far below the real one as the vehicle may be off its height, and the floor as far above.
///
/// **The floor doesn't hold on the way up and down.** A vehicle takes off, climbs back, returns and lands through it. A robot on
/// wheels or a boat has no height of its own, so neither limit means anything to it.
///
/// # Examples
///
/// ```
/// use brant_flight::strapdown::uom::si::f64::Length;
/// use brant_flight::strapdown::uom::si::length::meter;
/// use brant_flight::HeightLimits;
///
/// let heights = HeightLimits::new(None, Some(Length::new::<meter>(120.0)))?;
/// assert_eq!(heights.floor(), None);
/// # Ok::<(), brant_flight::HeightLimitsError>(())
/// ```
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct HeightLimits {
    floor: Option<Length>,
    ceiling: Option<Length>,
}

impl HeightLimits {
    /// A vehicle that has to stay above `floor` and below `ceiling`.
    ///
    /// # Errors
    ///
    /// Returns a [`HeightLimitsError`] if a limit isn't finite, or if there is nothing between them.
    pub fn new(floor: Option<Length>, ceiling: Option<Length>) -> Result<Self, HeightLimitsError> {
        if [floor, ceiling].iter().flatten().any(|limit| !limit.is_finite()) {
            return Err(HeightLimitsError::NotFinite);
        }
        let has_no_room = floor.zip(ceiling).is_some_and(|(floor, ceiling)| floor >= ceiling);
        if has_no_room {
            return Err(HeightLimitsError::NoRoom);
        }
        Ok(Self { floor, ceiling })
    }

    /// The height that it has to stay above.
    pub const fn floor(&self) -> Option<Length> {
        self.floor
    }

    /// The height that it has to stay below.
    pub const fn ceiling(&self) -> Option<Length> {
        self.ceiling
    }

    /// The same limits, measured from a zero that is lower by `shift`. If that isn't a number, they forbid every height.
    pub(crate) fn raised_by(self, shift: Length) -> Self {
        Self {
            floor: self.floor.map(|floor| floor + shift),
            ceiling: self.ceiling.map(|ceiling| ceiling + shift),
        }
    }

    /// Whether `height` isn't above the floor. One that isn't a number never is.
    pub(crate) fn is_too_low(&self, height: Length) -> bool {
        self.floor
            .is_some_and(|floor| height.is_nan() || floor.is_nan() || height <= floor)
    }

    /// Whether `height` isn't below the ceiling. One that isn't a number never is.
    pub(crate) fn is_too_high(&self, height: Length) -> bool {
        self.ceiling
            .is_some_and(|ceiling| height.is_nan() || ceiling.is_nan() || height >= ceiling)
    }
}

/// Why two heights can't be [`HeightLimits`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HeightLimitsError {
    /// One of them is a NaN or an infinity.
    NotFinite,
    /// The floor isn't below the ceiling.
    NoRoom,
}

impl fmt::Display for HeightLimitsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotFinite => write!(f, "a limit isn't a finite height"),
            Self::NoRoom => write!(f, "the floor isn't below the ceiling"),
        }
    }
}

impl core::error::Error for HeightLimitsError {}

#[cfg(test)]
mod tests {
    use super::{HeightLimits, HeightLimitsError};
    use crate::testing::meters;
    use std::string::ToString;

    fn between(floor: Option<f64>, ceiling: Option<f64>) -> Result<HeightLimits, HeightLimitsError> {
        HeightLimits::new(floor.map(meters), ceiling.map(meters))
    }

    #[test]
    fn the_limits_themselves_are_forbidden() {
        let heights = between(Some(10.0), Some(120.0)).unwrap();
        for (height, is_too_low, is_too_high) in [
            (9.0, true, false),
            (10.0, true, false),
            (10.1, false, false),
            (119.9, false, false),
            (120.0, false, true),
            (f64::INFINITY, false, true),
            (f64::NAN, true, true),
        ] {
            assert_eq!(heights.is_too_low(meters(height)), is_too_low, "{height}");
            assert_eq!(heights.is_too_high(meters(height)), is_too_high, "{height}");
        }
    }

    #[test]
    fn a_limit_that_is_missing_forbids_nothing() {
        let any = between(None, None).unwrap();
        assert_eq!(any, HeightLimits::default());
        for height in [-1e6, 0.0, 1e6, f64::NAN] {
            assert!(!any.is_too_low(meters(height)) && !any.is_too_high(meters(height)));
        }
    }

    #[test]
    fn from_a_zero_that_nobody_knows_every_height_is_forbidden() {
        let heights = between(Some(10.0), Some(120.0)).unwrap();
        assert_eq!(
            heights.raised_by(meters(5.0)),
            between(Some(15.0), Some(125.0)).unwrap()
        );
        let nowhere = heights.raised_by(meters(f64::NAN));
        assert!(nowhere.is_too_low(meters(50.0)) && nowhere.is_too_high(meters(50.0)));
    }

    #[test]
    fn a_floor_has_to_be_below_the_ceiling() {
        for (floor, ceiling, error, words) in [
            (
                Some(f64::NAN),
                None,
                HeightLimitsError::NotFinite,
                "a limit isn't a finite height",
            ),
            (
                None,
                Some(f64::INFINITY),
                HeightLimitsError::NotFinite,
                "a limit isn't a finite height",
            ),
            (
                Some(5.0),
                Some(5.0),
                HeightLimitsError::NoRoom,
                "the floor isn't below the ceiling",
            ),
        ] {
            assert_eq!(between(floor, ceiling), Err(error));
            assert_eq!(error.to_string(), words);
        }
    }
}

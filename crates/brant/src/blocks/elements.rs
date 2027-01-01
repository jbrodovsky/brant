//! The elementary blocks: sums, gains, limits, switches, delays and integrators.
//!
//! | Block | Its output | In Simulink |
//! |---|---|---|
//! | [`Sum`], [`Difference`] | `left + right`, `plus - minus` | Sum |
//! | [`Gain`] | the input times a number | Gain |
//! | [`Limit`] | the input, kept between two values | Saturation |
//! | [`DeadZone`] | zero near zero | Dead Zone |
//! | [`Relay`] | on above one value, off below another | Relay |
//! | [`Switch`] | one of two inputs | Switch |
//! | [`TimeStep`] | the time since the step before | Weighted Sample Time |
//! | [`Delay`], a `state` | the input of the step before | Unit Delay, Memory |
//! | [`Integrator`], a `state` | the integral, which can have limits | Discrete-Time Integrator |
//!
//! Those with a type parameter take any signal that can do the arithmetic. So a quantity with a unit, or a vector with
//! a frame, keeps it through these blocks.
//!
//! For any other calculation, write a function and declare it in the diagram with `function`.

use core::convert::Infallible;
use core::fmt::Debug;
use core::marker::PhantomData;
use core::ops::{Add, Mul, Sub};

use crate::blocks::{Block, BlockError, StateBlock, is_time_step};

/// The input of a [`Sum`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SumInput<T> {
    /// One of the two.
    pub left: T,
    /// The other one.
    pub right: T,
}

/// Adds two signals.
///
/// # Examples
///
/// ```
/// use brant::blocks::Block;
/// use brant::blocks::elements::{Sum, SumInput};
///
/// assert_eq!(Sum::new().step(SumInput { left: 1.0, right: 2.0 }, 0.01), Ok(3.0));
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Sum<T>(PhantomData<T>);

impl<T> Sum<T> {
    /// Makes one.
    #[must_use]
    pub const fn new() -> Self {
        Self(PhantomData)
    }
}

impl<T: Copy + Debug + Add<Output = T>> Block for Sum<T> {
    type Input = SumInput<T>;
    type Output = T;
    type Error = Infallible;

    fn step(&mut self, input: SumInput<T>, _time_step: f64) -> Result<T, Infallible> {
        Ok(input.left + input.right)
    }

    fn reset(&mut self) {}
}

/// The input of a [`Difference`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DifferenceInput<T> {
    /// What counts as it is.
    pub plus: T,
    /// What is taken away.
    pub minus: T,
}

/// Takes one signal away from another, as at the start of a feedback loop.
///
/// # Examples
///
/// ```
/// use brant::blocks::Block;
/// use brant::blocks::elements::{Difference, DifferenceInput};
///
/// assert_eq!(Difference::new().step(DifferenceInput { plus: 1.0, minus: 3.0 }, 0.01), Ok(-2.0));
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Difference<T>(PhantomData<T>);

impl<T> Difference<T> {
    /// Makes one.
    #[must_use]
    pub const fn new() -> Self {
        Self(PhantomData)
    }
}

impl<T: Copy + Debug + Sub<Output = T>> Block for Difference<T> {
    type Input = DifferenceInput<T>;
    type Output = T;
    type Error = Infallible;

    fn step(&mut self, input: DifferenceInput<T>, _time_step: f64) -> Result<T, Infallible> {
        Ok(input.plus - input.minus)
    }

    fn reset(&mut self) {}
}

/// Multiplies a signal by a number.
///
/// # Examples
///
/// ```
/// use brant::blocks::Block;
/// use brant::blocks::elements::Gain;
///
/// assert_eq!(Gain::new(2.0).step(1.5, 0.01), Ok(3.0));
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Gain<T> {
    gain: f64,
    signal: PhantomData<T>,
}

impl<T> Gain<T> {
    /// Multiplies by `gain`.
    #[must_use]
    pub const fn new(gain: f64) -> Self {
        Self {
            gain,
            signal: PhantomData,
        }
    }
}

impl<T: Copy + Debug + Mul<f64, Output = T>> Block for Gain<T> {
    type Input = T;
    type Output = T;
    type Error = Infallible;

    fn step(&mut self, input: T, _time_step: f64) -> Result<T, Infallible> {
        Ok(input * self.gain)
    }

    fn reset(&mut self) {}
}

/// Keeps a signal between two values.
///
/// # Examples
///
/// ```
/// use brant::blocks::Block;
/// use brant::blocks::elements::Limit;
///
/// let mut limit = Limit::new(-1.0, 1.0)?;
/// assert_eq!(limit.step(5.0, 0.01)?, 1.0);
/// assert!(limit.step(f64::NAN, 0.01).is_err());
/// # Ok::<(), brant::blocks::BlockError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Limit<T> {
    lower: T,
    upper: T,
}

impl<T: Copy + PartialOrd> Limit<T> {
    /// Keeps the signal from `lower` to `upper`.
    ///
    /// # Errors
    ///
    /// Returns [`BlockError::InvalidParameter`] if `lower` is not below `upper`, or if one is a NaN.
    pub fn new(lower: T, upper: T) -> Result<Self, BlockError> {
        if lower < upper {
            Ok(Self { lower, upper })
        } else {
            Err(BlockError::InvalidParameter)
        }
    }

    /// `value`, or the limit that it is beyond.
    fn clamp(&self, value: T) -> T {
        if value < self.lower {
            self.lower
        } else if value > self.upper {
            self.upper
        } else {
            value
        }
    }
}

impl<T: Copy + Debug + PartialOrd> Block for Limit<T> {
    type Input = T;
    type Output = T;
    type Error = BlockError;

    /// Fails with [`BlockError::NonFinite`] on a NaN. An infinity is only a number beyond the limit.
    fn step(&mut self, input: T, _time_step: f64) -> Result<T, BlockError> {
        // Only a NaN can't be compared with itself.
        if input.partial_cmp(&input).is_none() {
            return Err(BlockError::NonFinite);
        }
        Ok(self.clamp(input))
    }

    fn reset(&mut self) {}
}

/// Zero while a signal is close to zero, and beyond that how far it is out.
///
/// # Examples
///
/// ```
/// use brant::blocks::Block;
/// use brant::blocks::elements::DeadZone;
///
/// let mut stick = DeadZone::new(0.5)?;
/// assert_eq!([-2.0, 0.25, 0.75].map(|input| stick.step(input, 0.01)), [Ok(-1.5), Ok(0.0), Ok(0.25)]);
/// # Ok::<(), brant::blocks::BlockError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeadZone {
    half_width: f64,
}

impl DeadZone {
    /// Zero up to `half_width` on either side.
    ///
    /// # Errors
    ///
    /// Returns [`BlockError::InvalidParameter`] if it is negative, and [`BlockError::NonFinite`] if it isn't finite.
    pub fn new(half_width: f64) -> Result<Self, BlockError> {
        if !half_width.is_finite() {
            Err(BlockError::NonFinite)
        } else if half_width < 0.0 {
            Err(BlockError::InvalidParameter)
        } else {
            Ok(Self { half_width })
        }
    }
}

impl Block for DeadZone {
    type Input = f64;
    type Output = f64;
    type Error = Infallible;

    fn step(&mut self, input: f64, _time_step: f64) -> Result<f64, Infallible> {
        Ok(if input > self.half_width {
            input - self.half_width
        } else if input < -self.half_width {
            input + self.half_width
        } else {
            // A NaN goes on, for the next block to refuse.
            input * 0.0
        })
    }

    fn reset(&mut self) {}
}

/// Turns on above one value and off below a lower one. Between them it stays as it is.
///
/// # Examples
///
/// ```
/// use brant::blocks::Block;
/// use brant::blocks::elements::Relay;
///
/// let mut fan = Relay::new(40.0, 50.0)?;
/// assert_eq!([45.0, 55.0, 45.0, 35.0].map(|input| fan.step(input, 1.0)), [Ok(false), Ok(true), Ok(true), Ok(false)]);
/// # Ok::<(), brant::blocks::BlockError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Relay {
    off_below: f64,
    on_above: f64,
    is_on: bool,
}

impl Relay {
    /// Makes one that is off.
    ///
    /// # Errors
    ///
    /// Returns [`BlockError::InvalidParameter`] if `off_below` is above `on_above`, or if one is a NaN.
    pub fn new(off_below: f64, on_above: f64) -> Result<Self, BlockError> {
        if off_below <= on_above {
            Ok(Self {
                off_below,
                on_above,
                is_on: false,
            })
        } else {
            Err(BlockError::InvalidParameter)
        }
    }
}

impl Block for Relay {
    type Input = f64;
    type Output = bool;
    type Error = BlockError;

    /// Fails with [`BlockError::NonFinite`] on a NaN.
    fn step(&mut self, input: f64, _time_step: f64) -> Result<bool, BlockError> {
        if input.is_nan() {
            return Err(BlockError::NonFinite);
        }
        self.is_on = input > self.on_above || (self.is_on && input >= self.off_below);
        Ok(self.is_on)
    }

    fn reset(&mut self) {
        self.is_on = false;
    }
}

/// The input of a [`Switch`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SwitchInput<T> {
    /// Which of the two goes through.
    pub condition: bool,
    /// What goes through if the condition is true.
    pub when_true: T,
    /// What goes through if it is false.
    pub when_false: T,
}

/// Lets one of two signals through.
///
/// Both of the blocks before it run in every step. [`Enabled`](crate::blocks::Enabled) is for one that shouldn't.
///
/// # Examples
///
/// ```
/// use brant::blocks::Block;
/// use brant::blocks::elements::{Switch, SwitchInput};
///
/// let input = SwitchInput { condition: false, when_true: 1.0, when_false: 2.0 };
/// assert_eq!(Switch::new().step(input, 0.01), Ok(2.0));
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Switch<T>(PhantomData<T>);

impl<T> Switch<T> {
    /// Makes one.
    #[must_use]
    pub const fn new() -> Self {
        Self(PhantomData)
    }
}

impl<T: Copy + Debug> Block for Switch<T> {
    type Input = SwitchInput<T>;
    type Output = T;
    type Error = Infallible;

    fn step(&mut self, input: SwitchInput<T>, _time_step: f64) -> Result<T, Infallible> {
        Ok(if input.condition {
            input.when_true
        } else {
            input.when_false
        })
    }

    fn reset(&mut self) {}
}

/// The time since the step before, in seconds. At a slower rate, it is the time since that rate was last due.
///
/// It has no input. It is for a function that divides by the time or multiplies with it, since a function doesn't get the
/// time by itself.
///
/// # Examples
///
/// ```
/// use brant::blocks::Block;
/// use brant::blocks::elements::TimeStep;
///
/// assert_eq!(TimeStep.step((), 0.01), Ok(0.01));
/// ```
///
/// Like every block that uses the time, it refuses a time step that isn't finite and positive, so a function behind it
/// can divide by its output.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TimeStep;

impl Block for TimeStep {
    type Input = ();
    type Output = f64;
    type Error = BlockError;

    fn step(&mut self, _input: (), time_step: f64) -> Result<f64, BlockError> {
        if is_time_step(time_step) {
            Ok(time_step)
        } else {
            Err(BlockError::TimeStep)
        }
    }

    fn reset(&mut self) {}
}

/// The input of the step before: the simplest way to break an algebraic loop.
///
/// # Examples
///
/// See [`StateBlock`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Delay<T> {
    initial: T,
    last: T,
}

impl<T: Copy> Delay<T> {
    /// A delay whose first output is `initial`.
    pub const fn new(initial: T) -> Self {
        Self { initial, last: initial }
    }
}

impl<T: Copy + Debug> StateBlock for Delay<T> {
    type Input = T;
    type Output = T;
    type Error = Infallible;

    fn output(&self) -> T {
        self.last
    }

    fn update(&mut self, input: T, _time_step: f64) -> Result<(), Infallible> {
        self.last = input;
        Ok(())
    }

    fn reset(&mut self) {
        self.last = self.initial;
    }
}

/// Adds up its input over time: $y_{k+1} = y_k + u_k \Delta t$.
///
/// # Examples
///
/// ```
/// use brant::blocks::StateBlock;
/// use brant::blocks::elements::{Integrator, Limit};
///
/// let mut height = Integrator::new(1.0).with_limit(Limit::new(0.0, 2.0)?);
/// height.update(4.0, 0.125)?;
/// assert_eq!(height.output(), 1.5);
/// height.update(4.0, 0.5)?;
/// assert_eq!(height.output(), 2.0);
/// # Ok::<(), brant::blocks::BlockError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Integrator {
    initial: f64,
    value: f64,
    limit: Option<Limit<f64>>,
}

impl Integrator {
    /// An integrator that starts at `initial`.
    #[must_use]
    pub const fn new(initial: f64) -> Self {
        Self {
            initial,
            value: initial,
            limit: None,
        }
    }

    /// Stops the integral at this limit.
    #[must_use]
    pub const fn with_limit(mut self, limit: Limit<f64>) -> Self {
        self.limit = Some(limit);
        self
    }
}

impl StateBlock for Integrator {
    type Input = f64;
    type Output = f64;
    type Error = BlockError;

    fn output(&self) -> f64 {
        self.value
    }

    fn update(&mut self, input: f64, time_step: f64) -> Result<(), BlockError> {
        if !is_time_step(time_step) {
            return Err(BlockError::TimeStep);
        }
        let next = self.value + input * time_step;
        if !next.is_finite() {
            return Err(BlockError::NonFinite);
        }
        self.value = self.limit.map_or(next, |limit| limit.clamp(next));
        Ok(())
    }

    fn reset(&mut self) {
        self.value = self.initial;
    }
}

#[cfg(test)]
mod tests {
    use super::{DeadZone, Integrator, Limit, Relay, TimeStep};
    use crate::blocks::{Block, BlockError, StateBlock};

    #[test]
    fn settings_that_make_no_sense_are_refused() {
        assert_eq!(Limit::new(1.0, 1.0), Err(BlockError::InvalidParameter));
        assert_eq!(Limit::new(f64::NAN, 1.0), Err(BlockError::InvalidParameter));
        assert_eq!(DeadZone::new(-1.0), Err(BlockError::InvalidParameter));
        assert_eq!(DeadZone::new(f64::INFINITY), Err(BlockError::NonFinite));
        assert_eq!(Relay::new(2.0, 1.0), Err(BlockError::InvalidParameter));
    }

    #[test]
    fn a_time_step_that_is_not_finite_and_positive_is_refused() {
        for time_step in [0.0, -0.1, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(TimeStep.step((), time_step), Err(BlockError::TimeStep));
        }
    }

    #[test]
    fn what_fails_stays_as_it_was() {
        let mut integrator = Integrator::new(1.0);
        assert_eq!(integrator.update(f64::NAN, 0.1), Err(BlockError::NonFinite));
        assert_eq!(integrator.update(1.0, 0.0), Err(BlockError::TimeStep));
        assert_eq!(integrator, Integrator::new(1.0));
        let mut relay = Relay::new(0.0, 1.0).unwrap();
        assert_eq!(relay.step(2.0, 0.1), Ok(true));
        assert_eq!(relay.step(f64::NAN, 0.1), Err(BlockError::NonFinite));
        assert_eq!(relay.step(0.5, 0.1), Ok(true));
    }

    #[test]
    fn a_dead_zone_passes_a_nan_on() {
        assert!(DeadZone::new(1.0).unwrap().step(f64::NAN, 0.1).unwrap().is_nan());
    }
}

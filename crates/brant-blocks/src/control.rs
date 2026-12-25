//! The controllers, filters and plants of `regulate` as blocks. Needs the feature `regulate`.
//!
//! | In `regulate` | As a block |
//! |---|---|
//! | [`Pid`], [`SlidingMode`], [`StateFeedback`], [`Lqi`], [`Indi`] | the type itself, with a [`ControlInput`] |
//! | [`AttitudeController`], [`TranslationController`], [`PoseController`] | the type itself, with a [`ControlInput`] |
//! | any other [`Controller`], such as one of your own | [`Control`] around it |
//! | a controller that has to know when the actuator is at its limit | [`Inhibited`] around it |
//! | [`LowPass`], [`SecondOrderLowPass`], [`Notch`], [`LeadLag`], [`FilteredDerivative`], [`RateLimiter`] | the type itself |
//! | [`Schedule`], a table of gains or other values | the type itself |
//! | any [`Plant`], to simulate it | [`Simulated`] around it, a `state` |

use core::fmt::Debug;

use ::regulate::compensator::{FilteredDerivative, LeadLag, LowPass, Notch, SecondOrderLowPass};
use ::regulate::geometric::{AttitudeController, PoseController, TranslationController};
use ::regulate::limits::{RateLimiter, Saturation};
use ::regulate::linear::{Lqi, StateFeedback};
use ::regulate::loops::{Inhibit, Interpolate, Schedule};
use ::regulate::nonlinear::{Indi, SlidingMode};
use ::regulate::pid::Pid;
use ::regulate::plants::{Plant, rk4_step};
use ::regulate::{ControlError, Controller};

use crate::{Block, BlockError, StateBlock, is_time_step};

/// The input of a controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControlInput<S, M> {
    /// Where the controller should bring the plant.
    pub setpoint: S,
    /// Where the plant is.
    pub measurement: M,
}

/// Any [`Controller`] as a block. Those of `regulate` don't need it.
///
/// # Examples
///
/// ```
/// use brant_blocks::Block;
/// use brant_blocks::control::{Control, ControlInput};
/// use brant_blocks::regulate::{ControlError, Controller};
///
/// /// Pushes with all its force to the side of the setpoint.
/// struct BangBang(f64);
///
/// impl Controller for BangBang {
///     type Scalar = f64;
///     type Setpoint = f64;
///     type Measurement = f64;
///     type Output = f64;
///
///     fn update(&mut self, setpoint: &f64, measurement: &f64, _time_step: f64) -> Result<f64, ControlError> {
///         Ok(self.0.copysign(setpoint - measurement))
///     }
///
///     fn reset(&mut self) {}
/// }
///
/// let mut block = Control(BangBang(3.0));
/// assert_eq!(block.step(ControlInput { setpoint: 1.0, measurement: 2.0 }, 0.01), Ok(-3.0));
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Control<C>(pub C);

impl<C: Controller<Scalar = f64, Output: Copy + Debug>> Block for Control<C> {
    type Input = ControlInput<C::Setpoint, C::Measurement>;
    type Output = C::Output;
    type Error = ControlError;

    fn step(&mut self, input: Self::Input, time_step: f64) -> Result<C::Output, ControlError> {
        self.0.update(&input.setpoint, &input.measurement, time_step)
    }

    fn reset(&mut self) {
        self.0.reset();
    }
}

/// Makes controllers of `regulate` blocks.
macro_rules! controller_blocks {
    ($([$($generics:tt)*] $controller:ty;)*) => { $(
        impl<$($generics)*> Block for $controller {
            type Input = ControlInput<<Self as Controller>::Setpoint, <Self as Controller>::Measurement>;
            type Output = <Self as Controller>::Output;
            type Error = ControlError;

            fn step(&mut self, input: Self::Input, time_step: f64) -> Result<Self::Output, ControlError> {
                Controller::update(self, &input.setpoint, &input.measurement, time_step)
            }

            fn reset(&mut self) {
                Controller::reset(self);
            }
        }
    )* };
}

controller_blocks! {
    [] Pid<f64>;
    [] SlidingMode<f64>;
    [const N: usize, const M: usize] StateFeedback<f64, N, M>;
    [const N: usize, const M: usize, const P: usize] Lqi<f64, N, M, P>;
    [const N: usize] Indi<f64, N>;
    [] AttitudeController<f64>;
    [] TranslationController<f64>;
    [] PoseController<f64>;
}

/// The input of an [`Inhibited`] controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InhibitedInput<S, M> {
    /// Where the controller should bring the plant.
    pub setpoint: S,
    /// Where the plant is.
    pub measurement: M,
    /// Which way the actuator couldn't follow in the step before. The integral doesn't grow in this direction.
    pub saturation: Saturation,
}

/// A controller whose integral stops while the actuator behind it is at its limit.
///
/// A [`Pid`] knows its own limits. This is for a limit that is further down, such as the one of the inner loop of a
/// cascade. The wire back from there closes a loop, so it needs a [`Delay`](crate::elements::Delay).
///
/// # Examples
///
/// ```
/// use brant_blocks::Block;
/// use brant_blocks::control::{Inhibited, InhibitedInput};
/// use brant_blocks::regulate::limits::Saturation;
/// use brant_blocks::regulate::OutputLimits;
/// use brant_blocks::regulate::pid::{Gains, Pid};
///
/// // An integral only.
/// let pid = Pid::new(Gains::parallel(0.0, 1.0, 0.0)?, OutputLimits::symmetric(10.0)?);
/// let mut block = Inhibited(pid);
/// let input = |saturation| InhibitedInput { setpoint: 1.0, measurement: 0.0, saturation };
/// assert_eq!(block.step(input(Saturation::Unsaturated), 0.5)?, 0.5);
/// assert_eq!(block.step(input(Saturation::Upper), 0.5)?, 0.5);
/// # Ok::<(), brant_blocks::regulate::ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Inhibited<C>(pub C);

impl<C: Controller<Scalar = f64, Output: Copy + Debug> + Inhibit> Block for Inhibited<C> {
    type Input = InhibitedInput<C::Setpoint, C::Measurement>;
    type Output = C::Output;
    type Error = ControlError;

    fn step(&mut self, input: Self::Input, time_step: f64) -> Result<C::Output, ControlError> {
        self.0.inhibit(input.saturation);
        let result = self.0.update(&input.setpoint, &input.measurement, time_step);
        if result.is_err() {
            // A controller keeps this through an error, for its next update. The next step brings its own.
            self.0.inhibit(Saturation::Unsaturated);
        }
        result
    }

    fn reset(&mut self) {
        self.0.reset();
    }
}

/// Makes filters of `regulate` blocks with one number in and one out.
macro_rules! filter_blocks {
    ($($filter:ident)*) => { $(
        impl Block for $filter<f64> {
            type Input = f64;
            type Output = f64;
            type Error = ControlError;

            fn step(&mut self, input: f64, time_step: f64) -> Result<f64, ControlError> {
                self.update(input, time_step)
            }

            fn reset(&mut self) {
                $filter::reset(self);
            }
        }
    )* };
}

filter_blocks! { LowPass SecondOrderLowPass Notch LeadLag FilteredDerivative RateLimiter }

impl<V: Interpolate<f64> + Copy + Debug, const N: usize> Block for Schedule<f64, V, N> {
    type Input = f64;
    type Output = V;
    type Error = ControlError;

    fn step(&mut self, input: f64, _time_step: f64) -> Result<V, ControlError> {
        self.evaluate(input)
    }

    fn reset(&mut self) {}
}

/// A [`Plant`] that is simulated, with one Runge-Kutta step of fourth order for each step of the diagram.
///
/// # Examples
///
/// ```
/// use brant_blocks::StateBlock;
/// use brant_blocks::control::Simulated;
/// use brant_blocks::regulate::plants::FirstOrderLag;
///
/// let mut plant = Simulated::new(FirstOrderLag::new(2.0, 0.5)?, [0.0]);
/// for _ in 0..500 {
///     plant.update(1.0, 0.01)?;
/// }
/// assert!((plant.output() - 2.0).abs() < 1e-3);
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Simulated<P, X> {
    plant: P,
    initial: X,
    state: X,
}

impl<P: Plant<f64>> Simulated<P, P::State> {
    /// Simulates `plant` from the state `initial`.
    pub const fn new(plant: P, initial: P::State) -> Self {
        Self {
            plant,
            initial,
            state: initial,
        }
    }

    /// The whole state, of which the output is often only a part.
    pub const fn state(&self) -> &P::State {
        &self.state
    }
}

impl<P: Plant<f64, Output: Copy + Debug>> StateBlock for Simulated<P, P::State> {
    type Input = P::Input;
    type Output = P::Output;
    type Error = BlockError;

    fn output(&self) -> P::Output {
        self.plant.output(&self.state)
    }

    fn update(&mut self, input: P::Input, time_step: f64) -> Result<(), BlockError> {
        if !is_time_step(time_step) {
            return Err(BlockError::TimeStep);
        }
        self.state = rk4_step(&self.plant, &self.state, &input, time_step);
        Ok(())
    }

    fn reset(&mut self) {
        self.state = self.initial;
    }
}

#[cfg(test)]
mod tests {
    use super::{Inhibited, InhibitedInput};
    use crate::Block;
    use regulate::OutputLimits;
    use regulate::limits::Saturation;
    use regulate::pid::{Gains, Pid};

    #[test]
    fn a_step_that_fails_changes_nothing() {
        let limits = OutputLimits::symmetric(10.0).unwrap();
        let mut block = Inhibited(Pid::new(Gains::parallel(0.0, 1.0, 0.0).unwrap(), limits));
        let input = |measurement, saturation| InhibitedInput {
            setpoint: 1.0,
            measurement,
            saturation,
        };
        block.step(input(0.0, Saturation::Unsaturated), 0.5).unwrap();
        let before = block;
        for saturation in [Saturation::Unsaturated, Saturation::Lower, Saturation::Upper] {
            assert!(block.step(input(f64::NAN, saturation), 0.5).is_err());
            assert_eq!(block, before);
        }
    }
}

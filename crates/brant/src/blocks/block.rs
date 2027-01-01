//! What a block is.

use core::convert::Infallible;
use core::error::Error;
use core::fmt::Debug;

/// A block whose output depends on its input of the same step, such as a controller.
///
/// Each step computes $y_k = f(x_k, u_k)$ and $x_{k+1} = g(x_k, u_k)$, for the input $u$, the output $y$ and what the
/// block remembers, $x$. A diagram made with [`diagram!`](crate::blocks::diagram) is such a block, too.
///
/// # For implementors
///
/// - An input with several ports is a struct with public fields. A wire then ends at a field: `wire a -> b.field;`.
/// - A block that returns an error stays as it was before the step.
/// - Every step costs the same, and `time_step` is the only clock.
///
/// # Examples
///
/// ```
/// use core::convert::Infallible;
/// use brant::blocks::Block;
///
/// /// Counts the steps in which its input was true.
/// #[derive(Debug, Clone, Default)]
/// struct Count(u32);
///
/// impl Block for Count {
///     type Input = bool;
///     type Output = u32;
///     type Error = Infallible;
///
///     fn step(&mut self, input: bool, _time_step: f64) -> Result<u32, Infallible> {
///         self.0 = self.0.saturating_add(u32::from(input));
///         Ok(self.0)
///     }
///
///     fn reset(&mut self) {
///         self.0 = 0;
///     }
/// }
///
/// let mut count = Count::default();
/// assert_eq!(count.step(true, 0.01), Ok(1));
/// assert_eq!(count.step(false, 0.01), Ok(1));
/// ```
#[diagnostic::on_unimplemented(
    message = "`{Self}` is not a `Block`",
    note = "a block whose output doesn't depend on its input of the same step is declared with `state`",
    note = "wrap a controller of your own in `Control`, and a guidance law in `Guide`"
)]
pub trait Block {
    /// What the block reads: a signal, or a struct with a public field for each port.
    type Input;
    /// What it writes. The diagram copies it to every wire that starts here.
    type Output: Copy + Debug;
    /// Why it can refuse a step. [`Infallible`] if it never does.
    type Error: Error + Copy + PartialEq + 'static;

    /// Runs one step. `time_step` is the time since the step before, in seconds.
    ///
    /// # Errors
    ///
    /// Returns an error if the block can't use its input. It is then as it was before.
    fn step(&mut self, input: Self::Input, time_step: f64) -> Result<Self::Output, Self::Error>;

    /// Goes back to the start. Settings stay.
    fn reset(&mut self);
}

/// A block whose output does **not** depend on its input of the same step, such as a delay, an integrator or a plant.
///
/// Its output $y_k = h(x_k)$ is known before anything else has run. So it can stand in a feedback loop, and every loop
/// needs one: without it, each block of the loop would wait for the one before.
///
/// In a [`diagram!`](crate::blocks::diagram), these blocks are declared with `state`. The diagram calls
/// [`output`](Self::output) at the start of a step and [`update`](Self::update) at its end.
///
/// # Examples
///
/// ```
/// use brant::blocks::StateBlock;
/// use brant::blocks::elements::Delay;
///
/// let mut delay = Delay::new(0.0);
/// assert_eq!(delay.output(), 0.0);
/// delay.update(5.0, 0.01)?;
/// assert_eq!(delay.output(), 5.0);
/// # Ok::<(), core::convert::Infallible>(())
/// ```
#[diagnostic::on_unimplemented(
    message = "`{Self}` is not a `StateBlock`",
    note = "a block whose output depends on its input of the same step is declared with `block`"
)]
pub trait StateBlock {
    /// What the block reads: a signal, or a struct with a public field for each port.
    type Input;
    /// What it writes. The diagram copies it to every wire that starts here.
    type Output: Copy + Debug;
    /// Why it can refuse a step. [`Infallible`] if it never does.
    type Error: Error + Copy + PartialEq + 'static;

    /// The output of this step.
    fn output(&self) -> Self::Output;

    /// Goes on to the next step, which is `time_step` seconds later.
    ///
    /// # Errors
    ///
    /// Returns an error if the block can't use its input. It is then as it was before.
    fn update(&mut self, input: Self::Input, time_step: f64) -> Result<(), Self::Error>;

    /// Goes back to the start. Settings stay.
    fn reset(&mut self);
}

/// Whether a time step is one: finite and positive.
///
/// # Examples
///
/// ```
/// assert!(brant::blocks::is_time_step(0.01));
/// assert!(!brant::blocks::is_time_step(0.0));
/// assert!(!brant::blocks::is_time_step(f64::NAN));
/// ```
#[must_use]
pub const fn is_time_step(time_step: f64) -> bool {
    time_step.is_finite() && time_step > 0.0
}

/// The input of a block that has none.
#[doc(hidden)]
#[diagnostic::on_unimplemented(
    message = "no wire ends at this block, and it needs an input",
    label = "its input is a `{Self}`"
)]
pub trait NoInput {
    /// The only value.
    const NOTHING: Self;
}

impl NoInput for () {
    const NOTHING: Self = ();
}

/// What `diagram!` gives a block at which no wire ends.
#[doc(hidden)]
#[must_use]
pub const fn unwired<T: NoInput>() -> T {
    T::NOTHING
}

/// Runs a block on a copy, so that an error leaves nothing half done.
///
/// A diagram stops at the first block that fails, and the blocks before it have made their step. Inside of this block,
/// they haven't. The price is one copy of the whole diagram in each step.
///
/// # Examples
///
/// ```
/// use brant::blocks::{Atomic, Block, diagram};
/// use brant::blocks::elements::{Limit, Relay};
///
/// diagram! {
///     #[derive(Debug, Clone)]
///     struct Chain {
///         input temperature: f64;
///         input power: f64;
///         output on: bool;
///         output limited: f64;
///         block relay: Relay;
///         block limit: Limit<f64>;
///         wire temperature -> relay -> on;
///         wire power -> limit -> limited;
///     }
/// }
///
/// let chain = Chain::new(ChainBlocks {
///     relay: Relay::new(20.0, 22.0)?,
///     limit: Limit::new(0.0, 1.0)?,
/// });
/// let bad = ChainInput { temperature: 25.0, power: f64::NAN };
/// let good = ChainInput { temperature: 21.0, power: 0.5 };
///
/// // The relay has switched on, although the step failed.
/// let mut plain = chain.clone();
/// assert!(plain.step(bad, 0.1).is_err());
/// assert!(plain.step(good, 0.1)?.on);
///
/// let mut atomic = Atomic(chain);
/// assert!(atomic.step(bad, 0.1).is_err());
/// assert!(!atomic.step(good, 0.1)?.on);
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Atomic<B>(pub B);

impl<B: Clone> Atomic<B> {
    /// Does something else than [`step`](Block::step) with the block, such as `step_with_signals`. If it fails, the
    /// block is as it was.
    ///
    /// # Errors
    ///
    /// Returns the error of `step`.
    pub fn step_with<T, E>(&mut self, step: impl FnOnce(&mut B) -> Result<T, E>) -> Result<T, E> {
        let mut next = self.0.clone();
        let result = step(&mut next)?;
        self.0 = next;
        Ok(result)
    }
}

impl<B: Block + Clone> Block for Atomic<B> {
    type Input = B::Input;
    type Output = B::Output;
    type Error = B::Error;

    fn step(&mut self, input: B::Input, time_step: f64) -> Result<B::Output, B::Error> {
        self.step_with(|block| block.step(input, time_step))
    }

    fn reset(&mut self) {
        self.0.reset();
    }
}

/// The input of an [`Enabled`] block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EnabledInput<I> {
    /// Whether the block runs in this step.
    pub enabled: bool,
    /// The input of the block inside.
    pub input: I,
}

/// A block, or a whole diagram, that only runs while it is enabled.
///
/// While it is off, its output is a value that you choose, and the block is reset. So it starts afresh each time it is
/// enabled again, and an integral doesn't bring back what it held long ago.
///
/// # Examples
///
/// ```
/// use brant::blocks::{Block, Enabled, EnabledInput};
/// use brant::blocks::elements::Gain;
///
/// let mut brake = Enabled::new(Gain::new(2.0), 0.0);
/// assert_eq!(brake.step(EnabledInput { enabled: true, input: 3.0 }, 0.01), Ok(6.0));
/// assert_eq!(brake.step(EnabledInput { enabled: false, input: 3.0 }, 0.01), Ok(0.0));
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Enabled<B, O> {
    block: B,
    while_off: O,
}

impl<B: Block> Enabled<B, B::Output> {
    /// Makes it with the output that it has `while_off`.
    pub const fn new(block: B, while_off: B::Output) -> Self {
        Self { block, while_off }
    }

    /// The block inside.
    pub const fn block(&self) -> &B {
        &self.block
    }

    /// The block inside, to change its settings.
    pub const fn block_mut(&mut self) -> &mut B {
        &mut self.block
    }
}

impl<B: Block> Block for Enabled<B, B::Output> {
    type Input = EnabledInput<B::Input>;
    type Output = B::Output;
    type Error = B::Error;

    fn step(&mut self, input: Self::Input, time_step: f64) -> Result<B::Output, B::Error> {
        // The reset comes here, and not when it is enabled again, because that step can fail and must then change nothing.
        if !input.enabled {
            self.block.reset();
            return Ok(self.while_off);
        }
        self.block.step(input.input, time_step)
    }

    fn reset(&mut self) {
        self.block.reset();
    }
}

/// Why a block of this crate refuses its settings or a step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum BlockError {
    /// A number is a NaN or an infinity.
    NonFinite,
    /// A setting is out of its range.
    InvalidParameter,
    /// The time step is not finite and positive.
    TimeStep,
}

impl core::fmt::Display for BlockError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter.write_str(match self {
            Self::NonFinite => "a number is not finite",
            Self::InvalidParameter => "a setting is out of its range",
            Self::TimeStep => "the time step is not finite and positive",
        })
    }
}

impl Error for BlockError {}

// `Infallible` can stand for the error of any block that has none.
const _: () = {
    const fn is_an_error<T: Error + Copy + PartialEq + 'static>() {}
    is_an_error::<Infallible>();
};

#[cfg(test)]
mod tests {
    use super::{Block, BlockError, Enabled, EnabledInput};

    /// Adds up its input, without a time, and refuses what isn't finite.
    #[derive(Debug, Clone, Copy, PartialEq, Default)]
    struct Total(f64);

    impl Block for Total {
        type Input = f64;
        type Output = f64;
        type Error = BlockError;

        fn step(&mut self, input: f64, _time_step: f64) -> Result<f64, BlockError> {
            if !input.is_finite() {
                return Err(BlockError::NonFinite);
            }
            self.0 += input;
            Ok(self.0)
        }

        fn reset(&mut self) {
            self.0 = 0.0;
        }
    }

    #[test]
    fn a_block_starts_afresh_each_time_it_is_enabled() {
        let mut total = Enabled::new(Total::default(), -1.0);
        let mut run = |enabled| total.step(EnabledInput { enabled, input: 1.0 }, 0.1).unwrap();
        let outputs = [true, true, false, false, true, true].map(&mut run);
        assert_eq!(outputs, [1.0, 2.0, -1.0, -1.0, 1.0, 2.0]);
    }

    #[test]
    fn a_step_that_fails_changes_nothing() {
        let input = |enabled, input| EnabledInput { enabled, input };
        let mut total = Enabled::new(Total::default(), -1.0);
        total.step(input(true, 1.0), 0.1).unwrap();
        for enabled in [true, false] {
            total.step(input(enabled, 1.0), 0.1).unwrap();
            let before = total;
            assert_eq!(total.step(input(true, f64::NAN), 0.1), Err(BlockError::NonFinite));
            assert_eq!(total, before);
        }
        assert_eq!(total.step(input(true, 1.0), 0.1), Ok(1.0));
    }
}

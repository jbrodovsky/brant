//! The guidance laws of `orientate` as blocks. Needs the feature `orientate`.
//!
//! | In `orientate` | As a block |
//! |---|---|
//! | [`LineOfSight`], [`IntegralLineOfSight`], [`PurePursuit`], [`VectorField`], [`Loiter`], [`CourseRateLimiter`] | the type itself |
//! | [`PureProportionalNavigation`], [`TrueProportionalNavigation`], [`AugmentedProportionalNavigation`], [`TerminalAngleGuidance`] | the type itself |
//! | [`LeaderFollower`], [`CourseLeaderFollower`] | the type itself |
//! | any other [`Guidance`], such as a `Sequencer`, a `Sampler` or a law of your own | [`Guide`] around it |
//!
//! The input is the law's `State`, on one wire.

use core::fmt::Debug;

use ::orientate::vehicle::formation::{CourseLeaderFollower, LeaderFollower};
use ::orientate::vehicle::path::{
    CourseRateLimiter, IntegralLineOfSight, LineOfSight, Loiter, PurePursuit, VectorField,
};
use ::orientate::vehicle::pronav::{
    AugmentedProportionalNavigation, PureProportionalNavigation, TerminalAngleGuidance, TrueProportionalNavigation,
};
use ::orientate::{Guidance, GuidanceError};

use crate::Block;

/// Any [`Guidance`] law as a block. The laws for vehicles in `orientate` don't need it.
///
/// # Examples
///
/// A sampler of a trajectory reads nothing, so no wire ends at it:
///
/// ```
/// use brant_blocks::{Block, diagram};
/// use brant_blocks::guidance::Guide;
/// use brant_blocks::orientate::Setpoint;
/// use brant_blocks::orientate::nalgebra::Vector1;
/// use brant_blocks::orientate::reference::Sampler;
/// use brant_blocks::orientate::segment::LinearSegment;
/// use brant_blocks::orientate::time_scaling::MinimumJerk;
///
/// type Segment = LinearSegment<Vector1<f64>, MinimumJerk<f64>>;
///
/// diagram! {
///     struct Move {
///         output setpoint: Setpoint<Vector1<f64>>;
///         block trajectory: Guide<Sampler<Segment>>;
///         wire trajectory -> setpoint;
///     }
/// }
///
/// let segment = LinearSegment::minimum_jerk(Vector1::new(0.0), Vector1::new(3.0), 2.0)?;
/// let mut diagram = Move::new(MoveBlocks { trajectory: Guide(Sampler::new(segment)) });
/// // The first step is at the start of the trajectory, and the second one 1 s later.
/// assert_eq!(diagram.step((), 1.0)?.position.x, 0.0);
/// assert!((diagram.step((), 1.0)?.position.x - 1.5).abs() < 1e-12);
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Guide<G>(pub G);

impl<G: Guidance<Scalar = f64, Setpoint: Copy + Debug>> Block for Guide<G> {
    type Input = G::State;
    type Output = G::Setpoint;
    type Error = GuidanceError;

    fn step(&mut self, input: G::State, time_step: f64) -> Result<G::Setpoint, GuidanceError> {
        self.0.update(&input, time_step)
    }

    fn reset(&mut self) {
        self.0.reset();
    }
}

/// Makes guidance laws of `orientate` blocks.
macro_rules! guidance_blocks {
    ($([$($generics:tt)*] $law:ty;)*) => { $(
        impl<$($generics)*> Block for $law {
            type Input = <Self as Guidance>::State;
            type Output = <Self as Guidance>::Setpoint;
            type Error = GuidanceError;

            fn step(&mut self, input: Self::Input, time_step: f64) -> Result<Self::Output, GuidanceError> {
                Guidance::update(self, &input, time_step)
            }

            fn reset(&mut self) {
                Guidance::reset(self);
            }
        }
    )* };
}

guidance_blocks! {
    [] LineOfSight<f64>;
    [] IntegralLineOfSight<f64>;
    [] PurePursuit<f64>;
    [] VectorField<f64>;
    [] Loiter<f64>;
    [] CourseRateLimiter<f64>;
    [const N: usize] PureProportionalNavigation<f64, N>;
    [const N: usize] TrueProportionalNavigation<f64, N>;
    [const N: usize] AugmentedProportionalNavigation<f64, N>;
    [const N: usize] TerminalAngleGuidance<f64, N>;
    [] LeaderFollower<f64>;
    [] CourseLeaderFollower<f64>;
}

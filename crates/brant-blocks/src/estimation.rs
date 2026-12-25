//! The filters of `estimate` as a block. Needs the feature `estimate`.

use core::fmt::Debug;

use ::estimate::FilterError;
use ::estimate::filter::{Estimate, Predict, Update};
use ::estimate::model::{MeasurementModel, ProcessModel};

use crate::Block;

/// The input of an [`Estimator`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EstimatorInput<U, Z> {
    /// The input of the process model, such as the command of the step before.
    pub input: U,
    /// The measurement of this step, or `None` if there is no new one.
    pub measurement: Option<Z>,
}

/// A filter with a process model and a sensor. Its output is the estimate of the state.
///
/// Each step predicts, and then takes in the measurement if there is one.
///
/// A model for one length of step, such as a `LinearProcess`, has to be made for the rate at which this block runs:
/// models get no `time_step` from the filter. And don't bring a measurement here through a `hold`, or the filter
/// takes in the same one again in every step.
///
/// # Examples
///
/// The speed of a cart, from the push that it gets and from its position:
///
/// ```
/// use brant_blocks::{Block, diagram};
/// use brant_blocks::estimate::covariance::Dense;
/// use brant_blocks::estimate::gaussian::Ekf;
/// use brant_blocks::estimate::model::{LinearMeasurement, LinearProcess};
/// use brant_blocks::estimation::Estimator;
/// use nalgebra::{Const, Matrix1, Matrix1x2, Matrix2, Vector1, Vector2};
///
/// type Filter = Ekf<Vector2<f64>>;
/// type Process = LinearProcess<f64, Const<2>, Const<1>>;
/// type Position = LinearMeasurement<f64, Const<1>, Const<2>>;
///
/// fn speed_of(state: Vector2<f64>) -> f64 {
///     state.y
/// }
///
/// diagram! {
///     struct SpeedObserver {
///         input acceleration: Vector1<f64>;
///         input position: Option<Vector1<f64>>;
///         output speed: f64;
///         block filter: Estimator<Filter, Process, Position>;
///         function speed_of_state: speed_of(state: Vector2<f64>) -> f64;
///         wire acceleration -> filter.input;
///         wire position -> filter.measurement;
///         wire filter -> speed_of_state -> speed;
///     }
/// }
///
/// let step = 0.1;
/// let process = LinearProcess::new(
///     Matrix2::new(1.0, step, 0.0, 1.0),
///     Vector2::new(0.5 * step * step, step),
///     Matrix2::from_diagonal_element(1e-6),
/// )?;
/// let position = LinearMeasurement::new(Matrix1x2::new(1.0, 0.0), Matrix1::new(1e-4))?;
/// let filter = Ekf::new(Vector2::zeros(), Dense::new(Matrix2::identity())?)?;
/// let mut observer = SpeedObserver::new(SpeedObserverBlocks { filter: Estimator::new(filter, process, position) });
///
/// // The cart rolls at 2 m/s, and nothing pushes it. Every fifth step has a measurement.
/// let mut speed = 0.0;
/// for k in 1..=100_u32 {
///     let position = k.is_multiple_of(5).then(|| Vector1::new(2.0 * step * f64::from(k)));
///     speed = observer.step(SpeedObserverInput { acceleration: Vector1::zeros(), position }, step)?;
/// }
/// assert!((speed - 2.0).abs() < 1e-3);
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Estimator<F, P, H> {
    initial: F,
    filter: F,
    process: P,
    sensor: H,
}

impl<F: Clone, P, H> Estimator<F, P, H> {
    /// Makes a block of a `filter` that holds the belief to start with, and its two models.
    pub fn new(filter: F, process: P, sensor: H) -> Self {
        Self {
            initial: filter.clone(),
            filter,
            process,
            sensor,
        }
    }

    /// The filter, for its covariance.
    pub const fn filter(&self) -> &F {
        &self.filter
    }
}

impl<F, P, H> Block for Estimator<F, P, H>
where
    F: Clone + Estimate<State: Copy + Debug> + Predict<P> + Update<H>,
    P: ProcessModel<F::State>,
    H: MeasurementModel<F::State>,
{
    type Input = EstimatorInput<P::Input, H::Z>;
    type Output = F::State;
    type Error = FilterError;

    fn step(&mut self, input: Self::Input, _time_step: f64) -> Result<F::State, FilterError> {
        // On a copy, so that a measurement that is refused doesn't leave the filter with a prediction only.
        let mut next = self.filter.clone();
        next.predict(&self.process, &input.input)?;
        if let Some(measurement) = &input.measurement {
            next.update(&self.sensor, measurement)?;
        }
        let state = next.estimate()?;
        self.filter = next;
        Ok(state)
    }

    fn reset(&mut self) {
        self.filter = self.initial.clone();
    }
}

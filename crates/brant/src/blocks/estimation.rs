//! The filters of `estimate` as a block.

use core::fmt::Debug;

use strapdown::estimate::FilterError;
use strapdown::estimate::covariance::Covariance;
use strapdown::estimate::filter::{Estimate, Filter, Predict, Update};
use strapdown::estimate::gaussian::{Gaussian, GaussianReport};
use strapdown::estimate::manifold::Manifold;
use strapdown::estimate::model::{MeasurementModel, ProcessModel};
use strapdown::estimate::nalgebra::allocator::Allocator;
use strapdown::estimate::nalgebra::{DefaultAllocator, DimName, OMatrix, OVector, RealField};

use crate::blocks::Block;

/// The input of an [`Estimator`] with one sensor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EstimatorInput<U, Z> {
    /// The input of the process model, such as the command of the step before.
    pub input: U,
    /// The measurement of this step, or `None` if there is no new one.
    pub measurement: Option<Z>,
}

/// What the sensors of a [`SensorFusion`] measure, and how its filter `F` takes that in.
pub trait Sensors<F> {
    /// What the block reads, for a process model with the input `U`: that, and an `Option` for each sensor.
    type Input<U>;
    /// What the filter says about each measurement that there was.
    type Reports;

    /// The input of the process model.
    fn input<U>(input: &Self::Input<U>) -> &U;

    /// Takes in the measurements that there are.
    ///
    /// # Errors
    ///
    /// Returns the error of the filter if it refuses one. It may have taken in others before.
    fn take_in<U>(&self, filter: &mut F, input: &Self::Input<U>) -> Result<Self::Reports, FilterError>;
}

/// The model of the only sensor of an [`Estimator`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OneSensor<H>(pub H);

impl<F, H> Sensors<F> for OneSensor<H>
where
    F: Update<H>,
    H: MeasurementModel<F::State>,
{
    type Input<U> = EstimatorInput<U, H::Z>;
    type Reports = Option<F::Report>;

    fn input<U>(input: &Self::Input<U>) -> &U {
        &input.input
    }

    fn take_in<U>(&self, filter: &mut F, input: &Self::Input<U>) -> Result<Self::Reports, FilterError> {
        let measurement = input.measurement.as_ref();
        measurement
            .map(|measurement| filter.update(&self.0, measurement))
            .transpose()
    }
}

/// Makes the types for several sensors with rates of their own.
macro_rules! several_sensors {
    ($count:literal, $sensors:ident, $input:ident, $each:ident, $($port:ident: $model:ident),+) => {
        #[doc = concat!("The models of ", $count, " sensors with rates of their own, for a [`SensorFusion`].")]
        ///
        /// The filter takes in what they measured in this order.
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        pub struct $sensors<$($model),+> {
            $(#[doc = concat!("The ", stringify!($port), " sensor.")] pub $port: $model,)+
        }

        #[doc = concat!("The input of a [`SensorFusion`] with ", $count, " sensors.")]
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        pub struct $input<U, $($model),+> {
            /// The input of the process model, such as the command of the step before.
            pub input: U,
            $(
                #[doc = concat!("What the ", stringify!($port), " sensor measured in this step, or `None`.")]
                pub $port: Option<$model>,
            )+
        }

        #[doc = concat!("Something about each of ", $count, " sensors.")]
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        pub struct $each<$($model),+> {
            $(#[doc = concat!("For the ", stringify!($port), " sensor.")] pub $port: $model,)+
        }

        impl<F, $($model),+> Sensors<F> for $sensors<$($model),+>
        where
            F: Filter $(+ Update<$model>)+,
            $($model: MeasurementModel<F::State>,)+
        {
            type Input<U> = $input<U, $($model::Z),+>;
            type Reports = $each<$(Option<<F as Update<$model>>::Report>),+>;

            fn input<U>(input: &Self::Input<U>) -> &U {
                &input.input
            }

            fn take_in<U>(&self, filter: &mut F, input: &Self::Input<U>) -> Result<Self::Reports, FilterError> {
                Ok($each {
                    $($port: {
                        let measurement = input.$port.as_ref();
                        measurement.map(|measurement| filter.update(&self.$port, measurement)).transpose()?
                    },)+
                })
            }
        }

        impl<$($model: Innovations),+> Innovations for $each<$($model),+> {
            type Copied = $each<$($model::Copied),+>;

            fn copied(&self) -> Self::Copied {
                $each { $($port: self.$port.copied(),)+ }
            }
        }
    };
}

several_sensors!("two", TwoSensors, TwoSensorsInput, EachOfTwo, first: A, second: B);
several_sensors!("three", ThreeSensors, ThreeSensorsInput, EachOfThree, first: A, second: B, third: C);
several_sensors!("four", FourSensors, FourSensorsInput, EachOfFour, first: A, second: B, third: C, fourth: D);

/// A filter with a process model and a sensor. Its output is the estimate of the state.
///
/// Each step predicts, and then takes in the measurement if there is one. If it refuses that, the filter stays as it was
/// before the step.
///
/// Two to four sensors with rates of their own go into a [`SensorFusion`]. To have the covariance on a wire, too, use a
/// [`DetailedEstimator`].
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
/// use brant::blocks::{Block, diagram};
/// use brant::strapdownstrapdown::estimate::covariance::Dense;
/// use brant::strapdownstrapdown::estimate::gaussian::Ekf;
/// use brant::strapdownstrapdown::estimate::model::{LinearMeasurement, LinearProcess};
/// use brant::blocks::estimation::Estimator;
/// use brant::strapdown::nalgebra::{Const, Matrix1, Matrix1x2, Matrix2, Vector1, Vector2};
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
pub type Estimator<F, P, H> = SensorFusion<F, P, OneSensor<H>>;

/// A filter with a process model and [`TwoSensors`], [`ThreeSensors`] or [`FourSensors`]. Its output is the estimate of
/// the state.
///
/// It is an [`Estimator`] with the ports `first`, `second` and so on instead of `measurement`. Each takes an `Option`, so
/// each sensor can have a rate of its own. The filter takes in the measurements of a step in that order. If it refuses
/// one, it stays as it was before the step.
///
/// # Examples
///
/// A boat's position from a GNSS fix once a second, and its speed ten times a second:
///
/// ```
/// use brant::blocks::{Block, diagram};
/// use brant::strapdownstrapdown::estimate::covariance::Dense;
/// use brant::strapdownstrapdown::estimate::gaussian::Ekf;
/// use brant::strapdownstrapdown::estimate::model::{LinearMeasurement, LinearProcess};
/// use brant::blocks::estimation::{SensorFusion, TwoSensors};
/// use brant::strapdown::nalgebra::{Const, Matrix1, Matrix1x2, Matrix2, Vector1, Vector2};
///
/// type Filter = Ekf<Vector2<f64>>;
/// type Process = LinearProcess<f64, Const<2>, Const<1>>;
/// type Sensor = LinearMeasurement<f64, Const<1>, Const<2>>;
///
/// diagram! {
///     struct Along {
///         input fix: Option<Vector1<f64>>;
///         input speed: Option<Vector1<f64>>;
///         output state: Vector2<f64>;
///         constant nothing: Vector1<f64> = Vector1::new(0.0);
///         block filter: SensorFusion<Filter, Process, TwoSensors<Sensor, Sensor>>;
///         wire nothing -> filter.input;
///         wire fix -> filter.first;
///         wire speed -> filter.second;
///         wire filter -> state;
///     }
/// }
///
/// let process = LinearProcess::new(
///     Matrix2::new(1.0, 0.1, 0.0, 1.0),
///     Vector2::zeros(),
///     Matrix2::from_diagonal(&Vector2::new(1e-6, 1e-3)),
/// )?;
/// let sensors = TwoSensors {
///     first: LinearMeasurement::new(Matrix1x2::new(1.0, 0.0), Matrix1::new(1.0))?,
///     second: LinearMeasurement::new(Matrix1x2::new(0.0, 1.0), Matrix1::new(0.01))?,
/// };
/// let filter = Ekf::new(Vector2::zeros(), Dense::new(Matrix2::identity())?)?;
/// let mut along = Along::new(AlongBlocks { filter: SensorFusion::with_sensors(filter, process, sensors) });
///
/// let mut state = Vector2::zeros();
/// for k in 1..=300_u32 {
///     let fix = k.is_multiple_of(10).then(|| Vector1::new(0.2 * f64::from(k)));
///     state = along.step(AlongInput { fix, speed: Some(Vector1::new(2.0)) }, 0.1)?;
/// }
/// assert!((state - Vector2::new(60.0, 2.0)).norm() < 0.05);
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SensorFusion<F, P, S> {
    initial: F,
    filter: F,
    process: P,
    sensors: S,
}

impl<F: Clone, P, H> Estimator<F, P, H> {
    /// Makes a block of a `filter` that holds the belief to start with, a model of the motion, and one of the sensor.
    pub fn new(filter: F, process: P, sensor: H) -> Self {
        Self::with_sensors(filter, process, OneSensor(sensor))
    }
}

impl<F: Clone, P, S> SensorFusion<F, P, S> {
    /// Makes a block of a `filter` that holds the belief to start with, a model of the motion, and those of the sensors.
    pub fn with_sensors(filter: F, process: P, sensors: S) -> Self {
        Self {
            initial: filter.clone(),
            filter,
            process,
            sensors,
        }
    }

    /// The filter, for its covariance.
    pub const fn filter(&self) -> &F {
        &self.filter
    }

    /// Predicts, and takes in what there is. It works on a copy, so that a measurement that is refused doesn't leave
    /// the filter with a prediction only.
    fn advance(&mut self, input: &S::Input<P::Input>) -> Result<(F::State, S::Reports), FilterError>
    where
        F: Estimate + Predict<P>,
        P: ProcessModel<F::State>,
        S: Sensors<F>,
    {
        let mut next = self.filter.clone();
        next.predict(&self.process, S::input(input))?;
        let reports = self.sensors.take_in(&mut next, input)?;
        let state = next.estimate()?;
        self.filter = next;
        Ok((state, reports))
    }
}

impl<F, P, S> Block for SensorFusion<F, P, S>
where
    F: Clone + Estimate<State: Copy + Debug> + Predict<P>,
    P: ProcessModel<F::State>,
    S: Sensors<F>,
{
    type Input = S::Input<P::Input>;
    type Output = F::State;
    type Error = FilterError;

    fn step(&mut self, input: Self::Input, _time_step: f64) -> Result<F::State, FilterError> {
        self.advance(&input).map(|(state, _reports)| state)
    }

    fn reset(&mut self) {
        self.filter = self.initial.clone();
    }
}

/// A belief with a covariance that fits on a wire.
pub trait KnownCovariance {
    /// The covariance as a matrix.
    type Matrix: Copy + Debug;

    /// The covariance.
    fn covariance_matrix(&self) -> Self::Matrix;
}

impl<T, X, C> KnownCovariance for Gaussian<X, C>
where
    T: RealField,
    X: Manifold<Scalar = T>,
    C: Covariance<T, X::Dim>,
    DefaultAllocator: Allocator<X::Dim> + Allocator<X::Dim, X::Dim>,
    OMatrix<T, X::Dim, X::Dim>: Copy,
{
    type Matrix = OMatrix<T, X::Dim, X::Dim>;

    fn covariance_matrix(&self) -> Self::Matrix {
        self.covariance().dense()
    }
}

/// What a measurement said that the filter didn't expect. `V` is a vector and `M` a matrix of its size.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Innovation<V, M> {
    /// The measurement less what the filter expected.
    pub value: V,
    /// How far off it can be: the covariance of `value`.
    pub covariance: M,
}

/// What a filter says about its measurements, in a form that fits on a wire.
pub trait Innovations {
    /// That form.
    type Copied: Copy + Debug;

    /// Copies it.
    fn copied(&self) -> Self::Copied;
}

impl<T, M> Innovations for Option<GaussianReport<T, M>>
where
    T: RealField,
    M: DimName,
    DefaultAllocator: Allocator<M> + Allocator<M, M>,
    OVector<T, M>: Copy,
    OMatrix<T, M, M>: Copy,
{
    type Copied = Option<Innovation<OVector<T, M>, OMatrix<T, M, M>>>;

    fn copied(&self) -> Self::Copied {
        self.as_ref().map(|report| Innovation {
            value: *report.innovation(),
            covariance: *report.innovation_covariance(),
        })
    }
}

/// All that a [`DetailedEstimator`] knows after a step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detailed<X, C, I> {
    /// The estimate of the state.
    pub state: X,
    /// How far off it can be.
    pub covariance: C,
    /// What each measurement of this step said that the filter didn't expect: an `Option` for one sensor, and `first`,
    /// `second` and so on for several.
    pub innovation: I,
}

/// An [`Estimator`] or a [`SensorFusion`] with its covariance and its innovations on the wire, for a block that has to know how sure the
/// estimate is, and for a log.
///
/// It works with the Kalman filters of `estimate` that have a mean and a covariance.
///
/// # Examples
///
/// ```
/// use brant::blocks::Block;
/// use brant::strapdownstrapdown::estimate::covariance::Dense;
/// use brant::strapdownstrapdown::estimate::gaussian::Ekf;
/// use brant::strapdownstrapdown::estimate::model::{LinearMeasurement, LinearProcess};
/// use brant::blocks::estimation::{DetailedEstimator, SensorFusion, TwoSensors, TwoSensorsInput};
/// use brant::strapdown::nalgebra::{Matrix1, Vector1};
///
/// // A tank whose level doesn't change, and two gauges. The second is ten times better.
/// let one = Matrix1::new(1.0);
/// let level = LinearProcess::new(one, one, Matrix1::new(0.0))?;
/// let gauges = TwoSensors {
///     first: LinearMeasurement::new(one, Matrix1::new(1.0))?,
///     second: LinearMeasurement::new(one, Matrix1::new(0.01))?,
/// };
/// let filter = Ekf::new(Vector1::new(5.0), Dense::new(Matrix1::new(1.0))?)?;
/// let mut tank = DetailedEstimator(SensorFusion::with_sensors(filter, level, gauges));
///
/// let input = TwoSensorsInput { input: Vector1::zeros(), first: Some(Vector1::new(7.0)), second: None };
/// let known = tank.step(input, 0.1)?;
/// assert_eq!(known.state.x, 6.0);
/// assert!((known.covariance.x - 0.5_f64).abs() < 1e-12);
/// assert_eq!(known.innovation.first.map(|innovation| innovation.value.x), Some(2.0));
/// assert_eq!(known.innovation.second, None);
/// # Ok::<(), brant::strapdownstrapdown::estimate::FilterError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DetailedEstimator<F, P, S>(pub SensorFusion<F, P, S>);

impl<F, P, S> Block for DetailedEstimator<F, P, S>
where
    F: Clone + Estimate<State: Copy + Debug> + Predict<P>,
    F::Belief: KnownCovariance,
    P: ProcessModel<F::State>,
    S: Sensors<F>,
    S::Reports: Innovations,
{
    type Input = S::Input<P::Input>;
    type Output = Detailed<F::State, <F::Belief as KnownCovariance>::Matrix, <S::Reports as Innovations>::Copied>;
    type Error = FilterError;

    fn step(&mut self, input: Self::Input, _time_step: f64) -> Result<Self::Output, FilterError> {
        let (state, reports) = self.0.advance(&input)?;
        Ok(Detailed {
            state,
            covariance: self.0.filter.belief().covariance_matrix(),
            innovation: reports.copied(),
        })
    }

    fn reset(&mut self) {
        self.0.reset();
    }
}

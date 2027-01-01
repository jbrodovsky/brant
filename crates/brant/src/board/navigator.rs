//! The navigation that a config chooses, without a heap.

use serde::{Deserialize, Serialize};
#[cfg(any(feature = "board-rollback", not(target_os = "none")))]
use strapdown::RollbackIns;
use strapdown::estimate::covariance::Dense;
use strapdown::estimate::gaussian::Ekf;
use strapdown::nalgebra::SMatrix;
use strapdown::uom::si::f64::{Length, MagneticFluxDensity};
use strapdown::uom::si::{length, magnetic_flux_density};
use strapdown::{
    Covariance, DelayedHorizonIns, Estimator, FixVelocity, Ins, InsConfig, InsFilter, InsNoise, MeasurementReport,
    NavError, NavSolution, NavState, SensorEvent, SensorSample, StartState,
};

use crate::MeasuredStart;

use crate::board::settings::EstimatorSettings;

// As many steps as the `brant` program stores and stays behind, or the flights would differ.
#[cfg(any(feature = "board-rollback", not(target_os = "none")))]
const ROLLBACK_STEPS: usize = 64;
const DELAY_STEPS: usize = 40;
const WAITING: usize = 32;
/// What the filter is told of the bias of a sensor that it doesn't use, as by the `brant` program: in metres and tesla.
const UNUSED_BARO_BIAS: f64 = 1.0;
const UNUSED_MAG_BIAS: f64 = 1e-6;

/// Which sensors the navigation uses beside the IMU and GNSS.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Sensors {
    /// A barometer.
    pub baro: bool,
    /// A magnetometer.
    pub mag: bool,
    /// An airspeed sensor.
    pub airspeed: bool,
}

/// What the navigation does with measurements that come late.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LateMeasurements {
    /// It goes back in time. That takes some hundred kilobytes, so on a chip it needs the feature `board-rollback`.
    Rollback,
    /// Its filter stays behind.
    DelayedHorizon,
}

/// A filter with this history, which a microcontroller calculates in the time that one step has.
pub(crate) type Delayed<const E: usize, const N: usize> =
    DelayedHorizonIns<Ekf<NavState<f64, E, N>>, f64, E, N, DELAY_STEPS, WAITING>;
/// A filter that goes back in time. It is a few hundred kilobytes large.
#[cfg(any(feature = "board-rollback", not(target_os = "none")))]
pub(crate) type Rollback<const E: usize, const N: usize> =
    RollbackIns<Ekf<NavState<f64, E, N>>, f64, E, N, ROLLBACK_STEPS>;

/// An INS with a history of its own.
pub(crate) trait History<const E: usize, const N: usize>: Estimator + Sized {
    /// One that hasn't any history yet.
    fn beginning(ins: Ins<Ekf<NavState<f64, E, N>>, f64, E, N>) -> Result<Self, NavError>;
}

impl<const E: usize, const N: usize> History<E, N> for Delayed<E, N>
where
    Self: Estimator,
    Ekf<NavState<f64, E, N>>: InsFilter<f64, E, N>,
{
    fn beginning(ins: Ins<Ekf<NavState<f64, E, N>>, f64, E, N>) -> Result<Self, NavError> {
        ins.with_delayed_horizon()
    }
}

#[cfg(any(feature = "board-rollback", not(target_os = "none")))]
impl<const E: usize, const N: usize> History<E, N> for Rollback<E, N>
where
    Self: Estimator,
    Ekf<NavState<f64, E, N>>: InsFilter<f64, E, N>,
{
    fn beginning(ins: Ins<Ekf<NavState<f64, E, N>>, f64, E, N>) -> Result<Self, NavError> {
        Ok(ins.with_rollback())
    }
}

/// An INS that takes in what the config says, as the `brant` program's does.
#[derive(Clone, Debug)]
pub(crate) struct Navigator<I> {
    ins: I,
    uses_baro: bool,
    gnss_scale: f64,
}

impl<I> Navigator<I> {
    /// The navigation of a flight that begins at `start`.
    pub(crate) fn new<const E: usize, const N: usize>(
        settings: &EstimatorSettings,
        start: &MeasuredStart,
    ) -> Result<Self, NavError>
    where
        I: History<E, N>,
        Ekf<NavState<f64, E, N>>: InsFilter<f64, E, N>,
    {
        let state = with_unused_biases(&start.state, settings.sensors);
        let filter = Ekf::new(state.mean(), Dense::new(state.covariance()?)?)?.with_covariance_reset(true);
        let config = settings.in_flight();
        let config = InsConfig {
            noise: InsNoise {
                accel: start.noise.accel,
                gyro: start.noise.gyro,
                ..config.noise
            },
            ..config
        };
        Ok(Self {
            ins: I::beginning(Ins::new(filter, state.time, config)?)?,
            uses_baro: settings.sensors.baro,
            gnss_scale: settings.gnss_scale,
        })
    }
}

/// The start with a deviation for the bias of each sensor that isn't used, because the filter has the state all the same.
fn with_unused_biases(start: &StartState, sensors: Sensors) -> StartState {
    let mut start = *start;
    if !sensors.baro {
        start.sigmas.baro_bias = Length::new::<length::meter>(UNUSED_BARO_BIAS);
    }
    if !sensors.mag {
        start.sigmas.mag_bias = MagneticFluxDensity::new::<magnetic_flux_density::tesla>(UNUSED_MAG_BIAS);
    }
    start
}

/// The `event`, and if it is a fix of GNSS, with its standard deviations times `scale`.
fn with_scaled_fix(event: &SensorEvent, scale: f64) -> SensorEvent {
    let mut event = *event;
    let factor = scale * scale;
    if let SensorSample::Gnss(fix) = &mut event.sample {
        fix.position_covariance = Covariance::from_si(fix.position_covariance.si() * factor);
        match &mut fix.velocity {
            FixVelocity::None => {}
            FixVelocity::Ground { covariance, .. } => *covariance = Covariance::from_si(covariance.si() * factor),
            FixVelocity::Full { covariance, .. } => *covariance = Covariance::from_si(covariance.si() * factor),
        }
    }
    event
}

impl<I: Estimator> Estimator for Navigator<I> {
    fn handle(&mut self, event: &SensorEvent, report: &mut dyn FnMut(MeasurementReport)) -> Result<(), NavError> {
        if matches!(event.sample, SensorSample::Baro(_)) && !self.uses_baro {
            return Ok(());
        }
        self.ins.handle(&with_scaled_fix(event, self.gnss_scale), report)
    }

    fn finish(&mut self, report: &mut dyn FnMut(MeasurementReport)) -> Result<(), NavError> {
        self.ins.finish(report)
    }

    fn lasting_position_error(&self) -> [Length; 3] {
        self.ins.lasting_position_error()
    }

    fn solution(&self) -> NavSolution {
        self.ins.solution()
    }

    fn joint_covariance(&self) -> SMatrix<f64, 9, 9> {
        self.ins.joint_covariance()
    }
}

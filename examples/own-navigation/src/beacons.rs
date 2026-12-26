//! Distances to four beacons as one more measurement in the usual estimator.
//!
//! The estimator fuses them beside GNSS, and goes on with them alone if GNSS is lost.

use std::cell::Cell;

use brant_examples::x500::navigation_config;
use brant_flight::strapdown::estimate::FilterError;
use brant_flight::strapdown::estimate::covariance::Dense;
use brant_flight::strapdown::estimate::gaussian::Ekf;
use brant_flight::strapdown::estimate::model::{GaussianMeasurement, LinearizeMeasurement, MeasurementModel};
use brant_flight::strapdown::nalgebra::{SMatrix, Vector4};
use brant_flight::strapdown::{
    CustomMeasurement, CustomUpdate, Ecef, Estimator, Fused, Ins, MeasurementKind, MeasurementReport, Micros, NavError,
    NavSolution, NavState19, Position, SensorEvent, SensorSample, SourceId, StartState, Vec3,
};

/// The beacons, as a source of positions.
pub const BEACONS: SourceId = SourceId(7);

type State = NavState19<f64>;

// --8<-- [start:model]
/// The distances to four beacons, all measured at once.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Distances {
    /// Where the beacons are.
    pub beacons: [Vec3<Ecef, Position>; 4],
    /// How far away each is, in metres.
    pub distances: [f64; 4],
    /// The standard deviation of each distance, in metres.
    pub sigma: f64,
}

impl MeasurementModel<State> for Distances {
    type Z = Vector4<f64>;
}

impl GaussianMeasurement<State> for Distances {
    fn observe(&self, state: &State) -> Vector4<f64> {
        Vector4::from(self.beacons.map(|beacon| (state.position - beacon).si().norm()))
    }

    fn measurement_noise(&self, _: &State) -> SMatrix<f64, 4, 4> {
        SMatrix::from_diagonal_element(self.sigma * self.sigma)
    }
}

impl LinearizeMeasurement<State> for Distances {
    /// How each distance changes with the 19 states. The first three are the position.
    fn observation_jacobian(&self, state: &State) -> Result<SMatrix<f64, 4, 19>, FilterError> {
        let mut jacobian = SMatrix::<f64, 4, 19>::zeros();
        for (mut row, beacon) in jacobian.row_iter_mut().zip(self.beacons) {
            let away = (state.position - beacon).si().normalize();
            row.fixed_columns_mut::<3>(0).copy_from(&away.transpose());
        }
        Ok(jacobian)
    }
}

impl CustomMeasurement<Ekf<State>, f64> for Distances {
    /// Four distances show the whole position. With this kind, the health checks count them as one. A single distance
    /// would have to be a [`MeasurementKind::Custom`], which shows them nothing.
    fn kind(&self) -> MeasurementKind {
        MeasurementKind::Position(BEACONS)
    }

    fn degrees_of_freedom(&self) -> u8 {
        4
    }

    fn check(&self) -> Result<(), NavError> {
        let is_usable = |distance: &f64| distance.is_finite() && *distance > 0.0;
        if self.distances.iter().all(is_usable) && self.sigma.is_finite() && self.sigma > 0.0 {
            return Ok(());
        }
        Err(NavError::Invalid {
            what: "distances to the beacons",
        })
    }

    fn fuse(&self, update: CustomUpdate<'_, Ekf<State>, f64>) -> Result<Fused, NavError> {
        update.with(self, &Vector4::from(self.distances))
    }
}
// --8<-- [end:model]

// --8<-- [start:wrapper]
/// What the radio measured last, and when. Its driver puts it in, and the estimator takes it out.
pub type Radio = Cell<Option<(Micros, Distances)>>;

/// The usual estimator, which also looks at the radio.
pub struct WithBeacons<'a> {
    ins: Ins<Ekf<State>, f64, 4, 19, Distances>,
    radio: &'a Radio,
}

impl Estimator for WithBeacons<'_> {
    fn handle(&mut self, event: &SensorEvent, report: &mut dyn FnMut(MeasurementReport)) -> Result<(), NavError> {
        if matches!(event.sample, SensorSample::Imu(_))
            && let Some((measured_at, distances)) = self.radio.take()
        {
            // The IMU sample has to come in even if the distances are of no use.
            let used = self.ins.handle_custom(measured_at, distances, report);
            return self.ins.handle(event, report).and(used);
        }
        self.ins.handle(event, report)
    }

    fn solution(&self) -> NavSolution {
        self.ins.solution()
    }

    fn finish(&mut self, report: &mut dyn FnMut(MeasurementReport)) -> Result<(), NavError> {
        self.ins.finish(report)
    }
}
// --8<-- [end:wrapper]

impl<'a> WithBeacons<'a> {
    /// Starts from what the vehicle found out while it stood still.
    ///
    /// # Errors
    ///
    /// Returns a [`NavError`] if the numbers of `start` can't be.
    pub fn new(start: &StartState, radio: &'a Radio) -> Result<Self, NavError> {
        // What the radio heard before is too old.
        radio.set(None);
        let filter = Ekf::new(start.mean(), Dense::new(start.covariance()?)?)?.with_covariance_reset(true);
        Ok(Self {
            ins: Ins::with_custom(filter, start.time, navigation_config())?,
            radio,
        })
    }
}

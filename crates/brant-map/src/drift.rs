//! How far a source of motion drifts, such as wheels.

use strapdown::nalgebra::{Matrix3, Vector3};

use crate::ScanMotion;
use crate::place::{Place, Uncertain};

/// How far it is off after a metre, and its heading after a metre or a turn of one radian, as standard deviations in metres and
/// radians.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Drift {
    pub(crate) position: f64,
    pub(crate) heading: f64,
}

impl Drift {
    /// The covariance after this motion.
    pub(crate) fn covariance(&self, moved: &Place) -> Matrix3<f64> {
        // Even a robot that stands still may tremble by a tenth of a millimetre.
        let way = moved.position.norm() + 1e-6;
        Matrix3::from_diagonal(&Vector3::new(
            self.position * self.position * way,
            self.position * self.position * way,
            self.heading * self.heading * (way + moved.heading.abs()),
        ))
    }

    /// How the robot moved, by the scans and by the source that drifts, which `told` this.
    pub(crate) fn moved(&self, motion: Option<&ScanMotion>, told: &Place) -> Uncertain {
        let drifted = self.covariance(told);
        let Some(motion) = motion else {
            return Uncertain {
                place: *told,
                covariance: drifted,
            };
        };
        // The scans were laid on the walls from where the other source had the robot, and stayed there in a direction of which
        // the walls say nothing.
        let sum = (motion.covariance + drifted).try_inverse().unwrap_or_default();
        let covariance = motion.covariance * sum * drifted;
        Uncertain {
            place: Place::new(&motion.moved),
            covariance: (covariance + covariance.transpose()) / 2.0,
        }
    }
}

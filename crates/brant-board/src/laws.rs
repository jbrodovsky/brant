//! The laws of the autopilot that a config chooses: the path law and the attitude controller.
//!
//! A [`Commander`](brant_flight::Commander) is generic over its parts, so each kind of part is an `enum` that is a part
//! itself. That way there is one program for each vehicle, and not one for each combination.

use brant_flight::orientate::vehicle::path::{
    CourseSetpoint, IntegralLineOfSight, LineOfSight, PathState, PurePursuit, VectorField,
};
use brant_flight::orientate::{Guidance, GuidanceError};
use brant_flight::regulate::geometric::{AttitudeController, AttitudeReference, AttitudeState};
use brant_flight::regulate::{ControlError, Controller};
use brant_flight::{AttitudeLaw, ControlLoop, PidAttitude};
use strapdown::nalgebra::Vector3;
use strapdown::{Body, TorqueVector, Vec3};

/// A path law that was chosen when the program ran.
#[derive(Clone, Copy, Debug)]
pub enum AnyCourseLaw {
    /// A vector field around the path.
    VectorField(VectorField<f64>),
    /// Aims at a point ahead on the path.
    LineOfSight(LineOfSight<f64>),
    /// The same with an integral, against a steady current.
    IntegralLineOfSight(IntegralLineOfSight<f64>),
    /// Aims at a point at a fixed distance from the vehicle.
    PurePursuit(PurePursuit<f64>),
}

impl Guidance for AnyCourseLaw {
    type Scalar = f64;
    type State = PathState<f64>;
    type Setpoint = CourseSetpoint<f64>;

    fn update(&mut self, state: &PathState<f64>, time_step: f64) -> Result<CourseSetpoint<f64>, GuidanceError> {
        match self {
            Self::VectorField(law) => law.update(state, time_step),
            Self::LineOfSight(law) => law.update(state, time_step),
            Self::IntegralLineOfSight(law) => law.update(state, time_step),
            Self::PurePursuit(law) => law.update(state, time_step),
        }
    }

    fn reset(&mut self) {
        match self {
            Self::VectorField(law) => law.reset(),
            Self::LineOfSight(law) => law.reset(),
            Self::IntegralLineOfSight(law) => law.reset(),
            Self::PurePursuit(law) => law.reset(),
        }
    }
}

/// An attitude controller that was chosen when the program ran.
#[derive(Clone, Debug)]
pub enum AnyAttitudeLaw {
    /// On the whole attitude at once.
    Geometric(AttitudeController<f64>),
    /// Three PIDs.
    Pid(PidAttitude),
}

impl Controller for AnyAttitudeLaw {
    type Scalar = f64;
    type Setpoint = AttitudeReference<f64>;
    type Measurement = AttitudeState<f64>;
    type Output = Vector3<f64>;

    fn update(
        &mut self,
        setpoint: &AttitudeReference<f64>,
        measurement: &AttitudeState<f64>,
        time_step: f64,
    ) -> Result<Vector3<f64>, ControlError> {
        match self {
            Self::Geometric(law) => law.update(setpoint, measurement, time_step),
            Self::Pid(law) => law.update(setpoint, measurement, time_step),
        }
    }

    fn reset(&mut self) {
        match self {
            Self::Geometric(law) => law.reset(),
            Self::Pid(law) => law.reset(),
        }
    }
}

impl AttitudeLaw for AnyAttitudeLaw {
    fn hold_integrals(&mut self, missing: &Vec3<Body, TorqueVector>) {
        match self {
            Self::Geometric(law) => law.hold_integrals(missing),
            Self::Pid(law) => law.hold_integrals(missing),
        }
    }

    fn each_loop(&self, see: &mut dyn FnMut(ControlLoop<'_>)) {
        match self {
            Self::Geometric(law) => AttitudeLaw::each_loop(law, see),
            Self::Pid(law) => AttitudeLaw::each_loop(law, see),
        }
    }
}

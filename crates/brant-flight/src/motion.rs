//! What control goes by between a vehicle's command and its actuators, for every kind of vehicle.
//!
//! An aircraft leans to get where it should, and a boat or a rover turns its nose there. So a [`Vehicle`] says which
//! [`Motion`] it needs, and a [`MotionLaw`] turns that into a demand on its actuators:
//!
//! | Kind of vehicle | [`Motion`] | Its [`Demand`](Motion::Demand) | [`MotionLaw`] |
//! |---|---|---|---|
//! | Aircraft | [`AttitudeThrust`] | [`TorqueThrust`](crate::TorqueThrust) | any [`AttitudeLaw`] |
//! | On the water or on the ground, pushed by a force | [`HeadingSpeed`] | [`YawThrust`](crate::YawThrust) | [`PidSteering`] |
//! | On wheels that hold their own speed | [`WheelMotion`] | [`SpeedTurn`](crate::SpeedTurn) | [`TurnToHeading`] |
//!
//! None has fields that only another kind needs. A law for the wrong kind of vehicle doesn't compile.
//!
//! A vehicle that fits no row can bring a [`Motion`] of its own, with a law for it.
//!
//! [`HeadingSpeed`]: crate::HeadingSpeed
//! [`PidSteering`]: crate::PidSteering
//! [`TurnToHeading`]: crate::TurnToHeading
//! [`Vehicle`]: crate::Vehicle
//! [`WheelMotion`]: crate::WheelMotion

use core::fmt::Debug;

use strapdown::uom::si::f64::Time;

use crate::{AttitudeLaw, AttitudeThrust, ControlFault, ControlLoop, FlightState, torque_and_thrust};

/// The motion that a vehicle needs to follow its command, such as an attitude and a thrust. The [module](self) says
/// which there are.
pub trait Motion: Copy + Debug {
    /// What the actuators should give for it.
    type Demand: Copy + Debug;
    /// The part of a [`Demand`](Self::Demand) that the actuators couldn't give, as far as a [`MotionLaw`] has to know.
    type Missing;

    /// The same motion for a vehicle that has got no newer one, and has to stay with this. So it doesn't turn any
    /// further than this says.
    #[must_use]
    fn held(self) -> Self;

    /// A `demand` that pushes the vehicle as this one does, but doesn't turn it any more. That is for the time in which
    /// nobody knows how it moves. A vehicle that can stand still without harm stops instead.
    #[must_use]
    fn without_turning(demand: &Self::Demand) -> Self::Demand;
}

/// Turns the [`Motion`] `M` that a vehicle needs into a demand on its actuators.
///
/// Every [`AttitudeLaw`] is one for [`AttitudeThrust`]. So write that one for an aircraft, and this one for a vehicle
/// with another motion.
#[diagnostic::on_unimplemented(
    message = "`{Self}` is no control law for a vehicle that needs `{M}`",
    note = "an aircraft needs an `AttitudeLaw`, and a boat or a rover a `MotionLaw<HeadingSpeed>` such as `PidSteering`, \
            or `TurnToHeading` if its wheels hold their own speed"
)]
pub trait MotionLaw<M: Motion> {
    /// What the actuators should give so that the vehicle, which moves as `now` says, gets the `wanted` motion.
    /// `elapsed` is the time since the last call.
    ///
    /// # Errors
    ///
    /// Returns a [`ControlFault`] if its input can't be used. The law is then as it was before the call.
    fn demand(&mut self, wanted: &M, now: &FlightState, elapsed: Time) -> Result<M::Demand, ControlFault>;

    /// Takes down what is `missing` of the demand, so that no integral asks for still more of it in the next call. The
    /// autopilot calls this after each allocation, also when nothing is missing.
    fn note_missing(&mut self, missing: &M::Missing);

    /// Forgets everything, as for a new flight.
    fn start_afresh(&mut self);

    /// Shows `see` the control loops of the law for a viewer. By default, that is one that isn't a diagram.
    fn each_loop(&self, see: &mut dyn FnMut(ControlLoop<'_>)) {
        see(ControlLoop::undrawn("steering"));
    }
}

impl<L: AttitudeLaw> MotionLaw<AttitudeThrust> for L {
    fn demand(
        &mut self,
        wanted: &AttitudeThrust,
        now: &FlightState,
        elapsed: Time,
    ) -> Result<<AttitudeThrust as Motion>::Demand, ControlFault> {
        torque_and_thrust(self, wanted, now, elapsed)
    }

    fn note_missing(&mut self, missing: &<AttitudeThrust as Motion>::Missing) {
        self.hold_integrals(missing);
    }

    fn start_afresh(&mut self) {
        self.reset();
    }

    fn each_loop(&self, see: &mut dyn FnMut(ControlLoop<'_>)) {
        AttitudeLaw::each_loop(self, see);
    }
}

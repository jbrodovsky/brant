//! What every class of vehicle does for the autopilot, and what an aircraft exchanges with its attitude controller.

use strapdown::uom::si::f64::{AngularVelocity, Force, Length, Time, Velocity};
use strapdown::{AngularRate, Body, Ltp, Rot, TorqueVector, Vec3};

use crate::{ControlFault, ControlLoop, FlightState, Motion};

/// How much of the course rate that a vehicle can fly a path gets. See [`Vehicle::max_course_rate`].
pub(crate) const PART_OF_COURSE_RATE: f64 = 0.8;

/// The attitude and thrust that an aircraft needs to follow its command.
///
/// Every class of aircraft can fly this, so the same attitude controllers work for all of them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AttitudeThrust {
    /// The wanted attitude.
    ///
    /// A vehicle that has no heading of its own to want, such as a fixed-wing, puts in the heading that it has now.
    /// With any other, the controller would steer the heading with the rudder.
    pub attitude: Rot<Body, Ltp>,
    /// How fast the wanted attitude itself turns, along the body axes that the vehicle has when it is in that
    /// attitude.
    pub rate: Vec3<Body, AngularRate>,
    /// The force along the vehicle's own thrust axis, positive in the direction in which the vehicle pushes
    /// itself: up for a multirotor, forward for a fixed-wing.
    pub thrust: Force,
}

/// The torque and thrust that the actuators should give.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TorqueThrust {
    /// The torque about the centre of mass.
    pub torque: Vec3<Body, TorqueVector>,
    /// The force along the vehicle's own thrust axis, with the sign that [`AttitudeThrust::thrust`] has.
    pub thrust: Force,
}

impl Motion for AttitudeThrust {
    type Demand = TorqueThrust;
    /// Only the torque. Thrust that is missing isn't reported, because only the vehicle's own integrals depend on it.
    type Missing = Vec3<Body, TorqueVector>;

    fn held(self) -> Self {
        // The rate was that of the way from one attitude to the next, and this one stays.
        Self {
            rate: Vec3::zeros(),
            ..self
        }
    }

    fn without_turning(demand: &TorqueThrust) -> TorqueThrust {
        TorqueThrust {
            torque: Vec3::zeros(),
            ..*demand
        }
    }
}

/// Settings of the actuators, and what they leave undone. `A` is what the actuators are set to, and `M` is the
/// [`Missing`](Motion::Missing) of the vehicle's motion: for an aircraft, a torque.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Allocated<A, M = Vec3<Body, TorqueVector>> {
    /// The settings.
    pub actuators: A,
    /// What was asked for, minus what the settings give.
    ///
    /// Each axis is zero unless an actuator at its limit, or the lack of one, keeps a part of the demand that matters
    /// from being met. Report a rest that is too small to matter as zero, on each axis for itself and whether or not
    /// an actuator is at its limit. An allocation that weighs one axis against another, or effort against the demand,
    /// always leaves such rests: when it gives up yaw, a little of roll and pitch is missing too. The attitude
    /// controller stops an integral for as long as anything is missing on its axis, so a rest that stays would stop it
    /// for good.
    pub missing: M,
}

/// A class of vehicle: how it follows a command, and which actuators it has.
///
/// The autopilot calls [`motion`](Self::motion) and then [`allocate`](Self::allocate), with a control law between them:
/// any [`MotionLaw`](crate::MotionLaw) for the vehicle's [`Motion`](Self::Motion) turns the result of the first into the
/// argument of the second. What the second reports as missing then goes back to the law. For an aircraft, that is any
/// [`AttitudeLaw`](crate::AttitudeLaw).
///
/// # How often to call them
///
/// **The vehicles of this crate are tested with [`motion`](Self::motion) 50 times per second, and the attitude law and
/// [`allocate`](Self::allocate) 250 times per second.** An [`Autopilot`](crate::Autopilot) does that with an IMU at 250 Hz
/// and [`samples_per_command`](crate::AutopilotConfig::samples_per_command) of 5. Nothing refuses other rates, and nobody has
/// tried how slow is too slow. `elapsed` must be the true time between two calls: with a wrong one, the integrals and the turn
/// rates are wrong by the same factor.
///
/// # Examples
///
/// An airship with one propeller on each side, which can only turn to a heading and push. Its propellers are
/// taken to have no limit. An [`Autopilot`](crate::Autopilot) can fly it along legs, because its command can be made
/// [from a path](crate::FromPath). This crate's tests fly this very code, with each path law and in wind:
///
/// ```
#[doc = include_str!("../tests/closed_loop/airship.rs")]
/// ```
///
/// [`HeadingSpeed`](crate::HeadingSpeed) has the same for a boat.
pub trait Vehicle {
    /// What this class of vehicle can follow.
    type Command;
    /// What it needs to follow its command: an [`AttitudeThrust`] for an aircraft, and a
    /// [`HeadingSpeed`](crate::HeadingSpeed) for a vehicle on the water or on the ground.
    type Motion: Motion;
    /// The settings of its actuators.
    type Actuators: Copy;

    /// The motion with which the vehicle follows `command`. `elapsed` is the time since the last
    /// call.
    ///
    /// # Errors
    ///
    /// Returns a [`ControlFault`] if the command or the state cannot be used. The vehicle is then as it was before
    /// the call.
    fn motion(
        &mut self,
        command: &Self::Command,
        now: &FlightState,
        elapsed: Time,
    ) -> Result<Self::Motion, ControlFault>;

    /// The settings of the actuators that come closest to `demand`.
    ///
    /// # Errors
    ///
    /// Returns a [`ControlFault`] if the demand or the state cannot be used. The vehicle is then as it was before
    /// the call.
    fn allocate(
        &mut self,
        demand: &<Self::Motion as Motion>::Demand,
        now: &FlightState,
    ) -> Result<Allocated<Self::Actuators, <Self::Motion as Motion>::Missing>, ControlFault>;

    /// How fast a path may turn the vehicle's course while it flies at `speed` and at this `height`, in still air. The
    /// speed is the one of its legs: over the ground for a multirotor, and through the air for a fixed-wing. The height
    /// is that of the highest point of a leg, because the air is thinnest there and carries a wing the least.
    ///
    /// This should be about 20 % less than what the vehicle can do. The rest is what brings it back to its leg, and
    /// [`PathFollower::start`](crate::PathFollower::start) says what happens without it. A vehicle that can turn on the
    /// spot may answer with infinity. At a speed of zero or less, the answer doesn't matter: no leg is flown like that.
    ///
    /// # Errors
    ///
    /// Returns a [`ControlFault`] if the vehicle can't say what it can do at this `height`.
    fn max_course_rate(&self, speed: Velocity, height: Length) -> Result<AngularVelocity, ControlFault>;

    /// Says whether the vehicle can use the [`dynamic_pressure`](FlightState::dynamic_pressure) of this state. The
    /// answer goes into [`Status::airspeed`](crate::Status::airspeed) and changes nothing else.
    ///
    /// A vehicle that flies by its airspeed says here when it has to do without. Any other keeps this default, which is
    /// always content. **A type that wraps another vehicle must pass this on to it**, or the failure doesn't show.
    ///
    /// # Errors
    ///
    /// - [`ControlFault::AirspeedMissing`] without a reading.
    /// - [`ControlFault::AirspeedNotBelieved`] with one that the vehicle ignores.
    fn check_airspeed(&self, _now: &FlightState) -> Result<(), ControlFault> {
        Ok(())
    }

    /// Shows `see` the control loops with which the vehicle finds its [`motion`](Self::motion), for a viewer.
    ///
    /// By default, that is one that isn't a diagram. **A type that wraps another vehicle must
    /// pass this on to it**, or nobody sees the diagrams of that one.
    fn each_loop(&self, see: &mut dyn FnMut(ControlLoop<'_>)) {
        see(ControlLoop::undrawn("motion"));
    }
}

//! Attitude control: from a wanted attitude to a torque.
//!
//! These two controllers can be swapped for each other, and for any other [`AttitudeLaw`]:
//!
//! | Controller | Needs | A steady torque, as of a weight that is off centre |
//! |---|---|---|
//! | [`AttitudeController`] | the inertia | leaves it tilted |
//! | [`PidAttitude`] | a PID for each axis | is cancelled, over time |
//!
//! Both turn the shortest way to the wanted attitude. From exactly half a turn off, no way is the shortest, and
//! they can hang there.

use brant_blocks::control::Inhibited;
use brant_blocks::{Atomic, Block, diagram};
use regulate::geometric::{AttitudeController, AttitudeReference, AttitudeState, attitude_error};
use regulate::limits::Saturation;
use regulate::pid::Pid;
use regulate::{ControlError, Controller, OutputLimits};
use strapdown::nalgebra::{Matrix3, Vector3};
use strapdown::uom::si::f64::Time;
use strapdown::uom::si::time;
use strapdown::{Body, TorqueVector, Vec3};

use crate::fault::time_step_error;
use crate::{AttitudeThrust, ControlFault, ControlLoop, FlightState, TorqueThrust};

/// A `regulate` controller from an attitude to a torque.
///
/// The controller works in SI units: [`torque_and_thrust`] calls it with values that have their units in the type.
/// One without integrals needs nothing beyond [`Controller`], so its `impl AttitudeLaw` is empty.
///
/// # Examples
///
/// A spring that pulls the vehicle to the wanted attitude, and a damper:
///
/// ```
/// use brant_flight::AttitudeLaw;
/// use brant_flight::regulate::geometric::{AttitudeReference, AttitudeState, attitude_error};
/// use brant_flight::regulate::{ControlError, Controller};
/// use brant_flight::strapdown::nalgebra::{UnitQuaternion, Vector3};
///
/// struct SpringAndDamper {
///     /// In N m for each rad.
///     spring: f64,
///     /// In N m for each rad/s.
///     damper: f64,
/// }
///
/// impl Controller for SpringAndDamper {
///     type Scalar = f64;
///     type Setpoint = AttitudeReference<f64>;
///     type Measurement = AttitudeState<f64>;
///     type Output = Vector3<f64>;
///
///     fn update(
///         &mut self,
///         wanted: &AttitudeReference<f64>,
///         now: &AttitudeState<f64>,
///         _time_step: f64,
///     ) -> Result<Vector3<f64>, ControlError> {
///         let error = attitude_error(&wanted.attitude, &now.attitude);
///         Ok(-self.spring * error - self.damper * now.angular_velocity)
///     }
///
///     fn reset(&mut self) {}
/// }
///
/// impl AttitudeLaw for SpringAndDamper {}
///
/// // The vehicle is level, and should roll to the right.
/// let level = AttitudeState {
///     attitude: UnitQuaternion::identity(),
///     angular_velocity: Vector3::zeros(),
/// };
/// let banked = AttitudeReference {
///     attitude: UnitQuaternion::from_euler_angles(0.1, 0.0, 0.0),
///     angular_velocity: Vector3::zeros(),
///     angular_acceleration: Vector3::zeros(),
/// };
/// let torque = SpringAndDamper { spring: 2.0, damper: 0.3 }.update(&banked, &level, 0.004)?;
/// assert!((torque.x - 2.0 * 0.1_f64.sin()).abs() < 1e-12);
/// # Ok::<(), ControlError>(())
/// ```
pub trait AttitudeLaw:
    Controller<Scalar = f64, Setpoint = AttitudeReference<f64>, Measurement = AttitudeState<f64>, Output = Vector3<f64>>
{
    /// Stops the integrals that would ask for still more of the torque that is `missing`: the one that the controller
    /// asked for, minus the one that the actuators give. Call this after each allocation, also when nothing is missing.
    ///
    /// Otherwise the integrals grow for as long as the actuators are at their limits, and the vehicle turns too far
    /// afterwards. This counts for the next update only. Without integrals there is nothing to do, and that is the
    /// default.
    fn hold_integrals(&mut self, _missing: &Vec3<Body, TorqueVector>) {}

    /// Shows `see` the control loops of the law for a viewer. By default, that is one that isn't a diagram.
    fn each_loop(&self, see: &mut dyn FnMut(ControlLoop<'_>)) {
        see(ControlLoop::undrawn("attitude"));
    }
}

impl AttitudeLaw for AttitudeController<f64> {}

impl AttitudeLaw for PidAttitude {
    fn hold_integrals(&mut self, missing: &Vec3<Body, TorqueVector>) {
        self.missing = *missing.si();
    }

    fn each_loop(&self, see: &mut dyn FnMut(ControlLoop<'_>)) {
        see(ControlLoop::drawn("attitude", &self.loops.0));
    }
}

/// The torque with which `law` brings the vehicle from where it is `now` to the `wanted` attitude, together
/// with the wanted thrust. `elapsed` is the time since the last call.
///
/// The laws are tested with [250 calls per second](crate::Vehicle#how-often-to-call-them).
///
/// Once the vehicle has allocated them to its actuators, tell the law what is missing with
/// [`AttitudeLaw::hold_integrals`].
///
/// # Errors
///
/// Returns a [`ControlFault::Control`] if `law` refuses its input: a number that is not finite, or a time that
/// is not positive.
pub fn torque_and_thrust(
    law: &mut impl AttitudeLaw,
    wanted: &AttitudeThrust,
    now: &FlightState,
    elapsed: Time,
) -> Result<TorqueThrust, ControlFault> {
    let setpoint = AttitudeReference {
        attitude: *wanted.attitude.raw(),
        angular_velocity: *wanted.rate.si(),
        angular_acceleration: Vector3::zeros(),
    };
    let measurement = AttitudeState {
        attitude: *now.attitude.raw(),
        angular_velocity: *now.rate.si(),
    };
    let torque = law.update(&setpoint, &measurement, elapsed.get::<time::second>())?;
    Ok(TorqueThrust {
        torque: Vec3::from_si(torque),
        thrust: wanted.thrust,
    })
}

/// The limits that the controllers of `regulate` take, for a torque of up to `max_torque` about each body axis,
/// either way.
///
/// # Errors
///
/// Returns [`ControlError::NonFinite`] if a component is a NaN or an infinity, and
/// [`ControlError::InvalidParameter`] if one is not positive.
pub fn torque_limits(max_torque: Vec3<Body, TorqueVector>) -> Result<[OutputLimits<f64>; 3], ControlError> {
    let max = max_torque.si();
    Ok([
        OutputLimits::symmetric(max.x)?,
        OutputLimits::symmetric(max.y)?,
        OutputLimits::symmetric(max.z)?,
    ])
}

// --8<-- [start:diagram]
diagram! {
    /// From a wanted attitude to a torque: one PID for the rate about each body axis.
    #[derive(Debug, Clone, Copy, PartialEq)]
    struct AttitudeLoops {
        input wanted: AttitudeReference<f64>;
        input now: AttitudeState<f64>;
        /// The torque that the actuators couldn't give in the step before, in N m.
        input missing: Vector3<f64>;
        /// In N m.
        output torque: Vector3<f64>;

        parameter time_constant: Time;

        function rate: rate_back(wanted: AttitudeReference<f64>, now: AttitudeState<f64>, time: Time) -> Vector3<f64>;
        function roll_limit: beyond(missing: f64) -> Saturation;
        function pitch_limit: beyond(missing: f64) -> Saturation;
        function yaw_limit: beyond(missing: f64) -> Saturation;
        block roll: Inhibited<Pid<f64>>;
        block pitch: Inhibited<Pid<f64>>;
        block yaw: Inhibited<Pid<f64>>;
        function axes: Vector3::new(roll: f64, pitch: f64, yaw: f64) -> Vector3<f64>;

        wire wanted -> rate.wanted;
        wire now -> rate.now;
        wire time_constant -> rate.time;

        wire rate.x -> roll.setpoint;
        wire rate.y -> pitch.setpoint;
        wire rate.z -> yaw.setpoint;
        wire now.angular_velocity.x -> roll.measurement;
        wire now.angular_velocity.y -> pitch.measurement;
        wire now.angular_velocity.z -> yaw.measurement;
        wire missing.x -> roll_limit -> roll.saturation;
        wire missing.y -> pitch_limit -> pitch.saturation;
        wire missing.z -> yaw_limit -> yaw.saturation;

        wire roll -> axes.roll;
        wire pitch -> axes.pitch;
        wire yaw -> axes.yaw;
        wire axes -> torque;
    }
}

/// How fast the vehicle should turn, in rad/s along its own axes, to be in the wanted attitude after about this time.
fn rate_back(wanted: AttitudeReference<f64>, now: AttitudeState<f64>, time: Time) -> Vector3<f64> {
    let error = attitude_error(&wanted.attitude, &now.attitude);
    // The setpoint's rate is along the setpoint's own axes, and the vehicle turns about others.
    let setpoint_rate = now.attitude.inverse() * (wanted.attitude * wanted.angular_velocity);
    setpoint_rate - error / time.get::<time::second>()
}
// --8<-- [end:diagram]

/// The way in which an integral must not grow: `Upper` if its controller asked for more than it got, and `Lower` if it
/// asked for less.
pub(crate) fn beyond(missing: f64) -> Saturation {
    Saturation::from_commands(missing, 0.0)
}

/// The gains of an attitude controller, about all three axes.
///
/// Both controllers have the first two: for [`PidAttitude`], the rate gain over the attitude gain is its time constant.
/// Only the PIDs have the third.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AttitudeTuning {
    /// How much torque each radian of an attitude error asks for, in N m/rad.
    pub attitude: f64,
    /// How much torque each rad/s of a wrong rate asks for, in N m s/rad.
    pub rate: f64,
    /// How fast the torque grows for each rad/s of a wrong rate, in N m/rad. Zero leaves out the integral.
    pub integral: f64,
}

impl AttitudeTuning {
    /// The least [damping](Self::damping) that a vehicle needs if nothing but its controller damps it.
    ///
    /// In simulated flights of an x500, everything from 0.4 up stays on its way, and at 0.3 some gains make it swing until it falls.
    pub const LEAST_DAMPING: f64 = 0.4;

    /// The least [gain](Self::attitude) that [`Self::check`] lets a vehicle have, in N m/rad.
    pub fn least_attitude(inertia_kg_m2: &Matrix3<f64>, response: Time) -> f64 {
        let needed = 2.0 / response.get::<time::second>();
        needed * needed * inertia_kg_m2.m11.max(inertia_kg_m2.m22)
    }

    /// How well the controller damps roll and pitch, the worse of the two: 1 is as quick as it can be without swinging over, and at 0 it
    /// swings for ever.
    ///
    /// The integral takes some of it away. With the inertia `J` and the gains `attitude`, `rate` and `integral`, it is
    ///
    /// ```text
    /// stiffness = attitude + integral
    /// damper = rate - J * attitude * integral / (rate * stiffness)
    /// damping = damper / (2 * sqrt(J * stiffness))
    /// ```
    ///
    /// That leaves out what the air damps, and how slowly the motors follow.
    pub fn damping(&self, inertia_kg_m2: &Matrix3<f64>) -> f64 {
        let stiffness = self.attitude + self.integral;
        let about = |inertia: f64| {
            let lost = inertia * self.attitude * self.integral / (self.rate * stiffness);
            (self.rate - lost) / (2.0 * libm::sqrt(inertia * stiffness))
        };
        about(inertia_kg_m2.m11).min(about(inertia_kg_m2.m22))
    }

    /// Refuses gains with which a vehicle of this `inertia` would swing, because its controller [damps](Self::damping) it by less than
    /// [`Self::LEAST_DAMPING`].
    ///
    /// This is for a multirotor. The air damps an aircraft with wings, so that one flies with less.
    ///
    /// # Errors
    ///
    /// Returns a [`ControlFault::Setting`] that names the gain that can't work.
    pub fn check_damping(&self, inertia_kg_m2: &Matrix3<f64>) -> Result<(), ControlFault> {
        // Written so that a NaN is refused, too.
        if self.damping(inertia_kg_m2) >= Self::LEAST_DAMPING {
            Ok(())
        } else {
            Err(ControlFault::Setting(
                "the rate gain is too low for the attitude gain and the integral gain",
            ))
        }
    }

    /// Refuses gains with which the attitude follows too slowly for a vehicle of this `inertia` that should get to its velocity,
    /// or to its course, in the time `response`.
    ///
    /// The vehicle has to tilt before it can move. For roll and for pitch, it takes
    ///
    /// ```text
    /// attitude gain / inertia >= (2 / response)^2
    /// ```
    ///
    /// This is only about how stiff the controller is. [`Self::check_damping`] says whether it damps, too. Neither knows of the air: it
    /// holds the nose of an aircraft with wings, so gains just above this bound can still be too weak for one.
    ///
    /// # Errors
    ///
    /// Returns a [`ControlFault::Setting`] that names the gain that can't work: one that isn't finite, isn't more than zero, or is
    /// below this bound.
    pub fn check(&self, inertia_kg_m2: &Matrix3<f64>, response: Time) -> Result<(), ControlFault> {
        let is_positive = |number: f64| number.is_finite() && number > 0.0;
        if !is_positive(self.attitude) {
            return Err(ControlFault::Setting("the attitude gain isn't a positive number"));
        }
        if !is_positive(self.rate) {
            return Err(ControlFault::Setting("the rate gain isn't a positive number"));
        }
        if !self.integral.is_finite() || self.integral < 0.0 {
            return Err(ControlFault::Setting(
                "the integral gain is below zero, or isn't a number",
            ));
        }
        // The margin is for rounding errors.
        if self.attitude < Self::least_attitude(inertia_kg_m2, response) * (1.0 - 1e-9) {
            return Err(ControlFault::Setting(
                "the attitude gain is too low for how quickly the vehicle should respond",
            ));
        }
        Ok(())
    }
}

/// Attitude control with three of `regulate`'s [`Pid`] controllers, one for the rate about each body axis.
///
/// The attitude error says how fast the vehicle should turn back, and the controllers make the torques that give
/// it that rate. The error is that of [`attitude_error`]: the sine of the angle that is left, so it is largest at
/// 90 degrees and gets smaller again beyond.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PidAttitude {
    loops: Atomic<AttitudeLoops>,
    /// The torque that the actuators couldn't give since the last update, in N m.
    missing: Vector3<f64>,
}

impl PidAttitude {
    /// How it is wired, as a flowchart in the language of [Mermaid](https://mermaid.js.org).
    pub const DIAGRAM: &'static str = AttitudeLoops::MERMAID;

    /// The controller that asks for a rate of the attitude error divided by `time_constant`, so that a small error
    /// shrinks to about a third in that time.
    ///
    /// `rate` has the controllers from a rate in rad/s to a torque in N m, about the forward, right and down axis.
    /// [`torque_limits`] gives their limits. `regulate`'s builder, [`Pid::builder`], also sets the filter of the
    /// derivative and how they keep from winding up at those limits.
    ///
    /// # Errors
    ///
    /// Returns [`ControlError::NonFinite`] if the time constant is a NaN or an infinity, and
    /// [`ControlError::InvalidParameter`] if it is not positive.
    pub fn new(time_constant: Time, rate: [Pid<f64>; 3]) -> Result<Self, ControlError> {
        let seconds = time_constant.get::<time::second>();
        if !seconds.is_finite() {
            return Err(ControlError::NonFinite);
        }
        if seconds <= 0.0 {
            return Err(ControlError::InvalidParameter);
        }
        let [roll, pitch, yaw] = rate.map(Inhibited);
        Ok(Self {
            loops: Atomic(AttitudeLoops::new(AttitudeLoopsBlocks {
                time_constant,
                roll,
                pitch,
                yaw,
            })),
            missing: Vector3::zeros(),
        })
    }
}

impl Controller for PidAttitude {
    type Scalar = f64;
    type Setpoint = AttitudeReference<f64>;
    type Measurement = AttitudeState<f64>;
    type Output = Vector3<f64>;

    /// The angular acceleration of the setpoint is not used.
    fn update(
        &mut self,
        setpoint: &AttitudeReference<f64>,
        measurement: &AttitudeState<f64>,
        time_step: f64,
    ) -> Result<Vector3<f64>, ControlError> {
        let input = AttitudeLoopsInput {
            wanted: *setpoint,
            now: *measurement,
            missing: self.missing,
        };
        let torque = self.loops.step(input, time_step).map_err(|error| match error {
            AttitudeLoopsError::TimeStep => time_step_error(time_step),
            AttitudeLoopsError::Roll(error) | AttitudeLoopsError::Pitch(error) | AttitudeLoopsError::Yaw(error) => {
                error
            }
        })?;
        // A hold counts for one update only.
        self.missing = Vector3::zeros();
        Ok(torque)
    }

    fn reset(&mut self) {
        self.loops.reset();
        self.missing = Vector3::zeros();
    }
}

#[cfg(test)]
mod tests {
    use super::{AttitudeLaw, PidAttitude, torque_and_thrust, torque_limits};
    use crate::{AttitudeThrust, ControlFault, FlightState};
    use regulate::geometric::{AttitudeController, AttitudeGains, AttitudeReference, AttitudeState};
    use regulate::pid::{Gains, Pid};
    use regulate::{ControlError, Controller, OutputLimits};
    use strapdown::nalgebra::{Matrix3, UnitQuaternion, Vector3};
    use strapdown::uom::si::f64::{Force, Length, Time};
    use strapdown::uom::si::{force, length, time, torque};
    use strapdown::{Body, Micros, Rot, TorqueVector, Vec3};

    fn seconds(number: f64) -> Time {
        Time::new::<time::second>(number)
    }

    fn newton_meters(roll: f64, pitch: f64, yaw: f64) -> Vec3<Body, TorqueVector> {
        Vec3::forward_right_down::<torque::newton_meter>(roll, pitch, yaw)
    }

    fn rate_controller(proportional: f64, integral: f64, max_torque: f64) -> Pid<f64> {
        let gains = Gains::parallel(proportional, integral, 0.0).unwrap();
        Pid::new(gains, OutputLimits::symmetric(max_torque).unwrap())
    }

    fn pid(proportional: f64, integral: f64) -> PidAttitude {
        PidAttitude::new(seconds(0.5), [rate_controller(proportional, integral, 100.0); 3]).unwrap()
    }

    fn level() -> AttitudeReference<f64> {
        AttitudeReference::constant(UnitQuaternion::identity())
    }

    /// At rest in an attitude that is off level about all three axes.
    fn tilted() -> AttitudeState<f64> {
        AttitudeState {
            attitude: UnitQuaternion::from_euler_angles(0.1, -0.2, 0.3),
            angular_velocity: Vector3::zeros(),
        }
    }

    /// The two laws differ by the integral and by terms that are zero at rest.
    #[test]
    fn at_rest_and_without_an_integral_it_is_the_geometric_law() {
        let gains = AttitudeGains {
            // The proportional gain of 0.7, over the time constant of 0.5 s.
            attitude: 1.4,
            rate: 0.7,
        };
        let limits = torque_limits(newton_meters(100.0, 100.0, 100.0)).unwrap();
        let mut geometric = AttitudeController::new(gains, Matrix3::identity(), limits).unwrap();
        for (roll, pitch, heading) in [(0.0, 0.0, 1.6), (0.5, -0.4, 2.5), (-1.0, 0.8, -2.0)] {
            let state = AttitudeState {
                attitude: UnitQuaternion::from_euler_angles(roll, pitch, heading),
                angular_velocity: Vector3::zeros(),
            };
            let setpoint = AttitudeReference {
                angular_velocity: Vector3::new(0.2, -0.3, 0.4),
                ..level()
            };
            let expected = geometric.update(&setpoint, &state, 0.01).unwrap();
            let torque = pid(0.7, 0.0).update(&setpoint, &state, 0.01).unwrap();
            assert!((torque - expected).amax() < 1e-14, "{torque:?} and not {expected:?}");
        }
    }

    #[test]
    fn each_axis_has_its_own_controller() {
        let rate = [(1.0, 10.0), (2.0, 10.0), (3.0, 0.5)].map(|(gain, max)| rate_controller(gain, 0.0, max));
        let mut law = PidAttitude::new(seconds(1.0), rate).unwrap();
        let turning = AttitudeState {
            attitude: UnitQuaternion::identity(),
            angular_velocity: Vector3::new(1.0, 1.0, 1.0),
        };
        let torque = law.update(&level(), &turning, 0.01).unwrap();
        assert_eq!(torque, Vector3::new(-1.0, -2.0, -0.5));
    }

    #[test]
    fn an_error_changes_nothing() {
        let mut law = pid(1.0, 1.0);
        law.update(&level(), &tilted(), 0.01).unwrap();
        let before = law;
        // Roll and pitch can be used. The yaw rate cannot, and it comes last.
        let mut bad = tilted();
        bad.angular_velocity.z = f64::NAN;
        assert_eq!(law.update(&level(), &bad, 0.01), Err(ControlError::NonFinite));
        assert_eq!(
            law.update(&level(), &tilted(), 0.0),
            Err(ControlError::InvalidParameter)
        );
        assert_eq!(law, before);
    }

    #[test]
    fn a_reset_forgets_the_integral() {
        let mut law = pid(1.0, 1.0);
        law.update(&level(), &tilted(), 0.01).unwrap();
        assert_ne!(law, pid(1.0, 1.0));
        law.reset();
        assert_eq!(law, pid(1.0, 1.0));
    }

    #[test]
    fn time_constants_and_torques_that_are_not_positive_are_refused() {
        let with_time = |time| PidAttitude::new(seconds(time), [rate_controller(1.0, 0.0, 1.0); 3]).err();
        let with_torque = |max_yaw| torque_limits(newton_meters(1.0, 1.0, max_yaw)).err();
        assert_eq!((with_time(0.5), with_torque(1.0)), (None, None));
        for bad in [f64::NAN, f64::INFINITY] {
            assert_eq!(with_time(bad), Some(ControlError::NonFinite));
            assert_eq!(with_torque(bad), Some(ControlError::NonFinite));
        }
        for bad in [0.0, -1.0] {
            assert_eq!(with_time(bad), Some(ControlError::InvalidParameter));
            assert_eq!(with_torque(bad), Some(ControlError::InvalidParameter));
        }
    }

    /// The torque of `law`, which has an integral of 1 N m per rad and nothing else, after 0.01 s in which the
    /// vehicle is 1 rad/s too slow about every axis: to the right for a `direction` of 1 and to the left for -1. An
    /// integral that runs adds 0.01 N m in that direction.
    fn integrated(law: &mut PidAttitude, direction: f64) -> Vector3<f64> {
        let turning = AttitudeReference {
            angular_velocity: Vector3::repeat(direction),
            ..level()
        };
        let still = AttitudeState {
            attitude: UnitQuaternion::identity(),
            angular_velocity: Vector3::zeros(),
        };
        law.update(&turning, &still, 0.01).unwrap()
    }

    /// A law that was told that 0.1 N m is missing about `axis`, in this `direction`.
    fn held(axis: usize, direction: f64) -> PidAttitude {
        let mut missing = Vector3::zeros();
        missing[axis] = 0.1 * direction;
        let mut law = pid(0.0, 1.0);
        law.hold_integrals(&Vec3::from_si(missing));
        law
    }

    #[test]
    fn a_hold_stops_an_integral_that_asks_for_more_of_what_is_missing() {
        for axis in 0..3 {
            for direction in [1.0, -1.0] {
                let every_axis = Vector3::repeat(0.01 * direction);
                let mut others = every_axis;
                others[axis] = 0.0;
                let mut law = held(axis, direction);
                assert_eq!(integrated(&mut law, direction), others);
                // Nobody called for another hold.
                assert_eq!(integrated(&mut law, direction), others + every_axis);
            }
        }
    }

    #[test]
    fn a_hold_leaves_an_integral_that_asks_for_less_of_what_is_missing() {
        for axis in 0..3 {
            for direction in [1.0, -1.0] {
                let mut law = held(axis, direction);
                assert_eq!(integrated(&mut law, -direction), Vector3::repeat(-0.01 * direction));
            }
        }
    }

    #[test]
    fn a_hold_lifts_when_nothing_is_missing_any_more() {
        for axis in 0..3 {
            for direction in [1.0, -1.0] {
                let mut law = held(axis, direction);
                law.hold_integrals(&Vec3::zeros());
                assert_eq!(integrated(&mut law, direction), Vector3::repeat(0.01 * direction));
            }
        }
    }

    #[test]
    fn a_law_that_fails_is_a_control_fault() {
        let wanted = AttitudeThrust {
            attitude: Rot::level_north(),
            rate: Vec3::zeros(),
            thrust: Force::new::<force::newton>(20.0),
        };
        let now = FlightState {
            time: Micros(0),
            position: Vec3::zeros(),
            velocity: Vec3::zeros(),
            attitude: Rot::level_north(),
            rate: Vec3::from_si(Vector3::new(f64::NAN, 0.0, 0.0)),
            height: Length::new::<length::meter>(0.0),
            dynamic_pressure: None,
        };
        let failed = torque_and_thrust(&mut pid(1.0, 0.0), &wanted, &now, seconds(0.01));
        assert_eq!(failed, Err(ControlFault::Control(ControlError::NonFinite)));
    }
}

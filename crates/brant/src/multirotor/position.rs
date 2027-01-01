//! Steps 1 to 3 as a diagram: from a point of a trajectory to an attitude and a thrust.
//!
//! Forces are in N along the axes of the tangent plane, whose third one points down.

use crate::blocks::control::Inhibited;
use crate::blocks::diagram;
use crate::blocks::elements::{Delay, Difference, Sum, TimeStep};
use orientate::vehicle::wrap_angle;
use regulate::ControlError;
use regulate::geometric::{
    AttitudeReference, PointingFrame, TranslationController, TranslationReference, TranslationState, VectorDerivatives,
};
use regulate::limits::Saturation;
use regulate::pid::Pid;
use strapdown::nalgebra::Vector3;
use strapdown::uom::si::f64::Force;
use strapdown::uom::si::force;
use strapdown::{Rot, Vec3};

use super::{GRAVITY, KEPT_FOR_THE_SIDE, LEAST_THRUST, MOST_THRUST, MOST_TILT, MOST_TURN, TrajectoryPoint, direction};
use crate::attitude::beyond;
use crate::{AttitudeThrust, FlightState};

diagram! {
    /// The force that the vehicle has learned to need against the wind, along each axis.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub(super) struct AgainstWind {
        /// What the controller adds to the force that the command itself needs. One that lasts means that something
        /// pushes the vehicle, and the vehicle learns to push back.
        input correction: Vector3<f64>;
        /// Whether a limit is what keeps the vehicle from its point. It learns nothing then.
        input is_held: bool;
        output force: Vector3<f64>;

        constant zero: f64 = 0.0;
        function hold_north: held(is_held: bool, correction: f64) -> Saturation;
        function hold_east: held(is_held: bool, correction: f64) -> Saturation;
        function hold_down: held(is_held: bool, correction: f64) -> Saturation;
        // These only integrate.
        block north: Inhibited<Pid<f64>>;
        block east: Inhibited<Pid<f64>>;
        block down: Inhibited<Pid<f64>>;
        function axes: Vector3::new(north: f64, east: f64, down: f64) -> Vector3<f64>;

        wire is_held -> hold_north.is_held;
        wire is_held -> hold_east.is_held;
        wire is_held -> hold_down.is_held;
        wire correction.x -> hold_north.correction;
        wire correction.y -> hold_east.correction;
        wire correction.z -> hold_down.correction;
        wire correction.x -> north.setpoint;
        wire correction.y -> east.setpoint;
        wire correction.z -> down.setpoint;
        wire zero -> north.measurement;
        wire zero -> east.measurement;
        wire zero -> down.measurement;
        wire hold_north -> north.saturation;
        wire hold_east -> east.saturation;
        wire hold_down -> down.saturation;
        wire north -> axes.north;
        wire east -> axes.east;
        wire down -> axes.down;
        wire axes -> force;
    }
}

diagram! {
    /// From where a multirotor should be to how it should tilt and push.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub(super) struct PositionLoop {
        input command: TrajectoryPoint;
        input now: FlightState;
        /// Whether the motors gave less than was asked of them at any time since the last command.
        input motors_are_limited: bool;
        output wanted: AttitudeThrust;

        /// In kg.
        parameter mass: f64;
        parameter limits: ForceLimits;
        /// How far away a point may count as being, in m.
        parameter farthest_way: f64;
        parameter pointing: PointingFrame<f64>;
        block elapsed: TimeStep;

        // Step 1: the force that takes the vehicle to its point and carries its weight against the wind.
        function place: translation_of(now: FlightState) -> TranslationState<f64>;
        function reachable: within_the_farthest_way(
            command: TrajectoryPoint, place: TranslationState<f64>, farthest_way: f64
        ) -> TranslationReference<f64>;
        block translation: TranslationController<f64>;
        wire now -> place;
        wire command -> reachable.command;
        wire place -> reachable.place;
        wire farthest_way -> reachable.farthest_way;
        wire reachable -> translation.setpoint;
        wire place -> translation.measurement;

        function force_of_command: force_for(command: TrajectoryPoint, mass: f64) -> Vector3<f64>;
        block correction: Difference<Vector3<f64>>;
        state force_was_limited: Delay<bool>;
        function is_held: either(force: bool, motors: bool) -> bool;
        block against_wind: AgainstWind;
        block wanted_force: Sum<Vector3<f64>>;
        wire command -> force_of_command.command;
        wire mass -> force_of_command.mass;
        wire translation -> correction.plus;
        wire force_of_command -> correction.minus;
        wire force_was_limited -> is_held.force;
        wire motors_are_limited -> is_held.motors;
        wire correction -> against_wind.correction;
        wire is_held -> against_wind.is_held;
        wire translation -> wanted_force.left;
        wire against_wind -> wanted_force.right;

        // Step 2: the closest force that the vehicle can give.
        function force: closest_force(limits: ForceLimits, wanted: Vector3<f64>) -> Vector3<f64>;
        function force_is_limited: differ(wanted: Vector3<f64>, given: Vector3<f64>) -> bool;
        wire limits -> force.limits;
        wire wanted_force -> force.wanted;
        wire wanted_force -> force_is_limited.wanted;
        wire force -> force_is_limited.given;
        wire force_is_limited -> force_was_limited;

        // Step 3: the attitude with the up axis along the force and the nose along the heading, and how fast it turns.
        //
        // How fast it turns comes from the command alone: from the change of the force that it needs, and of its
        // heading, since the last call. The change of `force` would be a little closer, but it has the noise of the
        // velocity in it, divided by the short time between two calls: with 5 cm/s of noise at 50 Hz, the attitude
        // controller would ask for nine times the torque.
        state last_command: Delay<Option<TrajectoryPoint>>;
        function remembered: Some(command: TrajectoryPoint) -> Option<TrajectoryPoint>;
        function before: last_or_this(last: Option<TrajectoryPoint>, command: TrajectoryPoint) -> TrajectoryPoint;
        function force_rate: change_of_force(
            before: TrajectoryPoint, command: TrajectoryPoint, mass: f64, limits: ForceLimits, elapsed: f64
        ) -> Vector3<f64>;
        function heading: heading_within_reach(command: TrajectoryPoint, now: FlightState) -> Heading;
        function nose_rate: change_of_nose(
            before: TrajectoryPoint, command: TrajectoryPoint, heading: Heading, elapsed: f64
        ) -> Vector3<f64>;
        function attitude: attitude_along(
            pointing: PointingFrame<f64>, force: Vector3<f64>, force_rate: Vector3<f64>, heading: f64,
            nose_rate: Vector3<f64>
        ) -> Result<AttitudeReference<f64>, ControlError>;
        function thrust: thrust_along(
            limits: ForceLimits, force: Vector3<f64>, now: FlightState
        ) -> Result<f64, ControlError>;
        function together: attitude_and_thrust(attitude: AttitudeReference<f64>, thrust: f64) -> AttitudeThrust;
        wire command -> remembered -> last_command;
        wire last_command -> before.last;
        wire command -> before.command;
        wire before -> force_rate.before;
        wire command -> force_rate.command;
        wire mass -> force_rate.mass;
        wire limits -> force_rate.limits;
        wire elapsed -> force_rate.elapsed;
        wire command -> heading.command;
        wire now -> heading.now;
        wire before -> nose_rate.before;
        wire command -> nose_rate.command;
        wire heading -> nose_rate.heading;
        wire elapsed -> nose_rate.elapsed;
        wire pointing -> attitude.pointing;
        wire force -> attitude.force;
        wire force_rate -> attitude.force_rate;
        wire heading.radians -> attitude.heading;
        wire nose_rate -> attitude.nose_rate;
        wire limits -> thrust.limits;
        wire force -> thrust.force;
        wire now -> thrust.now;
        wire attitude -> together.attitude;
        wire thrust -> together.thrust;
        wire together -> wanted;
    }
}

/// The forces that the vehicle can give.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct ForceLimits {
    /// What all four motors give together, in N.
    pub(super) max_thrust: f64,
}

impl ForceLimits {
    /// The largest push to the side in N next to a push of `up`, within the limits of the tilt and of the thrust.
    pub(super) fn most_sideways(self, up: f64) -> f64 {
        let most = MOST_THRUST * self.max_thrust;
        let by_tilt = up * libm::tan(MOST_TILT.to_radians());
        let by_thrust = libm::sqrt(most * most - up * up);
        by_tilt.min(by_thrust)
    }
}

/// The closest force that the vehicle can give, with the upward part first but for
/// [what is kept](KEPT_FOR_THE_SIDE) for the side.
pub(super) fn closest_force(limits: ForceLimits, wanted: Vector3<f64>) -> Vector3<f64> {
    let [least, most] = [LEAST_THRUST, MOST_THRUST].map(|part| part * limits.max_thrust);
    let kept = wanted.xy().norm().min(KEPT_FOR_THE_SIDE * most);
    let up = (-wanted.z).clamp(least, libm::sqrt(most * most - kept * kept));
    let sideways = wanted.xy().cap_magnitude(limits.most_sideways(up));
    sideways.push(-up)
}

const fn translation_of(now: FlightState) -> TranslationState<f64> {
    TranslationState {
        position: *now.position.si(),
        velocity: *now.velocity.si(),
    }
}

/// The command, with a point that is far away counting as a closer one. The controller asks for the speed that makes up
/// the way in the position time, so this is never more than the approach speed.
fn within_the_farthest_way(
    command: TrajectoryPoint,
    place: TranslationState<f64>,
    farthest_way: f64,
) -> TranslationReference<f64> {
    let way = (command.position.si() - place.position).cap_magnitude(farthest_way);
    TranslationReference {
        position: place.position + way,
        velocity: *command.velocity.si(),
        acceleration: *command.acceleration.si(),
    }
}

/// The force that a vehicle at its point needs to move as `command` says, without wind.
fn force_for(command: TrajectoryPoint, mass: f64) -> Vector3<f64> {
    (command.acceleration.si() - Vector3::new(0.0, 0.0, GRAVITY)) * mass
}

const fn either(force: bool, motors: bool) -> bool {
    force || motors
}

/// Holds an integral of the `correction`. A `Pid` can be held in one direction only, so it is the one in which it would
/// go.
fn held(is_held: bool, correction: f64) -> Saturation {
    if is_held {
        beyond(correction)
    } else {
        Saturation::Unsaturated
    }
}

fn differ(wanted: Vector3<f64>, given: Vector3<f64>) -> bool {
    given != wanted
}

fn last_or_this(last: Option<TrajectoryPoint>, command: TrajectoryPoint) -> TrajectoryPoint {
    last.unwrap_or(command)
}

/// In N/s.
fn change_of_force(
    before: TrajectoryPoint,
    command: TrajectoryPoint,
    mass: f64,
    limits: ForceLimits,
    elapsed: f64,
) -> Vector3<f64> {
    let [last, next] = [before, command].map(|command| closest_force(limits, force_for(command, mass)));
    (next - last) / elapsed
}

/// The heading to turn to now on the way to the wanted one.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Heading {
    radians: f64,
    /// Whether it is the wanted one itself.
    is_wanted: bool,
}

fn heading_within_reach(command: TrajectoryPoint, now: FlightState) -> Heading {
    // The heading that the vehicle has once it has rolled and pitched upright the shortest way. On its back, either
    // the nose or the right side points the other way, so neither shows it.
    let attitude = now.attitude.raw();
    let present = 2.0 * libm::atan2(attitude.k, attitude.w);
    let most = MOST_TURN.to_radians();
    let turn = wrap_angle(command.heading.value - present);
    Heading {
        radians: present + turn.clamp(-most, most),
        is_wanted: turn.abs() <= most,
    }
}

/// How fast the unit vector along the wanted heading moves, in 1/s.
fn change_of_nose(before: TrajectoryPoint, command: TrajectoryPoint, heading: Heading, elapsed: f64) -> Vector3<f64> {
    // A heading out of reach isn't the one that is turned to, so its change says nothing about how fast to turn.
    let turned_from = if heading.is_wanted {
        before.heading
    } else {
        command.heading
    };
    (direction(command.heading.value) - direction(turned_from.value)) / elapsed
}

fn attitude_along(
    pointing: PointingFrame<f64>,
    force: Vector3<f64>,
    force_rate: Vector3<f64>,
    heading: f64,
    nose_rate: Vector3<f64>,
) -> Result<AttitudeReference<f64>, ControlError> {
    pointing.reference(
        &VectorDerivatives {
            rate: force_rate,
            ..VectorDerivatives::constant(force)
        },
        &VectorDerivatives {
            rate: nose_rate,
            ..VectorDerivatives::constant(direction(heading))
        },
    )
}

/// The part of `force` along the up axis that the vehicle has now, in N, and at least the least thrust. So a vehicle that
/// still has to turn doesn't push itself the wrong way.
fn thrust_along(limits: ForceLimits, force: Vector3<f64>, now: FlightState) -> Result<f64, ControlError> {
    let up = now.attitude.raw() * -Vector3::z();
    let thrust = force.dot(&up);
    if thrust.is_finite() {
        Ok(thrust.max(LEAST_THRUST * limits.max_thrust))
    } else {
        Err(ControlError::NonFinite)
    }
}

fn attitude_and_thrust(attitude: AttitudeReference<f64>, thrust: f64) -> AttitudeThrust {
    AttitudeThrust {
        attitude: Rot::from_raw(attitude.attitude),
        rate: Vec3::from_si(attitude.angular_velocity),
        thrust: Force::new::<force::newton>(thrust),
    }
}

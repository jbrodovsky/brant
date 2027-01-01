//! A small boat in a current, and the diagrams that steer it. The guide's section on block diagrams is built around it.
//!
//! Positions and velocities are `[north, east]`, in m and m/s. Angles are in rad, clockwise from north.

use brant::blocks::control::Simulated;
use brant::blocks::diagram;
use brant::blocks::elements::{Difference, Gain, Integrator, Limit};
use brant::blocks::estimation::Estimator;
use brant::blocks::guidance::Guide;
use brant::orientate::vehicle::path::{CourseRateLimiter, CourseSetpoint, Line, PathState};
use brant::orientate::vehicle::{VehicleState, wrap_angle};
use brant::orientate::{Guidance, GuidanceError};
use brant::regulate::plants::Plant;
use brant::strapdown::estimate::FilterError;
use brant::strapdown::estimate::covariance::Dense;
use brant::strapdown::estimate::gaussian::Ekf;
use brant::strapdown::estimate::model::{LinearMeasurement, LinearProcess};
use brant::strapdown::estimate::nalgebra::{Const, Matrix2, Matrix2x4, Matrix4, Matrix4x2, Vector2, Vector4};

/// The time from one step to the next, in s.
pub const STEP: f64 = 0.1;

// --8<-- [start:plant]
/// A boat whose propeller always pushes the same. A rudder turns it, and a current carries it away.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Boat {
    /// Its speed through the water, in m/s.
    pub speed: f64,
    /// How fast it turns in the end for each radian of rudder, in rad/s.
    pub rudder_gain: f64,
    /// How long it takes to get there, in s.
    pub time_constant: f64,
    /// Which way the water moves over the ground, in m/s.
    pub current: Vector2<f64>,
}

/// What can be seen of the boat from outside.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoatMotion {
    /// Where it is, in m.
    pub position: Vector2<f64>,
    /// How it moves over the ground, in m/s.
    pub velocity: Vector2<f64>,
    /// Where its bow points, in rad.
    pub heading: f64,
    /// How fast it turns, in rad/s.
    pub yaw_rate: f64,
}

impl Plant<f64> for Boat {
    /// North, east, heading and yaw rate.
    type State = [f64; 4];
    /// The angle of the rudder, in rad.
    type Input = f64;
    type Output = BoatMotion;

    fn derivative(&self, state: &[f64; 4], rudder: &f64) -> [f64; 4] {
        let motion = self.output(state);
        let yaw_acceleration = (self.rudder_gain * rudder - motion.yaw_rate) / self.time_constant;
        [motion.velocity.x, motion.velocity.y, motion.yaw_rate, yaw_acceleration]
    }

    fn output(&self, &[north, east, heading, yaw_rate]: &[f64; 4]) -> BoatMotion {
        BoatMotion {
            position: Vector2::new(north, east),
            velocity: through_water(self.speed, heading) + self.current,
            heading,
            yaw_rate,
        }
    }
}
// --8<-- [end:plant]

/// How a boat moves through the water, from its speed and its heading.
pub fn through_water(speed: f64, heading: f64) -> Vector2<f64> {
    Vector2::new(speed * heading.cos(), speed * heading.sin())
}

impl Boat {
    /// The boat of the guide, in this `current`.
    pub const fn in_current(current: Vector2<f64>) -> Self {
        Self {
            speed: 3.0,
            rudder_gain: 0.6,
            time_constant: 2.0,
            current,
        }
    }

    /// Simulates it from `[north, east, heading, yaw_rate]`.
    pub const fn simulated(self, start: [f64; 4]) -> Simulated<Self, [f64; 4]> {
        Simulated::new(self, start)
    }
}

// --8<-- [start:servo]
diagram! {
    /// The servo of a rudder. It turns no faster than its motor can, and no further than its stop.
    #[derive(Debug, Clone)]
    pub struct RudderServo {
        /// In rad.
        input wanted: f64;
        /// In rad.
        output rudder: f64;

        block error: Difference<f64>;
        block gain: Gain<f64>;
        block fastest: Limit<f64>;
        state angle: Integrator;

        wire wanted -> error.plus;
        wire angle -> error.minus;
        wire error -> gain -> fastest -> angle -> rudder;
    }
}
// --8<-- [end:servo]

/// The furthest that the rudder turns to either side, in rad.
pub const RUDDER_STOP: f64 = 0.6;

/// A servo that turns the rudder by up to 0.35 rad/s.
///
/// # Errors
///
/// Returns an error if a limit is out of its range.
pub fn rudder_servo() -> Result<RudderServo, brant::blocks::BlockError> {
    Ok(RudderServo::new(RudderServoBlocks {
        error: Difference::new(),
        gain: Gain::new(5.0),
        fastest: Limit::new(-0.35, 0.35)?,
        angle: Integrator::new(0.0).with_limit(Limit::new(-RUDDER_STOP, RUDDER_STOP)?),
    }))
}

// --8<-- [start:heading]
diagram! {
    /// Turns the boat to a heading: a proportional part, and a damping that the gyro gives.
    #[derive(Debug, Clone)]
    pub struct HeadingHold {
        /// In rad.
        input wanted: f64;
        /// In rad.
        input heading: f64;
        /// In rad/s.
        input yaw_rate: f64;
        /// In rad.
        output rudder: f64;

        function turn: shortest_turn(from: f64, to: f64) -> f64;
        block stiffness: Gain<f64>;
        block damping: Gain<f64>;
        block command: Difference<f64>;
        block stop: Limit<f64>;

        wire heading -> turn.from;
        wire wanted -> turn.to;
        wire turn -> stiffness -> command.plus;
        wire yaw_rate -> damping -> command.minus;
        wire command -> stop -> rudder;
    }
}

/// From 350 to 10 degrees, it is 20 degrees to the right and not 340 to the left.
fn shortest_turn(from: f64, to: f64) -> f64 {
    wrap_angle(to - from)
}
// --8<-- [end:heading]

/// A heading controller for the boat of the guide.
///
/// # Errors
///
/// Returns an error if a limit is out of its range.
pub fn heading_hold() -> Result<HeadingHold, brant::blocks::BlockError> {
    Ok(HeadingHold::new(HeadingHoldBlocks {
        stiffness: Gain::new(1.2),
        damping: Gain::new(1.0),
        command: Difference::new(),
        stop: Limit::new(-RUDDER_STOP, RUDDER_STOP)?,
    }))
}

// --8<-- [start:follower]
diagram! {
    /// From where a vehicle is to the course that brings it onto a line, with any guidance law.
    #[derive(Debug, Clone)]
    pub struct LineFollower<L>
    where
        L: Guidance<Scalar = f64, State = PathState<f64>, Setpoint = CourseSetpoint<f64>>,
    {
        input line: Line<f64>;
        /// In m.
        input position: Vector2<f64>;
        /// Over the ground, in m/s.
        input velocity: Vector2<f64>;
        /// In rad.
        output course: f64;

        function place: place_beside(
            line: Line<f64>, position: Vector2<f64>, velocity: Vector2<f64>
        ) -> Result<PathState<f64>, GuidanceError>;
        block law: Guide<L>;
        block turning: CourseRateLimiter<f64>;

        wire line -> place.line;
        wire position -> place.position;
        wire velocity -> place.velocity;
        wire place -> law -> turning;
        wire turning.course -> course;
    }
}

/// Where the vehicle is beside the line, and how it moves towards it.
fn place_beside(
    line: Line<f64>,
    position: Vector2<f64>,
    velocity: Vector2<f64>,
) -> Result<PathState<f64>, GuidanceError> {
    PathState::new(&VehicleState::new(position, velocity), &line)
}
// --8<-- [end:follower]

/// A line follower with this law, whose course turns by up to 0.3 rad/s.
///
/// # Errors
///
/// Returns an error if the limit is out of its range.
pub fn line_follower<L>(law: L) -> Result<LineFollower<L>, GuidanceError>
where
    L: Guidance<Scalar = f64, State = PathState<f64>, Setpoint = CourseSetpoint<f64>> + 'static,
{
    Ok(LineFollower::new(LineFollowerBlocks {
        law: Guide(law),
        turning: CourseRateLimiter::new(0.3)?,
    }))
}

// --8<-- [start:navigation]
/// Position and current, each `[north, east]`.
pub type CurrentFilter = Ekf<Vector4<f64>>;
/// The water carries the boat, and the boat moves through the water.
pub type Drift = LinearProcess<f64, Const<4>, Const<2>>;
/// A GNSS receiver measures the position.
pub type Fix = LinearMeasurement<f64, Const<2>, Const<4>>;

diagram! {
    /// Where the boat is and how the water moves, from its compass, its speed log and a GNSS receiver.
    #[derive(Debug, Clone)]
    pub struct Navigation {
        /// In rad.
        input heading: f64;
        /// `None` in a step without a fix.
        input fix: Option<Vector2<f64>>;
        /// In m.
        output position: Vector2<f64>;
        /// Over the ground, in m/s.
        output velocity: Vector2<f64>;
        /// In m/s.
        output current: Vector2<f64>;

        /// What the speed log says, in m/s.
        parameter speed: f64;
        function water: through_water(speed: f64, heading: f64) -> Vector2<f64>;
        block filter: Estimator<CurrentFilter, Drift, Fix>;
        function place: position_of(state: Vector4<f64>) -> Vector2<f64>;
        function drift: current_of(state: Vector4<f64>) -> Vector2<f64>;
        function motion: over_ground(water: Vector2<f64>, current: Vector2<f64>) -> Vector2<f64>;

        wire speed -> water.speed;
        wire heading -> water.heading;
        wire water -> filter.input;
        wire fix -> filter.measurement;
        wire filter -> place -> position;
        wire filter -> drift -> current;
        wire water -> motion.water;
        wire drift -> motion.current;
        wire motion -> velocity;
    }
}
// --8<-- [end:navigation]

/// The first half of the state.
fn position_of(state: Vector4<f64>) -> Vector2<f64> {
    state.xy()
}

/// The second half of the state.
fn current_of(state: Vector4<f64>) -> Vector2<f64> {
    Vector2::new(state.z, state.w)
}

/// The boat moves through the water, and the water over the ground.
fn over_ground(water: Vector2<f64>, current: Vector2<f64>) -> Vector2<f64> {
    water + current
}

/// The standard deviation of a GNSS fix to the north and to the east, in m.
pub const FIX_NOISE: f64 = 1.5;

// --8<-- [start:models]
/// A filter that starts at `position`, and knows nothing about the current yet.
///
/// # Errors
///
/// Returns an error if a covariance isn't one.
pub fn navigation(position: Vector2<f64>) -> Result<Navigation, FilterError> {
    let moves = Matrix2::from_diagonal_element(STEP);
    let mut transition = Matrix4::identity();
    transition.fixed_view_mut::<2, 2>(0, 2).copy_from(&moves);
    let mut input = Matrix4x2::zeros();
    input.fixed_view_mut::<2, 2>(0, 0).copy_from(&moves);
    let process_noise = Matrix4::from_diagonal(&Vector4::new(1e-4, 1e-4, 1e-6, 1e-6));

    let belief = Vector4::new(position.x, position.y, 0.0, 0.0);
    let uncertainty = Matrix4::from_diagonal(&Vector4::new(4.0, 4.0, 1.0, 1.0));
    let fix_noise = Matrix2::from_diagonal_element(FIX_NOISE * FIX_NOISE);
    Ok(Navigation::new(NavigationBlocks {
        speed: 3.0,
        filter: Estimator::new(
            Ekf::new(belief, Dense::new(uncertainty)?)?,
            LinearProcess::new(transition, input, process_noise)?,
            LinearMeasurement::new(Matrix2x4::identity(), fix_noise)?,
        ),
    }))
}
// --8<-- [end:models]

#[cfg(test)]
mod tests {
    use super::{Boat, HeadingHoldInput, STEP, heading_hold, navigation, rudder_servo};
    use crate::boat::{NavigationInput, RUDDER_STOP};
    use brant::blocks::{Block, StateBlock};
    use brant::strapdown::estimate::nalgebra::Vector2;

    #[test]
    fn the_boat_turns_over_north_on_the_short_side() {
        let mut boat = Boat::in_current(Vector2::zeros()).simulated([0.0, 0.0, 350_f64.to_radians(), 0.0]);
        let mut steering = heading_hold().unwrap();
        let mut servo = rudder_servo().unwrap();
        for _ in 0..600 {
            let motion = boat.output();
            let input = HeadingHoldInput {
                wanted: 10_f64.to_radians(),
                heading: motion.heading,
                yaw_rate: motion.yaw_rate,
            };
            let rudder = servo.step(steering.step(input, STEP).unwrap(), STEP).unwrap();
            assert!(rudder.abs() <= RUDDER_STOP);
            boat.update(rudder, STEP).unwrap();
        }
        assert!((boat.output().heading.to_degrees() - 370.0).abs() < 0.1);
    }

    #[test]
    fn exact_fixes_give_the_current() {
        let current = Vector2::new(0.4, -0.7);
        let mut boat = Boat::in_current(current).simulated([0.0; 4]);
        let mut navigation = navigation(Vector2::zeros()).unwrap();
        for step in 0..3_000_u32 {
            let motion = boat.output();
            let fix = step.is_multiple_of(10).then_some(motion.position);
            let input = NavigationInput {
                heading: motion.heading,
                fix,
            };
            let estimate = navigation.step(input, STEP).unwrap();
            if step > 2_000 {
                assert!((estimate.current - current).norm() < 0.02);
            }
            boat.update(0.05, STEP).unwrap();
        }
    }
}

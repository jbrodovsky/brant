//! Robots on wheels that hold their own speed, on flat ground.
//!
//! Small robots take a speed for each wheel, and a controller in the motor drive sees to it. So nobody here has to know
//! what the robot weighs or how its tyres grip. It needs three parts:
//!
//! 1. A [`WheelMotion`] is what the robot wants: a heading and a speed, as for a boat.
//! 2. [`TurnToHeading`] makes a [`SpeedTurn`] from that: how fast to roll, and how fast to turn.
//! 3. A [`DifferentialRobot`] makes the speeds of its two driven wheels from that.
//!
//! For a rover that is pushed by a torque or a force, take a [`HeadingSpeed`] and [`PidSteering`](crate::PidSteering).
//!
//! # Which sensors it needs
//!
//! None in particular. With a [`PlanarNavigator`](strapdown::PlanarNavigator), one that shows its motion is enough: wheel
//! encoders, visual odometry, an IMU or motion capture. All here stays the same whichever it is. The clock then
//! [drives control](crate::autopilot#without-an-imu).
//!
//! # When it doesn't know how it moves
//!
//! **It stops.** An aircraft has to keep its thrust then, and a robot that stands still does no harm.
//!
//! # What it doesn't do
//!
//! It sees no obstacles. It takes the ground for level, and slip is only what the sensors show of it.
//!
//! # Missions
//!
//! A [`DifferentialRobotPilot`](pilot::DifferentialRobotPilot) drives the robot through a whole [`Mission`](crate::Mission). A
//! [`Commander`](crate::Commander) arms it. On the Earth, that starts an INS, so it needs an IMU and GNSS or another source of positions.
//! In a [local frame](crate::commander#in-a-local-frame), its wheels are enough. A program that finds the way as it goes
//! [steers](crate::Commander::steer) it.

pub mod pilot;

use orientate::vehicle::wrap_angle;
use regulate::ControlError;
use strapdown::uom::si::f64::{AngularVelocity, Length, Time, Velocity};
use strapdown::uom::si::{angle, angular_velocity, time};
use strapdown::{DifferentialDrive, WheelRates};

use crate::vehicle::PART_OF_COURSE_RATE;
use crate::{Allocated, ControlFault, FlightState, HeadingSpeed, Motion, MotionLaw, Vehicle};

/// The heading and the speed that a robot needs whose wheels hold their own speed.
///
/// It says the same as a [`HeadingSpeed`]. Only what the actuators are asked for is different: a [`SpeedTurn`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WheelMotion(pub HeadingSpeed);

/// How a robot on wheels should roll.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SpeedTurn {
    /// The speed ahead, negative backwards.
    pub speed: Velocity,
    /// How fast it turns, positive to the right.
    pub turn_rate: AngularVelocity,
}

impl Motion for WheelMotion {
    type Demand = SpeedTurn;
    /// Nothing. No law here has an integral that would have to know.
    type Missing = ();

    fn held(self) -> Self {
        Self(self.0.held())
    }

    /// The robot stops.
    fn without_turning(_demand: &SpeedTurn) -> SpeedTurn {
        SpeedTurn::default()
    }
}

/// Turns a robot to its heading, and lets it roll only as far as it already points there.
///
/// The error of the heading says how fast it turns, the shortest way. The speed is multiplied with the cosine of that
/// error, and from a quarter of a turn on it is zero. So a robot that points the wrong way first turns on the spot.
///
/// # Examples
///
/// ```
/// use brant_flight::TurnToHeading;
/// use brant_flight::strapdown::uom::si::f64::{AngularVelocity, Time};
/// use brant_flight::strapdown::uom::si::{angular_velocity, time};
///
/// // 10 degrees off, it turns back at 20 degrees per second.
/// let law = TurnToHeading::new(
///     Time::new::<time::second>(0.5),
///     AngularVelocity::new::<angular_velocity::degree_per_second>(90.0),
/// )?;
/// # Ok::<(), brant_flight::regulate::ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurnToHeading {
    /// In seconds.
    time_constant: f64,
    /// In rad/s.
    max_turn_rate: f64,
}

impl TurnToHeading {
    /// A law that asks for a turn of the heading's error divided by `time_constant`, but for `max_turn_rate` at most.
    ///
    /// The wheels have to be faster than the heading: choose a `time_constant` that is a few times as long as they take
    /// to reach a new speed.
    ///
    /// # Errors
    ///
    /// Returns [`ControlError::NonFinite`] if one of the two is a NaN or an infinity, and
    /// [`ControlError::InvalidParameter`] if one is not positive.
    pub fn new(time_constant: Time, max_turn_rate: AngularVelocity) -> Result<Self, ControlError> {
        let time_constant = time_constant.get::<time::second>();
        let max_turn_rate = max_turn_rate.get::<angular_velocity::radian_per_second>();
        if !(time_constant.is_finite() && max_turn_rate.is_finite()) {
            return Err(ControlError::NonFinite);
        }
        if time_constant <= 0.0 || max_turn_rate <= 0.0 {
            return Err(ControlError::InvalidParameter);
        }
        Ok(Self {
            time_constant,
            max_turn_rate,
        })
    }
}

impl MotionLaw<WheelMotion> for TurnToHeading {
    fn demand(&mut self, wanted: &WheelMotion, now: &FlightState, _elapsed: Time) -> Result<SpeedTurn, ControlFault> {
        let WheelMotion(wanted) = wanted;
        let heading = now.attitude.roll_pitch_heading().heading;
        let error = wrap_angle((wanted.heading - heading).get::<angle::radian>());
        let turn_rate = wanted.rate.get::<angular_velocity::radian_per_second>() + error / self.time_constant;
        let speed = wanted.speed * libm::cos(error).max(0.0);
        if !(turn_rate.is_finite() && speed.is_finite()) {
            return Err(ControlError::NonFinite.into());
        }
        let turn_rate = turn_rate.clamp(-self.max_turn_rate, self.max_turn_rate);
        Ok(SpeedTurn {
            speed,
            turn_rate: AngularVelocity::new::<angular_velocity::radian_per_second>(turn_rate),
        })
    }

    fn note_missing(&mut self, _missing: &()) {}

    fn start_afresh(&mut self) {}
}

/// The numbers that describe a [`DifferentialRobot`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DifferentialRobotProperties {
    /// The size of its wheels and the distance between them.
    pub drive: DifferentialDrive,
    /// How fast each wheel can turn, forward and backward.
    pub max_wheel_rate: AngularVelocity,
    /// How fast the robot may turn on its path, however fast its wheels are.
    pub max_turn_rate: AngularVelocity,
}

/// A robot that steers with one driven wheel on each side, such as a `TurtleBot`.
///
/// Its command is a [`HeadingSpeed`], which can be made [from a path](crate::FromPath). Its actuators are set to
/// [`WheelRates`].
///
/// If its wheels can't give both the turn and the speed, it gets the turn, and is slower for as long.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DifferentialRobot {
    properties: DifferentialRobotProperties,
}

impl DifferentialRobot {
    /// A robot with these `properties`.
    ///
    /// # Errors
    ///
    /// Returns a [`ControlFault::Setting`] if one of its greatest rates isn't a positive number.
    pub fn new(properties: &DifferentialRobotProperties) -> Result<Self, ControlFault> {
        let is_good = |rate: AngularVelocity| rate.is_finite() && rate > AngularVelocity::default();
        if !is_good(properties.max_wheel_rate) {
            return Err(ControlFault::Setting("max_wheel_rate isn't a positive number"));
        }
        if !is_good(properties.max_turn_rate) {
            return Err(ControlFault::Setting("max_turn_rate isn't a positive number"));
        }
        Ok(Self {
            properties: *properties,
        })
    }
}

impl Vehicle for DifferentialRobot {
    type Command = HeadingSpeed;
    type Motion = WheelMotion;
    type Actuators = WheelRates;

    fn motion(
        &mut self,
        command: &HeadingSpeed,
        _now: &FlightState,
        _elapsed: Time,
    ) -> Result<WheelMotion, ControlFault> {
        Ok(WheelMotion(*command))
    }

    fn allocate(&mut self, demand: &SpeedTurn, _now: &FlightState) -> Result<Allocated<WheelRates, ()>, ControlFault> {
        if !(demand.speed.is_finite() && demand.turn_rate.is_finite()) {
            return Err(ControlError::NonFinite.into());
        }
        let DifferentialRobotProperties {
            drive, max_wheel_rate, ..
        } = self.properties;
        let within = |rate: AngularVelocity, limit: AngularVelocity| rate.max(-limit).min(limit);
        // The left wheel turns this much faster than the middle, and the right one as much slower.
        let aside = drive.wheel_rates(Velocity::default(), demand.turn_rate).left;
        let aside = within(aside, max_wheel_rate);
        let ahead = drive.wheel_rates(demand.speed, AngularVelocity::default()).left;
        let ahead = within(ahead, max_wheel_rate - aside.abs());
        Ok(Allocated {
            actuators: WheelRates {
                left: ahead + aside,
                right: ahead - aside,
            },
            missing: (),
        })
    }

    /// What the outer wheel has left at this `speed`, up to the robot's greatest turn rate, less a fifth.
    ///
    /// # Errors
    ///
    /// Returns a [`ControlFault::Setting`] if the wheels can't roll that fast even straight ahead.
    fn max_course_rate(&self, speed: Velocity, _height: Length) -> Result<AngularVelocity, ControlFault> {
        let DifferentialRobotProperties {
            drive,
            max_wheel_rate,
            max_turn_rate,
        } = self.properties;
        let ahead = drive.wheel_rates(speed, AngularVelocity::default()).left;
        let left_over = max_wheel_rate - ahead;
        if left_over <= AngularVelocity::default() {
            return Err(ControlFault::Setting("the wheels can't reach this speed"));
        }
        let (_, turn_rate) = drive.motion(WheelRates {
            left: left_over,
            right: -left_over,
        });
        Ok(turn_rate.min(max_turn_rate) * PART_OF_COURSE_RATE)
    }
}

#[cfg(test)]
mod tests {
    use super::{DifferentialRobot, DifferentialRobotProperties, SpeedTurn, TurnToHeading, WheelMotion};
    use crate::{ControlFault, FlightState, HeadingSpeed, Motion, MotionLaw, Vehicle};
    use regulate::ControlError;
    use strapdown::uom::si::f64::{Angle, AngularVelocity, Length, Time, Velocity};
    use strapdown::uom::si::{angle, angular_velocity, length, time, velocity};
    use strapdown::{DifferentialDrive, Micros, RollPitchHeading, Rot, Vec3};

    fn meters(number: f64) -> Length {
        Length::new::<length::meter>(number)
    }

    fn seconds(number: f64) -> Time {
        Time::new::<time::second>(number)
    }

    fn turning(number: f64) -> AngularVelocity {
        AngularVelocity::new::<angular_velocity::radian_per_second>(number)
    }

    fn speed(number: f64) -> Velocity {
        Velocity::new::<velocity::meter_per_second>(number)
    }

    /// At rest, with its nose at this many degrees.
    fn pointing(heading: f64) -> FlightState {
        FlightState {
            time: Micros(0),
            position: Vec3::zeros(),
            velocity: Vec3::zeros(),
            attitude: Rot::from_roll_pitch_heading(RollPitchHeading {
                heading: Angle::new::<angle::degree>(heading),
                ..RollPitchHeading::default()
            }),
            rate: Vec3::zeros(),
            height: meters(0.0),
            dynamic_pressure: None,
        }
    }

    fn wanted(heading: f64, rate: f64, meters_per_second: f64) -> WheelMotion {
        WheelMotion(HeadingSpeed {
            heading: Angle::new::<angle::degree>(heading),
            rate: turning(rate),
            speed: speed(meters_per_second),
        })
    }

    /// Wheels of 10 cm, half a metre apart, that reach 1 m/s. It turns at 3 rad/s at most.
    fn properties() -> DifferentialRobotProperties {
        DifferentialRobotProperties {
            drive: DifferentialDrive::new(meters(0.1), meters(0.5)).unwrap(),
            max_wheel_rate: turning(10.0),
            max_turn_rate: turning(3.0),
        }
    }

    fn robot() -> DifferentialRobot {
        DifferentialRobot::new(&properties()).unwrap()
    }

    #[track_caller]
    fn check(demand: SpeedTurn, expected: [f64; 2]) {
        let found = [
            demand.speed.get::<velocity::meter_per_second>(),
            demand.turn_rate.get::<angular_velocity::radian_per_second>(),
        ];
        for (found, expected) in found.into_iter().zip(expected) {
            assert!((found - expected).abs() < 1e-9, "{found} and not {expected}");
        }
    }

    #[test]
    fn it_turns_the_shortest_way_and_rolls_only_as_far_as_it_points_there() {
        let mut law = TurnToHeading::new(seconds(0.5), turning(2.0)).unwrap();
        let mut demand = |wanted, from| law.demand(&wanted, &pointing(from), seconds(0.01)).unwrap();
        check(demand(wanted(30.0, 0.0, 1.0), 30.0), [1.0, 0.0]);
        check(demand(wanted(30.0, 0.3, -1.0), 30.0), [-1.0, 0.3]);
        let ten = 10.0_f64.to_radians();
        check(demand(wanted(-175.0, 0.0, 1.0), 175.0), [ten.cos(), 2.0 * ten]);
        check(demand(wanted(175.0, 0.0, 1.0), -175.0), [ten.cos(), -2.0 * ten]);
        check(demand(wanted(100.0, 0.0, 1.0), 0.0), [0.0, 2.0]);
        check(demand(wanted(-170.0, 0.0, 1.0), 0.0), [0.0, -2.0]);
    }

    #[test]
    fn a_command_that_is_no_number_is_refused() {
        let mut law = TurnToHeading::new(seconds(0.5), turning(2.0)).unwrap();
        let not_finite = ControlFault::Control(ControlError::NonFinite);
        for bad in [
            wanted(f64::NAN, 0.0, 0.0),
            wanted(0.0, f64::NAN, 0.0),
            wanted(0.0, 0.0, f64::INFINITY),
        ] {
            assert_eq!(law.demand(&bad, &pointing(0.0), seconds(0.01)), Err(not_finite));
        }
        for demand in [(f64::NAN, 0.0), (0.0, f64::NAN)] {
            let demand = SpeedTurn {
                speed: speed(demand.0),
                turn_rate: turning(demand.1),
            };
            assert_eq!(robot().allocate(&demand, &pointing(0.0)), Err(not_finite));
        }
    }

    #[test]
    fn wheels_at_their_limit_give_the_turn_first() {
        for (ahead, turn, wheels) in [
            (0.5, 0.0, [5.0, 5.0]),
            (0.5, 1.0, [7.5, 2.5]),
            (-0.5, -1.0, [-7.5, -2.5]),
            (1.0, 1.0, [10.0, 5.0]),
            (-1.0, 1.0, [-5.0, -10.0]),
            (3.0, -8.0, [-10.0, 10.0]),
        ] {
            let demand = SpeedTurn {
                speed: speed(ahead),
                turn_rate: turning(turn),
            };
            let found = robot().allocate(&demand, &pointing(0.0)).unwrap().actuators;
            let found = [found.left, found.right].map(|rate| rate.get::<angular_velocity::radian_per_second>());
            for (found, expected) in found.into_iter().zip(wheels) {
                assert!((found - expected).abs() < 1e-9, "{ahead} m/s, {turn} rad/s: {found}");
            }
        }
    }

    #[test]
    fn the_faster_it_goes_the_less_it_can_turn() {
        let most = |ahead| robot().max_course_rate(speed(ahead), meters(0.0));
        // 1 rad/s is left for the outer wheel, which makes 0.1 m/s at a quarter of a metre from the middle.
        for (ahead, expected) in [(0.0, 2.4), (0.9, 0.32)] {
            let found = most(ahead).unwrap().get::<angular_velocity::radian_per_second>();
            assert!((found - expected).abs() < 1e-9, "{ahead} m/s: {found} rad/s");
        }
        assert!(matches!(most(1.1), Err(ControlFault::Setting(_))));
    }

    #[test]
    fn without_a_state_it_stops() {
        let demand = SpeedTurn {
            speed: speed(1.0),
            turn_rate: turning(1.0),
        };
        assert_eq!(WheelMotion::without_turning(&demand), SpeedTurn::default());
        assert_eq!(wanted(30.0, 0.5, 1.0).held(), wanted(30.0, 0.0, 1.0));
    }

    #[test]
    fn settings_that_are_not_positive_are_refused() {
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(TurnToHeading::new(seconds(bad), turning(1.0)).is_err());
            assert!(TurnToHeading::new(seconds(1.0), turning(bad)).is_err());
            let slow = DifferentialRobotProperties {
                max_wheel_rate: turning(bad),
                ..properties()
            };
            let stiff = DifferentialRobotProperties {
                max_turn_rate: turning(bad),
                ..properties()
            };
            for properties in [slow, stiff] {
                assert!(matches!(
                    DifferentialRobot::new(&properties),
                    Err(ControlFault::Setting(_))
                ));
            }
        }
    }
}

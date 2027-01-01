//! Control of vehicles that turn their nose to where they go, and push: boats and rovers.
//!
//! They need a [`HeadingSpeed`]. [`PidSteering`] turns that into a [`YawThrust`], and the vehicle shares it out among
//! its rudder, propellers or wheels. Nothing here controls how they lean, because the water or the ground does.

use crate::blocks::control::Inhibited;
use crate::blocks::{Atomic, Block, diagram};
use orientate::vehicle::wrap_angle;
use regulate::ControlError;
use regulate::limits::Saturation;
use regulate::pid::Pid;
use strapdown::uom::si::f64::{Angle, AngularVelocity, Force, Time, Torque, Velocity};
use strapdown::uom::si::{angle, angular_velocity, force, time, torque, velocity};

use crate::attitude::beyond;
use crate::fault::time_step_error;
use crate::{ControlFault, ControlLoop, FlightState, FromPath, Motion, MotionLaw, PathSetpoint};

/// Below this speed ahead, in m/s, a vehicle corrects less for its drift. At rest, the direction in which it moves says
/// nothing.
const LEAST_SPEED_AHEAD: f64 = 0.5;

/// The heading and speed that a vehicle on the water or on the ground needs.
///
/// It can also be the [command](crate::Vehicle::Command) of such a vehicle, because it can be made
/// [from a path](FromPath).
///
/// # Examples
///
/// A boat with one propeller on each side, which follows a heading and a speed, or a path. This crate's tests sail this
/// very code, with each path law and in a current:
///
/// ```
#[doc = include_str!("../tests/closed_loop/boat.rs")]
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeadingSpeed {
    /// Where the nose should point, from north towards east.
    pub heading: Angle,
    /// How fast this heading itself turns, positive to the right.
    pub rate: AngularVelocity,
    /// How fast the vehicle should move ahead over the ground, along its nose. Negative backwards.
    pub speed: Velocity,
}

/// What the actuators of a vehicle on the water or on the ground should give.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct YawThrust {
    /// The torque about the down axis of the body. A positive one turns the vehicle to the right.
    pub torque: Torque,
    /// The force along the nose, positive forward.
    pub thrust: Force,
}

impl Motion for HeadingSpeed {
    type Demand = YawThrust;
    /// Zero where nothing is missing, each for itself. A rest that is too small to matter counts as zero, as for the
    /// [torque of an aircraft](crate::Allocated::missing).
    type Missing = YawThrust;

    fn held(self) -> Self {
        Self {
            rate: AngularVelocity::default(),
            ..self
        }
    }

    fn without_turning(demand: &YawThrust) -> YawThrust {
        YawThrust {
            torque: Torque::default(),
            ..*demand
        }
    }
}

impl FromPath for HeadingSpeed {
    /// In a current or on a slope, the vehicle doesn't move just where its nose points. So the nose points as far to the
    /// other side of the course as the vehicle drifts off to one side.
    fn from_path(setpoint: &PathSetpoint, now: &FlightState) -> Self {
        let through_body = now.attitude.inverse() * now.velocity;
        let [ahead, right, _] = through_body.get::<velocity::meter_per_second>().into();
        let drift = libm::atan2(right, ahead.max(LEAST_SPEED_AHEAD));
        Self {
            heading: setpoint.course - Angle::new::<angle::radian>(drift),
            rate: setpoint.course_rate,
            speed: setpoint.speed * libm::cos(drift),
        }
    }
}

diagram! {
    /// From a wanted heading and speed to a torque and a thrust.
    #[derive(Debug, Clone, Copy, PartialEq)]
    struct SteeringLoops {
        input wanted: HeadingSpeed;
        input now: FlightState;
        /// What the actuators couldn't give in the step before.
        input missing: YawThrust;
        output demand: YawThrust;

        parameter time_constant: Time;
        /// The fastest turn that is asked for.
        parameter max_rate: AngularVelocity;

        function turn_back: rate_back(
            wanted: HeadingSpeed, now: FlightState, time: Time, max_rate: AngularVelocity
        ) -> f64;
        function turning: yaw_rate(now: FlightState) -> f64;
        function moving: speed_ahead(now: FlightState) -> f64;
        function speed_wanted: in_meters_per_second(speed: Velocity) -> f64;
        function turn_limit: beyond_torque(missing: Torque) -> Saturation;
        function speed_limit: beyond_force(missing: Force) -> Saturation;
        block turn: Inhibited<Pid<f64>>;
        block speed: Inhibited<Pid<f64>>;
        function together: yaw_and_thrust(torque: f64, thrust: f64) -> YawThrust;

        wire wanted -> turn_back.wanted;
        wire now -> turn_back.now;
        wire time_constant -> turn_back.time;
        wire max_rate -> turn_back.max_rate;

        wire turn_back -> turn.setpoint;
        wire now -> turning -> turn.measurement;
        wire missing.torque -> turn_limit -> turn.saturation;

        wire wanted.speed -> speed_wanted -> speed.setpoint;
        wire now -> moving -> speed.measurement;
        wire missing.thrust -> speed_limit -> speed.saturation;

        wire turn -> together.torque;
        wire speed -> together.thrust;
        wire together -> demand;
    }
}

/// How fast the vehicle should turn, in rad/s, positive to the right.
fn rate_back(wanted: HeadingSpeed, now: FlightState, time: Time, max_rate: AngularVelocity) -> f64 {
    let heading = now.attitude.roll_pitch_heading().heading;
    let error = wrap_angle((wanted.heading - heading).get::<angle::radian>());
    let max_rate = max_rate.get::<angular_velocity::radian_per_second>();
    let rate = wanted.rate.get::<angular_velocity::radian_per_second>();
    (rate + error / time.get::<time::second>()).clamp(-max_rate, max_rate)
}

/// How fast it does turn, in the same way.
fn yaw_rate(now: FlightState) -> f64 {
    now.rate.get::<angular_velocity::radian_per_second>().z
}

/// How fast it moves along its nose, in m/s.
fn speed_ahead(now: FlightState) -> f64 {
    let through_body = now.attitude.inverse() * now.velocity;
    through_body.get::<velocity::meter_per_second>().x
}

fn in_meters_per_second(speed: Velocity) -> f64 {
    speed.get::<velocity::meter_per_second>()
}

fn beyond_torque(missing: Torque) -> Saturation {
    beyond(missing.get::<torque::newton_meter>())
}

fn beyond_force(missing: Force) -> Saturation {
    beyond(missing.get::<force::newton>())
}

/// From N m and N.
fn yaw_and_thrust(torque: f64, thrust: f64) -> YawThrust {
    YawThrust {
        torque: Torque::new::<torque::newton_meter>(torque),
        thrust: Force::new::<force::newton>(thrust),
    }
}

/// Steering with two of `regulate`'s [`Pid`] controllers: one for how fast the vehicle turns, and one for its speed.
///
/// The error of the heading says how fast the vehicle should turn back, the shortest way. From exactly half a turn off,
/// it turns to one side all the same.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PidSteering {
    loops: Atomic<SteeringLoops>,
    /// What the actuators couldn't give since the last update.
    missing: YawThrust,
}

impl PidSteering {
    /// How it is wired, as a flowchart in the language of [Mermaid](https://mermaid.js.org).
    pub const DIAGRAM: &'static str = SteeringLoops::MERMAID;

    /// Steering that asks for a turn of the heading's error divided by `time_constant`, but for `max_rate` at most.
    ///
    /// `turn` is the controller from a rate in rad/s to a torque in N m, and `speed` the one from a speed in m/s to a
    /// force in N. Their limits should be what the actuators can give. The drag of the water or of the wheels is steady,
    /// so `speed` needs an integral, or the vehicle stays too slow.
    ///
    /// The turn has to be faster than the heading: choose a `time_constant` that is a few times as long as the turn
    /// takes to follow.
    ///
    /// # Errors
    ///
    /// Returns [`ControlError::NonFinite`] if the time constant or the greatest rate is a NaN or an infinity, and
    /// [`ControlError::InvalidParameter`] if one of them is not positive.
    pub fn new(
        time_constant: Time,
        max_rate: AngularVelocity,
        turn: Pid<f64>,
        speed: Pid<f64>,
    ) -> Result<Self, ControlError> {
        for number in [
            time_constant.get::<time::second>(),
            max_rate.get::<angular_velocity::radian_per_second>(),
        ] {
            if !number.is_finite() {
                return Err(ControlError::NonFinite);
            }
            if number <= 0.0 {
                return Err(ControlError::InvalidParameter);
            }
        }
        Ok(Self {
            loops: Atomic(SteeringLoops::new(SteeringLoopsBlocks {
                time_constant,
                max_rate,
                turn: Inhibited(turn),
                speed: Inhibited(speed),
            })),
            missing: YawThrust::default(),
        })
    }
}

impl MotionLaw<HeadingSpeed> for PidSteering {
    fn demand(&mut self, wanted: &HeadingSpeed, now: &FlightState, elapsed: Time) -> Result<YawThrust, ControlFault> {
        let elapsed = elapsed.get::<time::second>();
        let input = SteeringLoopsInput {
            wanted: *wanted,
            now: *now,
            missing: self.missing,
        };
        let demand = self.loops.step(input, elapsed).map_err(|error| match error {
            SteeringLoopsError::TimeStep => time_step_error(elapsed),
            SteeringLoopsError::Turn(error) | SteeringLoopsError::Speed(error) => error,
        })?;
        // A hold counts for one update only.
        self.missing = YawThrust::default();
        Ok(demand)
    }

    fn note_missing(&mut self, missing: &YawThrust) {
        self.missing = *missing;
    }

    fn start_afresh(&mut self) {
        self.loops.reset();
        self.missing = YawThrust::default();
    }

    fn each_loop(&self, see: &mut dyn FnMut(ControlLoop<'_>)) {
        see(ControlLoop::drawn("steering", &self.loops.0));
    }
}

#[cfg(test)]
mod tests {
    use super::{HeadingSpeed, PidSteering, YawThrust};
    use crate::{ControlFault, FlightState, FromPath, Motion, MotionLaw, PathPoint, PathSetpoint};
    use regulate::pid::{Gains, Pid};
    use regulate::{ControlError, OutputLimits};
    use strapdown::uom::si::f64::{Angle, AngularVelocity, Force, Length, Time, Torque, Velocity};
    use strapdown::uom::si::{angle, angular_velocity, force, length, time, torque, velocity};
    use strapdown::{Micros, RollPitchHeading, Rot, Vec3};

    fn degrees(number: f64) -> Angle {
        Angle::new::<angle::degree>(number)
    }

    fn seconds(number: f64) -> Time {
        Time::new::<time::second>(number)
    }

    fn turning(radians_per_second: f64) -> AngularVelocity {
        AngularVelocity::new::<angular_velocity::radian_per_second>(radians_per_second)
    }

    fn speed(meters_per_second: f64) -> Velocity {
        Velocity::new::<velocity::meter_per_second>(meters_per_second)
    }

    /// Level, with its nose at `heading` degrees. It moves to the north and to the east with these speeds in m/s.
    fn moving(heading: f64, north: f64, east: f64) -> FlightState {
        FlightState {
            time: Micros(0),
            position: Vec3::zeros(),
            velocity: Vec3::north_east_down::<velocity::meter_per_second>(north, east, 0.0),
            attitude: Rot::from_roll_pitch_heading(RollPitchHeading {
                heading: degrees(heading),
                ..RollPitchHeading::default()
            }),
            rate: Vec3::zeros(),
            height: Length::new::<length::meter>(0.0),
            dynamic_pressure: None,
        }
    }

    fn wanted(heading: f64, meters_per_second: f64) -> HeadingSpeed {
        HeadingSpeed {
            heading: degrees(heading),
            rate: turning(0.0),
            speed: speed(meters_per_second),
        }
    }

    fn controller(proportional: f64, integral: f64) -> Pid<f64> {
        let gains = Gains::parallel(proportional, integral, 0.0).unwrap();
        Pid::new(gains, OutputLimits::symmetric(1_000.0).unwrap())
    }

    /// It turns back within 2 s, at 0.5 rad/s at most. It has 10 N m for each rad/s, and 20 N for each m/s.
    fn steering(integral: f64) -> PidSteering {
        let (turn, speed) = (controller(10.0, integral), controller(20.0, integral));
        PidSteering::new(seconds(2.0), turning(0.5), turn, speed).unwrap()
    }

    fn numbers(demand: YawThrust) -> [f64; 2] {
        [
            demand.torque.get::<torque::newton_meter>(),
            demand.thrust.get::<force::newton>(),
        ]
    }

    #[track_caller]
    fn check(demand: YawThrust, expected: [f64; 2]) {
        for (found, expected) in numbers(demand).into_iter().zip(expected) {
            assert!((found - expected).abs() < 1e-9, "{found} and not {expected}");
        }
    }

    #[test]
    fn it_turns_the_shortest_way_and_no_faster_than_it_may() {
        let mut law = steering(0.0);
        let mut torque_to = |heading: f64, from: f64| {
            let demand = law
                .demand(&wanted(heading, 0.0), &moving(from, 0.0, 0.0), seconds(0.01))
                .unwrap();
            numbers(demand)[0]
        };
        let ten_degrees = 10.0 * 10.0_f64.to_radians() / 2.0;
        assert!((torque_to(10.0, 0.0) - ten_degrees).abs() < 1e-9);
        assert!((torque_to(-175.0, 175.0) - ten_degrees).abs() < 1e-9);
        assert!((torque_to(175.0, -175.0) + ten_degrees).abs() < 1e-9);
        assert!((torque_to(170.0, 0.0) - 5.0).abs() < 1e-9);
        assert!((torque_to(-170.0, 0.0) + 5.0).abs() < 1e-9);
    }

    #[test]
    fn it_turns_with_the_heading_that_it_should_have() {
        let command = HeadingSpeed {
            rate: turning(0.2),
            ..wanted(30.0, 0.0)
        };
        let demand = steering(0.0)
            .demand(&command, &moving(30.0, 0.0, 0.0), seconds(0.01))
            .unwrap();
        check(demand, [2.0, 0.0]);
    }

    /// To the east at 3 m/s, while a current pushes it to the north.
    #[test]
    fn the_speed_is_the_one_along_the_nose() {
        let demand = steering(0.0)
            .demand(&wanted(90.0, 4.0), &moving(90.0, 2.0, 3.0), seconds(0.01))
            .unwrap();
        check(demand, [0.0, 20.0]);
    }

    #[test]
    fn what_is_missing_stops_only_its_own_integral() {
        let missing = |torque, thrust| YawThrust {
            torque: Torque::new::<torque::newton_meter>(torque),
            thrust: Force::new::<force::newton>(thrust),
        };
        let (command, now) = (
            HeadingSpeed {
                rate: turning(0.1),
                ..wanted(0.0, 1.0)
            },
            moving(0.0, 0.0, 0.0),
        );
        // With 0.1 rad/s and 1 m/s too little, the integrals of 1 add this much in one second.
        for (missing, grown) in [
            (missing(0.0, 0.0), [0.1, 1.0]),
            (missing(5.0, 0.0), [0.0, 1.0]),
            (missing(0.0, 5.0), [0.1, 0.0]),
            (missing(-5.0, -5.0), [0.1, 1.0]),
        ] {
            let mut law = steering(1.0);
            law.note_missing(&missing);
            let demand = law.demand(&command, &now, seconds(1.0)).unwrap();
            check(demand, [1.0 + grown[0], 20.0 + grown[1]]);
        }
    }

    #[test]
    fn an_error_changes_nothing_and_a_fresh_start_forgets_all() {
        let mut law = steering(1.0);
        law.demand(&wanted(10.0, 1.0), &moving(0.0, 0.0, 0.0), seconds(0.1))
            .unwrap();
        let before = law;
        let not_finite = Err(ControlFault::Control(ControlError::NonFinite));
        for (heading, speed) in [(f64::NAN, 1.0), (10.0, f64::NAN)] {
            let failed = law.demand(&wanted(heading, speed), &moving(0.0, 0.0, 0.0), seconds(0.1));
            assert_eq!(failed, not_finite);
            assert_eq!(law, before);
        }
        assert_ne!(law, steering(1.0));
        law.start_afresh();
        assert_eq!(law, steering(1.0));
    }

    #[test]
    fn settings_that_are_not_positive_are_refused() {
        let new = |time, rate| {
            PidSteering::new(seconds(time), turning(rate), controller(1.0, 0.0), controller(1.0, 0.0)).err()
        };
        assert_eq!(new(1.0, 1.0), None);
        for bad in [f64::NAN, f64::INFINITY] {
            assert_eq!([new(bad, 1.0), new(1.0, bad)], [Some(ControlError::NonFinite); 2]);
        }
        for bad in [0.0, -1.0] {
            assert_eq!(
                [new(bad, 1.0), new(1.0, bad)],
                [Some(ControlError::InvalidParameter); 2]
            );
        }
    }

    #[test]
    fn a_motion_that_is_held_turns_no_further() {
        let turn = HeadingSpeed {
            rate: turning(0.2),
            ..wanted(30.0, 2.0)
        };
        assert_eq!(turn.held(), wanted(30.0, 2.0));
        let demand = YawThrust {
            torque: Torque::new::<torque::newton_meter>(3.0),
            thrust: Force::new::<force::newton>(4.0),
        };
        check(HeadingSpeed::without_turning(&demand), [0.0, 4.0]);
    }

    /// The command for a course to the east at 5 m/s.
    fn to_the_east(now: &FlightState) -> HeadingSpeed {
        let place = PathPoint {
            north: Length::default(),
            east: Length::default(),
            height: Length::default(),
        };
        let setpoint = PathSetpoint {
            course: degrees(90.0),
            course_rate: turning(0.1),
            speed: speed(5.0),
            closest: place,
            leg_course: degrees(90.0),
            cross_track: Length::default(),
            remaining: None,
            climb_rate: speed(0.0),
        };
        HeadingSpeed::from_path(&setpoint, now)
    }

    #[test]
    fn on_a_path_the_nose_points_against_the_drift() {
        // It drifts 45 degrees to its right.
        let command = to_the_east(&moving(0.0, 3.0, 3.0));
        assert!((command.heading - degrees(45.0)).get::<angle::degree>().abs() < 1e-9);
        let along_the_nose = command.speed.get::<velocity::meter_per_second>();
        assert!((along_the_nose - 5.0 * 0.5_f64.sqrt()).abs() < 1e-9);
        assert_eq!(command.rate, turning(0.1));
    }

    /// At rest, and also while it is pushed straight back, it just points along the course.
    #[test]
    fn a_vehicle_that_does_not_move_ahead_points_along_the_course() {
        for north in [0.0, -3.0] {
            let command = to_the_east(&moving(0.0, north, 0.0));
            assert!((command.heading - degrees(90.0)).get::<angle::degree>().abs() < 1e-9);
            assert_eq!(command.speed, speed(5.0));
        }
    }
}

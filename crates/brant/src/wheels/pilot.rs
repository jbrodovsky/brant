//! How a robot on wheels goes through a mission.
//!
//! A [`Commander`](crate::Commander) says which [`Manoeuvre`] is next, and a [`DifferentialRobotPilot`] drives it. **It can take the
//! mission of an aircraft.** What an aircraft does in the air, the robot does on the ground, so it goes by the places and leaves out the
//! heights:
//!
//! | Manoeuvre | What the robot does | It is over |
//! |---|---|---|
//! | `Wait` | It stands. | when the commander says so |
//! | `TakeOff`, `Climb` | It stands. | at once |
//! | `Line` | It drives along the line, and more slowly near its end. | when it has been close to the end for a moment |
//! | `Loiter` | It stands where it is, whatever the radius is. | when the time is up |
//! | `Land` | It stands where it is. | when it has been still for a moment |
//! | `Descend` | It stands where it is. | after a while |
//!
//! `Descend` is what the commander asks for when the navigation is lost. An aircraft has to come down then. The robot waits
//! whether the navigation comes back, and goes on if it does. If it doesn't, the robot is disarmed.
//!
//! # When it has arrived
//!
//! The position of the navigation jumps a little with each fix, so a robot at the edge of
//! [`arrival_distance`](DifferentialRobotManoeuvres::arrival_distance) would be there one moment and not the next. It therefore drives on
//! until half of that distance is left, and has arrived once it was within all of it for
//! [`still_time`](DifferentialRobotManoeuvres::still_time) without a break. How far it is to the end of a line, it works out itself, so
//! that it slows down with any path law.
//!
//! **It sees no obstacles.** An aircraft flies over a house, and the robot drives into it. So plan its mission for the ground, with
//! [`Fences`](crate::Fences) around what it has to keep away from.

use strapdown::WheelRates;
use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, Time, Velocity};
use strapdown::uom::si::{acceleration, angle, length, velocity};

use super::{DifferentialRobot, SpeedTurn, WheelMotion};
use crate::stick::{at_most, turning_at_most};
use crate::{
    Allocated, ControlFault, ControlLoop, FlightState, HeadingSpeed, Instruction, Leg, Manoeuvre, Manoeuvres,
    MovingPoint, PathPoint, PointLimits, Progress, Situation, StickInput, Vehicle,
};

/// How fast its speed changes at most while a person steers it by hand, in m/s².
const ACCELERATION_BY_HAND: f64 = 1.0;

/// The numbers with which a robot drives its manoeuvres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DifferentialRobotManoeuvres {
    /// The speed along a line.
    pub line_speed: Velocity,
    /// Near the end of a line, the robot is so slow that it would take this long at its speed to get there.
    pub slowing_time: Time,
    /// It has arrived when it is closer to a place than this for `still_time`, and it stops at half of it. **Take at least four times
    /// what the position of the navigation usually jumps at a fix**, or the robot turns round and round to get there. That jump is much smaller
    /// than the error of a single fix, because the filter weighs each against the IMU.
    pub arrival_distance: Length,
    /// Slower than this, it counts as still. It has to be more than the velocity of the navigation can be off.
    pub still_speed: Velocity,
    /// For how long it has to be close to a place to have arrived, and still until the mission is over.
    pub still_time: Time,
    /// For how long it waits for its navigation to come back before it is disarmed.
    pub waiting_time: Time,
}

/// Drives a [`DifferentialRobot`] through the manoeuvres of a mission. The [module](self) says how.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DifferentialRobotPilot {
    robot: DifferentialRobot,
    numbers: DifferentialRobotManoeuvres,
}

/// What a [`DifferentialRobotPilot`] remembers during a manoeuvre.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct DifferentialRobotMemory {
    /// On a line: whether the end is near.
    is_near: bool,
    /// On a line: since when it has been within the arrival distance.
    there_since: Option<Time>,
    /// At the end of a mission: since when it has been still.
    still_since: Option<Time>,
}

type Order = Instruction<HeadingSpeed, WheelRates>;

/// All wheels held still.
fn stand() -> Order {
    Instruction::Actuators(WheelRates::default())
}

impl DifferentialRobotPilot {
    /// A pilot that drives `robot` with these `numbers`.
    ///
    /// # Errors
    ///
    /// Returns a [`ControlFault::Setting`] that names a number that isn't finite or not more than zero, or if the wheels can't
    /// reach the `line_speed`.
    pub fn new(robot: DifferentialRobot, numbers: DifferentialRobotManoeuvres) -> Result<Self, ControlFault> {
        let all = [
            (numbers.line_speed.value, "line_speed isn't a positive number"),
            (numbers.slowing_time.value, "slowing_time isn't a positive number"),
            (
                numbers.arrival_distance.value,
                "arrival_distance isn't a positive number",
            ),
            (numbers.still_speed.value, "still_speed isn't a positive number"),
            (numbers.still_time.value, "still_time isn't a positive number"),
            (numbers.waiting_time.value, "waiting_time isn't a positive number"),
        ];
        if let Some((_, what)) = all.iter().find(|(number, _)| !(number.is_finite() && *number > 0.0)) {
            return Err(ControlFault::Setting(what));
        }
        robot.max_course_rate(numbers.line_speed, Length::default())?;
        Ok(Self { robot, numbers })
    }

    fn drive_line(
        &self,
        from: PathPoint,
        to: PathPoint,
        now: &Situation,
        memory: &mut DifferentialRobotMemory,
    ) -> (Order, Progress) {
        let left = from.left_to(&to, &PathPoint::of(&now.state));
        memory.is_near |= left < self.numbers.line_speed * self.numbers.slowing_time;
        if memory.is_near {
            return self.arrive(&to, now, &mut memory.there_since);
        }
        // The path laws aim over the ground. The height is that of the start, and nothing follows it.
        let level = |place: PathPoint| PathPoint {
            height: now.start.height,
            ..place
        };
        let follow = Instruction::Follow {
            leg: Leg::Line {
                from: level(from),
                to: level(to),
            },
            speed: self.numbers.line_speed,
        };
        (follow, Progress::InTheAir)
    }

    /// Straight to the place, and slower the closer it is.
    fn arrive(&self, to: &PathPoint, now: &Situation, there_since: &mut Option<Time>) -> (Order, Progress) {
        let way = to.ground() - PathPoint::of(&now.state).ground();
        let distance = Length::new::<length::meter>(way.norm());
        let progress = if distance < self.numbers.arrival_distance {
            let since = *there_since.get_or_insert(now.elapsed);
            done_after(now.elapsed - since, self.numbers.still_time)
        } else {
            *there_since = None;
            Progress::InTheAir
        };
        if progress == Progress::Done || distance < self.numbers.arrival_distance / 2.0 {
            return (stand(), progress);
        }
        let command = HeadingSpeed {
            heading: Angle::new::<angle::radian>(libm::atan2(way.y, way.x)),
            rate: AngularVelocity::default(),
            speed: (distance / self.numbers.slowing_time).min(self.numbers.line_speed),
        };
        (Instruction::Command(command), progress)
    }

    fn stop(&self, now: &Situation, still_since: &mut Option<Time>) -> Progress {
        let speed = now.state.velocity.si().xy().norm();
        if speed > self.numbers.still_speed.get::<velocity::meter_per_second>() {
            *still_since = None;
            return Progress::InTheAir;
        }
        let since = *still_since.get_or_insert(now.elapsed);
        done_after(now.elapsed - since, self.numbers.still_time)
    }
}

fn done_after(elapsed: Time, duration: Time) -> Progress {
    if elapsed >= duration {
        Progress::Done
    } else {
        Progress::InTheAir
    }
}

impl Vehicle for DifferentialRobotPilot {
    type Command = HeadingSpeed;
    type Motion = WheelMotion;
    type Actuators = WheelRates;

    fn motion(
        &mut self,
        command: &HeadingSpeed,
        now: &FlightState,
        elapsed: Time,
    ) -> Result<WheelMotion, ControlFault> {
        self.robot.motion(command, now, elapsed)
    }

    fn allocate(&mut self, demand: &SpeedTurn, now: &FlightState) -> Result<Allocated<WheelRates, ()>, ControlFault> {
        self.robot.allocate(demand, now)
    }

    fn max_course_rate(&self, speed: Velocity, height: Length) -> Result<AngularVelocity, ControlFault> {
        self.robot.max_course_rate(speed, height)
    }

    fn each_loop(&self, see: &mut dyn FnMut(ControlLoop<'_>)) {
        self.robot.each_loop(see);
    }
}

impl Manoeuvres for DifferentialRobotPilot {
    type Memory = DifferentialRobotMemory;

    fn fly(&self, manoeuvre: &Manoeuvre, now: &Situation, memory: &mut DifferentialRobotMemory) -> (Order, Progress) {
        let progress = match *manoeuvre {
            Manoeuvre::Wait => Progress::OnTheGround,
            Manoeuvre::TakeOff { .. } | Manoeuvre::Climb { .. } => Progress::Done,
            Manoeuvre::Line { from, to } => return self.drive_line(from, to, now, memory),
            Manoeuvre::Loiter { duration: None, .. } => Progress::InTheAir,
            Manoeuvre::Loiter {
                duration: Some(duration),
                ..
            } => done_after(now.elapsed, duration),
            Manoeuvre::Land { .. } => self.stop(now, &mut memory.still_since),
            Manoeuvre::Descend => done_after(now.elapsed, self.numbers.waiting_time),
        };
        (stand(), progress)
    }

    /// It can stand anywhere, and drive every line of a [`Mission`](crate::Mission), so nothing is refused, on purpose. A line that is shorter
    /// than the arrival distance is one whose end the robot has already reached. A `Loiter` has no circle to drive, so its centre and
    /// radius can't be wrong: the robot stands where the manoeuvre before has brought it.
    fn check(&self, _manoeuvre: &Manoeuvre) -> Result<(), ControlFault> {
        Ok(())
    }

    fn can_lose_height(&self) -> bool {
        false
    }

    /// It turns and goes ahead or backwards, as far as its missions let it. With the stick in the middle, it stands.
    fn follow_stick(
        &self,
        stick: &StickInput,
        now: &Situation,
        point: &mut MovingPoint,
        elapsed: Time,
    ) -> Option<HeadingSpeed> {
        let most = self.numbers.line_speed;
        let fastest_turn = self.max_course_rate(most, now.state.height).ok()?;
        let stick = StickInput {
            ahead: at_most(stick.ahead, most),
            turn_rate: turning_at_most(stick.turn_rate, fastest_turn),
            ..StickInput::default()
        };
        let nose = now.state.attitude.roll_pitch_heading().heading;
        let limits = PointLimits {
            acceleration: Acceleration::new::<acceleration::meter_per_second_squared>(ACCELERATION_BY_HAND),
            longest_lead: Length::default(),
        };
        let speed = point.step_ahead(&stick, &limits, &now.state, nose, elapsed);
        Some(HeadingSpeed {
            heading: point.heading,
            rate: point.turn_rate,
            speed,
        })
    }
}

#[cfg(test)]
mod tests {
    use strapdown::uom::si::{angular_velocity, time};
    use strapdown::{DifferentialDrive, Micros, Rot, Vec3};

    use super::*;
    use crate::DifferentialRobotProperties;
    use crate::testing::stick;

    fn meters(number: f64) -> Length {
        Length::new::<length::meter>(number)
    }

    fn seconds(number: f64) -> Time {
        Time::new::<time::second>(number)
    }

    fn numbers() -> DifferentialRobotManoeuvres {
        DifferentialRobotManoeuvres {
            line_speed: Velocity::new::<velocity::meter_per_second>(1.0),
            slowing_time: seconds(2.0),
            arrival_distance: meters(0.5),
            still_speed: Velocity::new::<velocity::meter_per_second>(0.1),
            still_time: seconds(1.0),
            waiting_time: seconds(60.0),
        }
    }

    fn pilot(numbers: DifferentialRobotManoeuvres) -> Result<DifferentialRobotPilot, ControlFault> {
        let robot = DifferentialRobot::new(&DifferentialRobotProperties {
            drive: DifferentialDrive::new(meters(0.1), meters(0.5)).unwrap(),
            max_wheel_rate: AngularVelocity::new::<angular_velocity::radian_per_second>(20.0),
            max_turn_rate: AngularVelocity::new::<angular_velocity::radian_per_second>(1.5),
        });
        DifferentialRobotPilot::new(robot.unwrap(), numbers)
    }

    /// So far to the north of the start, with this speed to the north.
    fn at(north: f64, speed: f64, elapsed: f64) -> Situation {
        Situation {
            state: FlightState {
                time: Micros(0),
                position: Vec3::north_east_down::<length::meter>(north, 0.0, 0.0),
                velocity: Vec3::north_east_down::<velocity::meter_per_second>(speed, 0.0, 0.0),
                attitude: Rot::level_north(),
                rate: Vec3::zeros(),
                height: meters(0.0),
                dynamic_pressure: None,
            },
            setpoint: None,
            height_deviation: meters(1.0),
            sink_rate_deviation: Velocity::default(),
            height_above_ground: None,
            start: point(0.0, 0.0),
            start_heading: Angle::default(),
            elapsed: seconds(elapsed),
        }
    }

    fn point(north: f64, height: f64) -> PathPoint {
        PathPoint {
            north: meters(north),
            east: meters(0.0),
            height: meters(height),
        }
    }

    #[test]
    fn numbers_that_cannot_be_are_refused() {
        assert!(pilot(numbers()).is_ok());
        let still = Velocity::default();
        let too_fast = Velocity::new::<velocity::meter_per_second>(100.0);
        for wrong in [
            DifferentialRobotManoeuvres {
                line_speed: still,
                ..numbers()
            },
            DifferentialRobotManoeuvres {
                line_speed: too_fast,
                ..numbers()
            },
            DifferentialRobotManoeuvres {
                slowing_time: seconds(0.0),
                ..numbers()
            },
            DifferentialRobotManoeuvres {
                arrival_distance: meters(-1.0),
                ..numbers()
            },
            DifferentialRobotManoeuvres {
                still_speed: still,
                ..numbers()
            },
            DifferentialRobotManoeuvres {
                still_time: seconds(f64::NAN),
                ..numbers()
            },
            DifferentialRobotManoeuvres {
                waiting_time: seconds(f64::INFINITY),
                ..numbers()
            },
        ] {
            assert!(matches!(pilot(wrong), Err(ControlFault::Setting(_))), "{wrong:?}");
        }
    }

    #[test]
    fn a_line_is_followed_on_the_ground() {
        let line = Manoeuvre::Line {
            from: point(0.0, 30.0),
            to: point(50.0, 60.0),
        };
        let (order, progress) =
            pilot(numbers())
                .unwrap()
                .fly(&line, &at(10.0, 1.0, 10.0), &mut DifferentialRobotMemory::default());
        assert_eq!(progress, Progress::InTheAir);
        let Instruction::Follow { leg, speed } = order else {
            panic!("{order:?}")
        };
        assert_eq!(speed, numbers().line_speed);
        assert_eq!(
            leg,
            Leg::Line {
                from: point(0.0, 0.0),
                to: point(50.0, 0.0),
            }
        );
    }

    /// Also if it has gone too far.
    #[test]
    fn it_slows_down_near_a_place_and_stands_when_it_is_there() {
        let pilot = pilot(numbers()).unwrap();
        for (north, heading, speed) in [(48.0, 0.0, 1.0), (49.0, 0.0, 0.5), (51.0, 180.0, 0.5), (49.6, 0.0, 0.2)] {
            let (order, progress) = pilot.arrive(&point(50.0, 30.0), &at(north, 1.0, 50.0), &mut None);
            assert_eq!(progress, Progress::InTheAir);
            let Instruction::Command(command) = order else {
                panic!("{order:?}")
            };
            assert!((command.heading.get::<angle::degree>() - heading).abs() < 1e-9);
            assert!((command.speed.get::<velocity::meter_per_second>() - speed).abs() < 1e-9);
        }
    }

    /// Here it is within 0.5 m from 49.5 m on, and stands from 49.75 m on.
    #[test]
    fn it_has_arrived_when_it_was_there_for_a_moment() {
        let pilot = pilot(numbers()).unwrap();
        let mut since = None;
        for (north, elapsed, stands, expected) in [
            (49.6, 10.0, false, Progress::InTheAir),
            // The navigation jumps.
            (49.4, 10.9, false, Progress::InTheAir),
            (49.6, 11.0, false, Progress::InTheAir),
            (49.8, 11.9, true, Progress::InTheAir),
            (49.6, 12.0, true, Progress::Done),
        ] {
            let (order, progress) = pilot.arrive(&point(50.0, 30.0), &at(north, 0.2, elapsed), &mut since);
            assert_eq!((order == stand(), progress), (stands, expected), "{elapsed} s");
        }
    }

    /// Nothing in these situations comes from a path law.
    #[test]
    fn it_finds_the_end_of_a_line_without_the_help_of_the_path_law() {
        let pilot = pilot(numbers()).unwrap();
        let line = |from| Manoeuvre::Line {
            from: point(from, 30.0),
            to: point(50.0, 30.0),
        };
        for (from, north, is_near) in [
            (0.0, 47.9, false),
            (0.0, 48.1, true),
            (0.0, 60.0, true),
            (50.0, 0.0, true),
        ] {
            let mut memory = DifferentialRobotMemory::default();
            let (order, _) = pilot.fly(&line(from), &at(north, 1.0, 0.0), &mut memory);
            assert_eq!(
                matches!(order, Instruction::Command(_)),
                is_near,
                "from {from} at {north}"
            );
            assert_eq!(memory.is_near, is_near);
        }
    }

    #[test]
    fn it_stands_during_everything_else() {
        let pilot = pilot(numbers()).unwrap();
        let loiter = |duration| Manoeuvre::Loiter {
            center: point(0.0, 30.0),
            radius: Some(meters(50.0)),
            duration,
        };
        for (manoeuvre, elapsed, expected) in [
            (Manoeuvre::Wait, 100.0, Progress::OnTheGround),
            (Manoeuvre::TakeOff { to: point(0.0, 30.0) }, 0.0, Progress::Done),
            (loiter(None), 1e6, Progress::InTheAir),
            (loiter(Some(seconds(20.0))), 19.0, Progress::InTheAir),
            (loiter(Some(seconds(20.0))), 20.0, Progress::Done),
            (Manoeuvre::Descend, 59.0, Progress::InTheAir),
            (Manoeuvre::Descend, 60.0, Progress::Done),
        ] {
            assert_eq!(pilot.check(&manoeuvre), Ok(()));
            let done = pilot.fly(
                &manoeuvre,
                &at(0.0, 0.0, elapsed),
                &mut DifferentialRobotMemory::default(),
            );
            assert_eq!(done, (stand(), expected), "{manoeuvre:?}");
        }
    }

    #[test]
    fn a_mission_is_over_when_it_has_been_still_for_a_moment() {
        let pilot = pilot(numbers()).unwrap();
        let mut since = None;
        for (speed, elapsed, expected) in [
            (0.05, 0.0, Progress::InTheAir),
            (0.5, 0.9, Progress::InTheAir),
            (0.05, 1.0, Progress::InTheAir),
            (0.05, 1.9, Progress::InTheAir),
            (0.05, 2.0, Progress::Done),
        ] {
            assert_eq!(
                pilot.stop(&at(0.0, speed, elapsed), &mut since),
                expected,
                "{elapsed} s"
            );
        }
    }

    #[test]
    fn by_hand_it_drives_no_faster_than_on_a_mission_and_backwards_too() {
        let pilot = pilot(numbers()).unwrap();
        for (ahead, expected) in [(5.0, 1.0), (-0.3, -0.3), (-5.0, -1.0), (0.0, 0.0)] {
            let now = at(0.0, 0.0, 0.0);
            let mut point = pilot.begin_stick(&now.state);
            let mut told = None;
            for _ in 0..1_000 {
                told = pilot.follow_stick(&stick(ahead, 1.0, 0.0), &now, &mut point, seconds(0.01));
            }
            let speed = told.unwrap().speed.value;
            assert!((speed - expected).abs() < 1e-9, "{speed} and not {expected}");
        }
    }
}

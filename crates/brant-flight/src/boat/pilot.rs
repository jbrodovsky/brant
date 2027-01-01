//! How a boat goes through a mission.
//!
//! A [`Commander`](crate::Commander) says which [`Manoeuvre`] is next, and a [`PropellerBoatPilot`] sails it. **It can take the mission of
//! an aircraft.** The boat goes by the places and leaves out the heights:
//!
//! | Manoeuvre | What the boat does | It is over |
//! |---|---|---|
//! | `Wait` | Its propellers are stopped. | when the commander says so |
//! | `TakeOff`, `Climb` | Its propellers are stopped. | at once |
//! | `Line` | It sails along the line, and more slowly near its end. | when it is close to the end |
//! | `Loiter` | It holds its place, whatever the radius is. | when the time is up |
//! | `Land` | It holds its place. | when it has been there for long enough to be moored |
//! | `Descend` | Its propellers are stopped, and it drifts. | after a while |
//!
//! `Descend` is what the commander asks for when the navigation is lost. An aircraft has to come down then. A boat that doesn't know
//! where it is does the least harm if it doesn't push. If the navigation comes back, it goes on, from wherever it has drifted to. If
//! it doesn't, the boat is disarmed.
//!
//! # How it holds its place
//!
//! It can't push sideways. So it lies as if at anchor, up to
//! [`hold_distance`](PropellerBoatManoeuvres::hold_distance) away from its place:
//!
//! - Within that distance, it keeps its heading and tries not to move. It can do that against a current from ahead or from behind.
//! - A current from the side carries it off. Once it is farther away, it points to its place and pulls back, and keeps that heading. So
//!   it soon lies with its nose against the flow, where it only has to push ahead.
//!
//! **It sees nothing.** An aircraft flies over an island, and the boat runs aground. So plan its mission for the water, with
//! [`Fences`](crate::Fences) around what it has to keep away from.

use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, Time, Velocity};
use strapdown::uom::si::{acceleration, angle, length};

use super::{PropellerBoat, PropellerSpeeds};
use crate::stick::{at_most, turning_at_most};
use crate::{
    Allocated, ControlFault, ControlLoop, FlightState, HeadingSpeed, Instruction, Leg, Manoeuvre, Manoeuvres,
    MovingPoint, PathPoint, PointLimits, Progress, Situation, StickInput, Vehicle, YawThrust,
};

/// How fast its speed changes at most while a person steers it by hand, in m/s².
const ACCELERATION_BY_HAND: f64 = 0.5;

/// The numbers with which a boat sails its manoeuvres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PropellerBoatManoeuvres {
    /// The speed along a line, over the ground.
    pub line_speed: Velocity,
    /// Near a place, the boat is so slow that it would take this long at its speed to get there.
    pub slowing_time: Time,
    /// It has arrived when it is closer to a place than this. It has to be more than the position of the navigation jumps.
    pub arrival_distance: Length,
    /// How far from its place it lies while it holds it. It has to be more than the position of the navigation jumps, or the
    /// boat turns round and round.
    pub hold_distance: Length,
    /// For how long it holds its place at the end of a mission, so that somebody can moor it.
    pub mooring_time: Time,
    /// For how long it waits for its navigation to come back before it is disarmed.
    pub waiting_time: Time,
}

/// Sails a [`PropellerBoat`] through the manoeuvres of a mission. The [module](self) says how.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PropellerBoatPilot {
    boat: PropellerBoat,
    numbers: PropellerBoatManoeuvres,
}

/// What a [`PropellerBoatPilot`] remembers during a manoeuvre.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct PropellerBoatMemory {
    /// On a line: whether the end is near.
    is_near: bool,
    /// While it holds a place: where its nose pointed when it was last on its way there.
    heading: Option<Angle>,
}

type Order = Instruction<HeadingSpeed, PropellerSpeeds>;

/// Both propellers stopped.
fn stop() -> Order {
    Instruction::Actuators(PropellerSpeeds::default())
}

impl PropellerBoatPilot {
    /// A pilot that sails `boat` with these `numbers`.
    ///
    /// # Errors
    ///
    /// Returns a [`ControlFault::Setting`] that names a number that isn't finite or not more than zero.
    pub fn new(boat: PropellerBoat, numbers: PropellerBoatManoeuvres) -> Result<Self, ControlFault> {
        let all = [
            (numbers.line_speed.value, "line_speed isn't a positive number"),
            (numbers.slowing_time.value, "slowing_time isn't a positive number"),
            (
                numbers.arrival_distance.value,
                "arrival_distance isn't a positive number",
            ),
            (numbers.hold_distance.value, "hold_distance isn't a positive number"),
            (numbers.mooring_time.value, "mooring_time isn't a positive number"),
            (numbers.waiting_time.value, "waiting_time isn't a positive number"),
        ];
        if let Some((_, what)) = all.iter().find(|(number, _)| !(number.is_finite() && *number > 0.0)) {
            return Err(ControlFault::Setting(what));
        }
        Ok(Self { boat, numbers })
    }

    fn sail_line(&self, from: PathPoint, to: PathPoint, now: &Situation, is_near: &mut bool) -> (Order, Progress) {
        let left = from.left_to(&to, &PathPoint::of(&now.state));
        *is_near |= left < self.numbers.line_speed * self.numbers.slowing_time;
        if *is_near {
            let (distance, heading) = way_to(&to, now);
            if distance < self.numbers.arrival_distance {
                return (stop(), Progress::Done);
            }
            return (self.approach(distance, heading), Progress::InTheAir);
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

    /// Along `heading`, and slower the less of the `distance` is left.
    fn approach(&self, distance: Length, heading: Angle) -> Order {
        Instruction::Command(HeadingSpeed {
            heading,
            rate: AngularVelocity::default(),
            speed: (distance / self.numbers.slowing_time).min(self.numbers.line_speed),
        })
    }

    /// Lies at `place` as if at anchor.
    fn hold(&self, place: &PathPoint, now: &Situation, last_heading: &mut Option<Angle>) -> Order {
        let (distance, heading) = way_to(place, now);
        let too_far = distance - self.numbers.hold_distance;
        if too_far > Length::default() {
            *last_heading = Some(heading);
            return self.approach(too_far, heading);
        }
        let nose = now.state.attitude.roll_pitch_heading().heading;
        self.approach(Length::default(), *last_heading.get_or_insert(nose))
    }
}

/// How far it is to `place`, and in which direction.
fn way_to(place: &PathPoint, now: &Situation) -> (Length, Angle) {
    let way = place.ground() - PathPoint::of(&now.state).ground();
    (
        Length::new::<length::meter>(way.norm()),
        Angle::new::<angle::radian>(libm::atan2(way.y, way.x)),
    )
}

fn done_after(elapsed: Time, duration: Time) -> Progress {
    if elapsed >= duration {
        Progress::Done
    } else {
        Progress::InTheAir
    }
}

impl Vehicle for PropellerBoatPilot {
    type Command = HeadingSpeed;
    type Motion = HeadingSpeed;
    type Actuators = PropellerSpeeds;

    fn motion(
        &mut self,
        command: &HeadingSpeed,
        now: &FlightState,
        elapsed: Time,
    ) -> Result<HeadingSpeed, ControlFault> {
        self.boat.motion(command, now, elapsed)
    }

    fn allocate(
        &mut self,
        demand: &YawThrust,
        now: &FlightState,
    ) -> Result<Allocated<PropellerSpeeds, YawThrust>, ControlFault> {
        self.boat.allocate(demand, now)
    }

    fn max_course_rate(&self, speed: Velocity, height: Length) -> Result<AngularVelocity, ControlFault> {
        self.boat.max_course_rate(speed, height)
    }

    fn each_loop(&self, see: &mut dyn FnMut(ControlLoop<'_>)) {
        self.boat.each_loop(see);
    }
}

impl Manoeuvres for PropellerBoatPilot {
    type Memory = PropellerBoatMemory;

    fn fly(&self, manoeuvre: &Manoeuvre, now: &Situation, memory: &mut PropellerBoatMemory) -> (Order, Progress) {
        match *manoeuvre {
            Manoeuvre::Wait => (stop(), Progress::OnTheGround),
            Manoeuvre::TakeOff { .. } | Manoeuvre::Climb { .. } => (stop(), Progress::Done),
            Manoeuvre::Line { from, to } => self.sail_line(from, to, now, &mut memory.is_near),
            Manoeuvre::Loiter { center, duration, .. } => {
                let progress = duration.map_or(Progress::InTheAir, |duration| done_after(now.elapsed, duration));
                (self.hold(&center, now, &mut memory.heading), progress)
            }
            Manoeuvre::Land { place } => (
                self.hold(&place, now, &mut memory.heading),
                done_after(now.elapsed, self.numbers.mooring_time),
            ),
            Manoeuvre::Descend => (stop(), done_after(now.elapsed, self.numbers.waiting_time)),
        }
    }

    /// It refuses nothing, on purpose: it can lie anywhere, and sail every line of a [`Mission`](crate::Mission).
    fn check(&self, _manoeuvre: &Manoeuvre) -> Result<(), ControlFault> {
        Ok(())
    }

    fn can_lose_height(&self) -> bool {
        false
    }

    /// It turns and goes ahead or backwards, as far as its missions let it. With the stick in the middle, it drifts with the water.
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
    use strapdown::uom::si::{time, velocity};
    use strapdown::{Micros, RollPitchHeading, Rot, Vec3};

    use super::*;
    use crate::otter;
    use crate::testing::stick;

    fn meters(number: f64) -> Length {
        Length::new::<length::meter>(number)
    }

    fn seconds(number: f64) -> Time {
        Time::new::<time::second>(number)
    }

    fn numbers() -> PropellerBoatManoeuvres {
        PropellerBoatManoeuvres {
            line_speed: Velocity::new::<velocity::meter_per_second>(1.5),
            slowing_time: seconds(4.0),
            arrival_distance: meters(3.0),
            hold_distance: meters(4.0),
            mooring_time: seconds(10.0),
            waiting_time: seconds(60.0),
        }
    }

    fn pilot(numbers: PropellerBoatManoeuvres) -> Result<PropellerBoatPilot, ControlFault> {
        PropellerBoatPilot::new(PropellerBoat::new(&otter::properties()).unwrap(), numbers)
    }

    /// So far to the north and the east of the start, with its nose at this many degrees.
    fn at(north: f64, east: f64, nose: f64, elapsed: f64) -> Situation {
        Situation {
            state: FlightState {
                time: Micros(0),
                position: Vec3::north_east_down::<length::meter>(north, east, 0.0),
                velocity: Vec3::zeros(),
                attitude: Rot::from_roll_pitch_heading(RollPitchHeading {
                    heading: Angle::new::<angle::degree>(nose),
                    ..RollPitchHeading::default()
                }),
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

    /// The heading in degrees and the speed in m/s that the pilot asks for.
    fn command(order: &Order) -> [f64; 2] {
        let Instruction::Command(command) = order else {
            panic!("{order:?}")
        };
        [
            command.heading.get::<angle::degree>(),
            command.speed.get::<velocity::meter_per_second>(),
        ]
    }

    #[test]
    fn numbers_that_cannot_be_are_refused() {
        assert!(pilot(numbers()).is_ok());
        for wrong in [
            PropellerBoatManoeuvres {
                line_speed: Velocity::default(),
                ..numbers()
            },
            PropellerBoatManoeuvres {
                slowing_time: seconds(0.0),
                ..numbers()
            },
            PropellerBoatManoeuvres {
                arrival_distance: meters(-1.0),
                ..numbers()
            },
            PropellerBoatManoeuvres {
                hold_distance: meters(f64::NAN),
                ..numbers()
            },
            PropellerBoatManoeuvres {
                mooring_time: seconds(f64::INFINITY),
                ..numbers()
            },
            PropellerBoatManoeuvres {
                waiting_time: seconds(0.0),
                ..numbers()
            },
        ] {
            assert!(matches!(pilot(wrong), Err(ControlFault::Setting(_))), "{wrong:?}");
        }
    }

    #[test]
    fn a_line_is_followed_without_its_heights_and_ends_slowly() {
        let line = Manoeuvre::Line {
            from: point(0.0, 30.0),
            to: point(50.0, 60.0),
        };
        let pilot = pilot(numbers()).unwrap();
        let mut memory = PropellerBoatMemory::default();
        let (order, progress) = pilot.fly(&line, &at(10.0, 0.0, 0.0, 10.0), &mut memory);
        assert_eq!(progress, Progress::InTheAir);
        let level = Leg::Line {
            from: point(0.0, 0.0),
            to: point(50.0, 0.0),
        };
        assert!(
            matches!(order, Instruction::Follow { leg, .. } if leg == level),
            "{order:?}"
        );

        // It sees by itself that the end is near.
        let (order, _) = pilot.fly(&line, &at(46.0, 0.0, 0.0, 30.0), &mut memory);
        assert_eq!(command(&order), [0.0, 1.0]);
        // Too far, so it turns round.
        let (order, _) = pilot.fly(&line, &at(58.0, 0.0, 0.0, 30.0), &mut memory);
        assert_eq!(command(&order), [180.0, 1.5]);
        let there = pilot.fly(&line, &at(52.0, 0.0, 0.0, 30.0), &mut memory);
        assert_eq!(there, (stop(), Progress::Done));
    }

    #[test]
    fn it_holds_its_place_as_if_at_anchor() {
        let hold = Manoeuvre::Loiter {
            center: point(0.0, 30.0),
            radius: Some(meters(100.0)),
            duration: Some(seconds(20.0)),
        };
        let pilot = pilot(numbers()).unwrap();
        let mut memory = PropellerBoatMemory::default();
        let mut ordered = |north, east, elapsed| pilot.fly(&hold, &at(north, east, 77.0, elapsed), &mut memory);
        // Close to it, the boat keeps the heading that it has.
        let (order, progress) = ordered(1.0, 1.0, 0.0);
        assert!((command(&order)[0] - 77.0).abs() < 1e-9 && command(&order)[1].abs() < 1e-9);
        assert_eq!(progress, Progress::InTheAir);
        // Then it drifts to the east, and pulls back.
        let (order, _) = ordered(0.0, 6.0, 5.0);
        assert_eq!(command(&order), [-90.0, 0.5]);
        // And from then on it keeps that heading.
        let (order, _) = ordered(1.0, 2.0, 6.0);
        assert_eq!(command(&order), [-90.0, 0.0]);
        assert_eq!(ordered(0.0, 0.0, 20.0).1, Progress::Done);
    }

    #[test]
    fn a_lost_boat_stops_its_propellers() {
        let pilot = pilot(numbers()).unwrap();
        let mut memory = PropellerBoatMemory::default();
        for (manoeuvre, elapsed, progress) in [
            (Manoeuvre::Wait, 100.0, Progress::OnTheGround),
            (Manoeuvre::Descend, 59.0, Progress::InTheAir),
            (Manoeuvre::Descend, 60.0, Progress::Done),
            (Manoeuvre::TakeOff { to: point(0.0, 30.0) }, 0.0, Progress::Done),
        ] {
            let found = pilot.fly(&manoeuvre, &at(5.0, 5.0, 0.0, elapsed), &mut memory);
            assert_eq!(found, (stop(), progress), "{manoeuvre:?}");
        }
        let end = Manoeuvre::Land { place: point(0.0, 0.0) };
        let (order, progress) = pilot.fly(&end, &at(0.0, 0.0, 0.0, 9.0), &mut memory);
        assert_eq!((command(&order)[1], progress), (0.0, Progress::InTheAir));
        assert_eq!(pilot.fly(&end, &at(0.0, 0.0, 0.0, 10.0), &mut memory).1, Progress::Done);
        assert!(!pilot.can_lose_height());
    }

    #[test]
    fn by_hand_it_sails_no_faster_than_on_a_mission_and_turns_from_where_its_nose_points() {
        let pilot = pilot(numbers()).unwrap();
        let now = at(0.0, 0.0, 90.0, 0.0);
        let told = |ahead: f64, turn_rate: f64, steps: u32| {
            let mut point = pilot.begin_stick(&now.state);
            let mut told = None;
            for _ in 0..steps {
                told = pilot.follow_stick(&stick(ahead, 5.0, turn_rate), &now, &mut point, seconds(0.01));
            }
            told.unwrap()
        };
        let near = |found: f64, expected: f64| assert!((found - expected).abs() < 1e-9, "{found} and not {expected}");
        near(told(9.0, 0.0, 1_000).speed.value, 1.5);
        near(told(-0.5, 0.0, 1_000).speed.value, -0.5);
        near(told(0.0, 0.0, 1_000).speed.value, 0.0);
        let turning = told(0.0, -0.1, 100);
        near(turning.heading.value, std::f64::consts::FRAC_PI_2 - 0.1);
        near(turning.rate.value, -0.1);
        let fastest = pilot.max_course_rate(numbers().line_speed, meters(0.0)).unwrap();
        near(told(0.0, 9.0, 100).rate.value, fastest.value);
    }
}

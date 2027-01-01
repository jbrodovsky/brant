//! Flying by hand: how fast a person wants the vehicle to move, and the point that moves so.
//!
//! A person with a joystick or a keyboard says how fast to go and to turn. That isn't enough for a vehicle: with nothing but a
//! velocity, wind and small errors carry it away while the stick is in the middle. So a [`MovingPoint`] moves exactly as the
//! [`StickInput`] says, and the vehicle follows it. With the stick in the middle, the point stands still.
//!
//! [`Commander::fly_by_stick`](crate::Commander::fly_by_stick) is where it begins, and
//! [`Manoeuvres::follow_stick`](crate::Manoeuvres::follow_stick) says what each kind of vehicle makes of it.

use orientate::vehicle::wrap_angle;
use strapdown::nalgebra::{Rotation2, Vector2};
use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, Time, Velocity};
use strapdown::uom::si::{acceleration, angle, angular_velocity, length, time, velocity};

use crate::{FlightState, PathPoint};

/// The heading of the point is never farther from that of the vehicle, in radians. A vehicle that can't turn as fast as it
/// should would otherwise go on turning after the stick is back in the middle.
const LONGEST_TURN: f64 = 0.6;

/// How a person wants a vehicle to move, seen from the vehicle: along its nose, to its right and up, whatever its bank.
///
/// Each vehicle takes from it what it can do. A boat has no use for [`up`](Self::up), and no vehicle goes faster than it does on
/// its missions.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct StickInput {
    /// How fast to go where the nose points, negative backwards.
    ///
    /// For a multirotor, a boat and a robot, that is over the ground. For a fixed-wing, it is the airspeed, and zero is that of
    /// its missions.
    pub ahead: Velocity,
    /// How fast to go to the right, negative to the left. Only a multirotor can.
    pub right: Velocity,
    /// How fast to climb, negative to sink.
    pub up: Velocity,
    /// How fast to turn to the right, negative to the left.
    pub turn_rate: AngularVelocity,
}

impl StickInput {
    /// Whether all of its numbers are finite.
    pub fn is_finite(&self) -> bool {
        let Self {
            ahead,
            right,
            up,
            turn_rate,
        } = self;
        [ahead.value, right.value, up.value, turn_rate.value]
            .iter()
            .all(|number| number.is_finite())
    }
}

/// How the [`MovingPoint`] of a vehicle may move.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PointLimits {
    /// How fast its velocity may change. The stick can jump, and the point must not.
    pub acceleration: Acceleration,
    /// How far it may be from the vehicle, over the ground and in height. A vehicle that something holds back shouldn't have to
    /// catch up afterwards.
    pub longest_lead: Length,
}

/// A point that moves as a [`StickInput`] says, for a vehicle to follow.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MovingPoint {
    /// Where it is.
    pub place: PathPoint,
    /// Where the nose of the vehicle should point, or for a fixed-wing its course: clockwise from north, from -180 to 180 degrees.
    pub heading: Angle,
    /// How fast this heading turns, positive to the right.
    pub turn_rate: AngularVelocity,
    /// Its speed to the north.
    pub to_north: Velocity,
    /// Its speed to the east.
    pub to_east: Velocity,
    /// How fast it climbs, negative downwards.
    pub climb_rate: Velocity,
}

impl MovingPoint {
    /// The point for a vehicle in the state `now`: where the vehicle is, and as fast. `heading` is that of its nose or its course.
    pub fn at(now: &FlightState, heading: Angle) -> Self {
        let velocity = now.velocity.si();
        let speed = Velocity::new::<velocity::meter_per_second>;
        Self {
            place: PathPoint::of(now),
            heading,
            turn_rate: AngularVelocity::default(),
            to_north: speed(velocity.x),
            to_east: speed(velocity.y),
            climb_rate: speed(-velocity.z),
        }
    }

    /// Moves it for the time `elapsed` as `stick` says. The vehicle is in the state `now`, with its nose or its course at `heading`.
    /// It doesn't move if that time or one of the `limits` is negative or isn't finite.
    pub fn step(&mut self, stick: &StickInput, limits: &PointLimits, now: &FlightState, heading: Angle, elapsed: Time) {
        let seconds = usable(elapsed.get::<time::second>());
        self.turn(stick.turn_rate, heading, seconds);
        self.speed_up(stick, most_change(limits, seconds));
        self.go(limits.longest_lead, now, seconds);
    }

    /// The same for a vehicle that can only go where its nose points, or backwards. Gives its speed ahead.
    ///
    /// Its velocity turns with it. If that had to follow by the acceleration alone, the vehicle would lose speed in every turn, and go
    /// backwards at the end of a tight one.
    pub(crate) fn step_ahead(
        &mut self,
        stick: &StickInput,
        limits: &PointLimits,
        now: &FlightState,
        nose: Angle,
        elapsed: Time,
    ) -> Velocity {
        let seconds = usable(elapsed.get::<time::second>());
        let most = most_change(limits, seconds);
        let along = |heading: Angle| {
            let (sine, cosine) = libm::sincos(heading.get::<angle::radian>());
            Vector2::new(cosine, sine)
        };
        let has = Vector2::new(self.to_north.value, self.to_east.value).dot(&along(self.heading));
        let speed = has + (stick.ahead.value - has).clamp(-most, most);
        self.turn(stick.turn_rate, nose, seconds);
        let velocity = along(self.heading) * speed;
        self.to_north = Velocity::new::<velocity::meter_per_second>(velocity.x);
        self.to_east = Velocity::new::<velocity::meter_per_second>(velocity.y);
        self.go(limits.longest_lead, now, seconds);
        Velocity::new::<velocity::meter_per_second>(speed)
    }

    fn turn(&mut self, rate: AngularVelocity, of_the_vehicle: Angle, seconds: f64) {
        let turned = self.heading.get::<angle::radian>() + rate.get::<angular_velocity::radian_per_second>() * seconds;
        let vehicle = of_the_vehicle.get::<angle::radian>();
        let ahead = wrap_angle(turned - vehicle).clamp(-LONGEST_TURN, LONGEST_TURN);
        self.heading = Angle::new::<angle::radian>(wrap_angle(vehicle + ahead));
        self.turn_rate = rate;
    }

    /// Brings its velocity towards that of the `stick`, by `most` m/s at most.
    fn speed_up(&mut self, stick: &StickInput, most: f64) {
        let along = Vector2::new(stick.ahead.value, stick.right.value);
        let wanted = Rotation2::new(self.heading.get::<angle::radian>()) * along;
        let has = Vector2::new(self.to_north.value, self.to_east.value);
        let velocity = has + (wanted - has).cap_magnitude(most);
        let climb = self.climb_rate.value + (stick.up.value - self.climb_rate.value).clamp(-most, most);
        self.to_north = Velocity::new::<velocity::meter_per_second>(velocity.x);
        self.to_east = Velocity::new::<velocity::meter_per_second>(velocity.y);
        self.climb_rate = Velocity::new::<velocity::meter_per_second>(climb);
    }

    fn go(&mut self, longest_lead: Length, now: &FlightState, seconds: f64) {
        let meters = Length::new::<length::meter>;
        let vehicle = PathPoint::of(now);
        let velocity = Vector2::new(self.to_north.value, self.to_east.value);
        let most = usable(longest_lead.get::<length::meter>());
        let lead = (self.place.ground() + velocity * seconds - vehicle.ground()).cap_magnitude(most);
        let above = self.place.height.value + self.climb_rate.value * seconds - vehicle.height.value;
        self.place = PathPoint {
            north: vehicle.north + meters(lead.x),
            east: vehicle.east + meters(lead.y),
            height: vehicle.height + meters(above.clamp(-most, most)),
        };
    }
}

/// By how much a velocity may change in this time, in m/s.
fn most_change(limits: &PointLimits, seconds: f64) -> f64 {
    usable(limits.acceleration.get::<acceleration::meter_per_second_squared>() * seconds)
}

/// `number`, or zero if it is negative or isn't finite.
const fn usable(number: f64) -> f64 {
    if number.is_finite() { number.max(0.0) } else { 0.0 }
}

/// `speed`, but no faster than `most` in either direction.
pub(crate) fn at_most(speed: Velocity, most: Velocity) -> Velocity {
    speed.max(-most).min(most)
}

/// `rate`, but no faster than `most` in either direction.
pub(crate) fn turning_at_most(rate: AngularVelocity, most: AngularVelocity) -> AngularVelocity {
    rate.max(-most).min(most)
}

#[cfg(test)]
mod tests {
    use strapdown::{Micros, Rot, Vec3};

    use super::*;
    use crate::testing::{meters, seconds};

    fn speed(meters_per_second: f64) -> Velocity {
        Velocity::new::<velocity::meter_per_second>(meters_per_second)
    }

    fn turning(radians_per_second: f64) -> AngularVelocity {
        AngularVelocity::new::<angular_velocity::radian_per_second>(radians_per_second)
    }

    fn degrees(number: f64) -> Angle {
        Angle::new::<angle::degree>(number)
    }

    fn limits() -> PointLimits {
        PointLimits {
            acceleration: Acceleration::new::<acceleration::meter_per_second_squared>(2.0),
            longest_lead: meters(3.0),
        }
    }

    /// A vehicle that stands still at this place.
    fn at(north: f64, height: f64) -> FlightState {
        FlightState {
            time: Micros(0),
            position: Vec3::north_east_down::<length::meter>(north, 0.0, -height),
            velocity: Vec3::zeros(),
            attitude: Rot::level_north(),
            rate: Vec3::zeros(),
            height: meters(height),
            dynamic_pressure: None,
        }
    }

    /// Moves for so many seconds with a vehicle that is always at the point.
    fn fly(point: &mut MovingPoint, stick: &StickInput, duration: f64) {
        let mut now = at(0.0, 0.0);
        let steps = 100.0 * duration;
        for _ in (0..).take_while(|step| f64::from(*step) < steps) {
            let place = point.place;
            now.position = Vec3::north_east_down::<length::meter>(place.north.value, place.east.value, 0.0);
            now.height = place.height;
            point.step(stick, &limits(), &now, point.heading, seconds(0.01));
        }
    }

    #[test]
    fn it_moves_as_the_stick_says_as_seen_from_the_nose() {
        let mut point = MovingPoint::at(&at(0.0, 10.0), degrees(90.0));
        let stick = StickInput {
            ahead: speed(1.0),
            right: speed(0.5),
            up: speed(-0.5),
            turn_rate: turning(0.0),
        };
        fly(&mut point, &stick, 1.0);
        let [north, east, climb] = [point.to_north, point.to_east, point.climb_rate].map(|speed| speed.value);
        assert!((north + 0.5).abs() < 1e-9 && (east - 1.0).abs() < 1e-9, "{point:?}");
        assert!((climb + 0.5).abs() < 1e-9);
        assert!(
            point.place.east.value > 0.5 && point.place.north.value < -0.2,
            "{point:?}"
        );
    }

    #[test]
    fn its_speed_never_jumps() {
        let mut point = MovingPoint::at(&at(0.0, 10.0), degrees(0.0));
        let stick = StickInput {
            ahead: speed(10.0),
            ..StickInput::default()
        };
        fly(&mut point, &stick, 0.5);
        assert!((point.to_north.value - 1.0).abs() < 1e-9, "{point:?}");
        fly(&mut point, &StickInput::default(), 0.6);
        assert_eq!(point.to_north.value, 0.0);
    }

    #[test]
    fn it_does_not_run_away_from_a_vehicle_that_is_held_back() {
        let stands = at(5.0, 10.0);
        let mut point = MovingPoint::at(&stands, degrees(0.0));
        let stick = StickInput {
            ahead: speed(4.0),
            up: speed(4.0),
            turn_rate: turning(1.0),
            ..StickInput::default()
        };
        for _ in 0..1_000 {
            point.step(&stick, &limits(), &stands, degrees(0.0), seconds(0.01));
        }
        let lead = (point.place.ground() - PathPoint::of(&stands).ground()).norm();
        assert!((lead - 3.0).abs() < 1e-9, "{lead}");
        assert!((point.place.height.value - 13.0).abs() < 1e-9);
        assert!((point.heading.value - LONGEST_TURN).abs() < 1e-9);
    }

    #[test]
    fn it_turns_through_south() {
        let mut point = MovingPoint::at(&at(0.0, 10.0), degrees(179.0));
        let stick = StickInput {
            turn_rate: turning(1.0),
            ..StickInput::default()
        };
        fly(&mut point, &stick, 0.5);
        let expected = 179.0 + 0.5_f64.to_degrees() - 360.0;
        assert!(
            (point.heading.get::<angle::degree>() - expected).abs() < 1e-6,
            "{point:?}"
        );
    }

    /// It turns by more than it could follow with its acceleration.
    #[test]
    fn a_vehicle_that_only_goes_ahead_keeps_its_speed_in_a_turn() {
        let mut now = at(0.0, 0.0);
        let mut point = MovingPoint::at(&now, degrees(0.0));
        let mut told = Velocity::default();
        let mut go = |ahead: f64, duration: u32| {
            let stick = StickInput {
                ahead: speed(ahead),
                turn_rate: turning(3.0),
                ..StickInput::default()
            };
            let mut slowest = f64::INFINITY;
            for _ in 0..duration {
                let nose = point.heading;
                told = point.step_ahead(&stick, &limits(), &now, nose, seconds(0.01));
                now.position =
                    Vec3::north_east_down::<length::meter>(point.place.north.value, point.place.east.value, 0.0);
                slowest = slowest.min(told.value);
            }
            (told.value, slowest)
        };
        assert!((go(1.0, 100).0 - 1.0).abs() < 1e-9);
        assert!((go(1.0, 300).1 - 1.0).abs() < 1e-9);
        // It comes to rest, and never goes backwards.
        let (end, slowest) = go(0.0, 100);
        assert!(end.abs() < 1e-9 && slowest > -1e-9, "{end} {slowest}");
    }

    #[test]
    fn it_stays_where_it_is_with_numbers_that_cannot_be() {
        let now = at(0.0, 10.0);
        let stick = StickInput {
            ahead: speed(1.0),
            up: speed(1.0),
            turn_rate: turning(1.0),
            ..StickInput::default()
        };
        for number in [-1.0, f64::NAN, f64::INFINITY] {
            let mut point = MovingPoint::at(&now, degrees(0.0));
            let (place, heading) = (point.place, point.heading);
            point.step(&stick, &limits(), &now, heading, seconds(number));
            point.step_ahead(&stick, &limits(), &now, heading, seconds(number));
            assert_eq!((point.place, point.heading), (place, heading), "{number}");
            let limits = PointLimits {
                acceleration: Acceleration::new::<acceleration::meter_per_second_squared>(number),
                longest_lead: meters(number),
            };
            point.step(&stick, &limits, &now, heading, seconds(0.01));
            assert_eq!(point.place, place, "{number}");
        }
    }

    #[test]
    fn a_number_that_is_none_is_found() {
        assert!(StickInput::default().is_finite());
        for number in [f64::NAN, f64::INFINITY] {
            let stick = StickInput {
                up: speed(number),
                ..StickInput::default()
            };
            assert!(!stick.is_finite());
        }
    }
}

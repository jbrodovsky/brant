//! Boats that steer with two propellers side by side.
//!
//! They have no rudder: the boat turns because one propeller pushes harder than the other. It needs three parts, and has
//! numbers for all of them in [`otter`](crate::otter):
//!
//! 1. A [`HeadingSpeed`] is what the boat wants. It can be made [from a path](crate::FromPath).
//! 2. [`PidSteering`](crate::PidSteering) makes a [`YawThrust`] from that.
//! 3. A [`PropellerBoat`] makes the speeds of its two propellers from that.
//!
//! # Missions
//!
//! A [`PropellerBoatPilot`](pilot::PropellerBoatPilot) sails the boat through a whole [`Mission`](crate::Mission). A
//! [`Commander`](crate::Commander) starts it, for which the boat has to be still: moored in calm water, or on its trailer.
//!
//! # What it doesn't do
//!
//! It sees nothing: no land, no shallow water, no other boats. It doesn't know the current either, and only corrects for it.

pub mod pilot;

use regulate::ControlError;
use strapdown::uom::si::f64::{AngularVelocity, Force, Length, Time, Torque, Velocity};
use strapdown::uom::si::{angular_velocity, force, length, torque};

use crate::vehicle::PART_OF_COURSE_RATE;
use crate::{Allocated, ControlFault, FlightState, HeadingSpeed, Vehicle, YawThrust};

/// A rest smaller than this comes from rounding, in N.
const NO_REST: f64 = 1e-6;

/// The numbers that describe a [`PropellerBoat`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PropellerBoatProperties {
    /// From the middle of the boat to each propeller, to its side.
    pub side: Length,
    /// The thrust of one propeller for each square of its speed, in N per (rad/s)^2, while it turns forwards.
    pub forward: f64,
    /// The same while it turns backwards. Most push less that way.
    pub backward: f64,
    /// The largest speed forwards.
    pub max_speed: AngularVelocity,
    /// The largest speed backwards, as a positive number.
    pub max_reverse_speed: AngularVelocity,
    /// How fast the boat can turn while it goes along a path.
    pub max_turn_rate: AngularVelocity,
}

/// The speeds of the two propellers, negative backwards.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct PropellerSpeeds {
    /// The one on the left. Alone, it turns the boat to the right.
    pub left: AngularVelocity,
    /// The one on the right.
    pub right: AngularVelocity,
}

/// A boat with one propeller on each side, such as the Otter.
///
/// If its propellers can't give both the turn and the thrust, it gets the turn.
///
/// # Examples
///
/// ```
/// use brant_flight::strapdown::uom::si::f64::{Force, Torque};
/// use brant_flight::strapdown::uom::si::{force, torque};
/// use brant_flight::{ControlFault, PropellerBoat, YawThrust, otter};
///
/// let boat = PropellerBoat::new(&otter::properties())?;
/// let to_the_right = YawThrust {
///     torque: Torque::new::<torque::newton_meter>(10.0),
///     thrust: Force::new::<force::newton>(100.0),
/// };
/// let (speeds, missing) = boat.share(&to_the_right)?;
/// assert!(speeds.left > speeds.right);
/// assert_eq!(missing, YawThrust::default());
/// # Ok::<(), ControlFault>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PropellerBoat {
    properties: PropellerBoatProperties,
}

impl PropellerBoat {
    /// A boat with these `properties`.
    ///
    /// # Errors
    ///
    /// Returns a [`ControlFault::Setting`] that names a number that isn't positive.
    pub fn new(properties: &PropellerBoatProperties) -> Result<Self, ControlFault> {
        let all = [
            (properties.side.value, "side isn't a positive number"),
            (properties.forward, "forward isn't a positive number"),
            (properties.backward, "backward isn't a positive number"),
            (properties.max_speed.value, "max_speed isn't a positive number"),
            (
                properties.max_reverse_speed.value,
                "max_reverse_speed isn't a positive number",
            ),
            (properties.max_turn_rate.value, "max_turn_rate isn't a positive number"),
        ];
        if let Some((_, what)) = all.iter().find(|(number, _)| !(number.is_finite() && *number > 0.0)) {
            return Err(ControlFault::Setting(what));
        }
        Ok(Self {
            properties: *properties,
        })
    }

    /// The speeds of the propellers that come closest to `demand`, and what they leave undone.
    ///
    /// # Errors
    ///
    /// Returns a [`ControlFault`] if a number of `demand` isn't finite.
    pub fn share(&self, demand: &YawThrust) -> Result<(PropellerSpeeds, YawThrust), ControlFault> {
        let torque = demand.torque.get::<torque::newton_meter>();
        let thrust = demand.thrust.get::<force::newton>();
        if !(torque.is_finite() && thrust.is_finite()) {
            return Err(ControlError::NonFinite.into());
        }
        let side = self.properties.side.get::<length::meter>();
        let [least, most] = self.pushes();
        // The left propeller pushes this much more than the middle of both, and the right one as much less.
        let aside = within(torque / (2.0 * side), (least - most) / 2.0, (most - least) / 2.0);
        let middle = within(thrust / 2.0, least + aside.abs(), most - aside.abs());
        let rest = |rest: f64| if rest.abs() < NO_REST { 0.0 } else { rest };
        let missing = YawThrust {
            torque: Torque::new::<torque::newton_meter>(rest(torque - 2.0 * side * aside)),
            thrust: Force::new::<force::newton>(rest(thrust - 2.0 * middle)),
        };
        let speeds = PropellerSpeeds {
            left: self.speed_for(middle + aside),
            right: self.speed_for(middle - aside),
        };
        Ok((speeds, missing))
    }

    /// What one propeller can give, backwards and forwards, in N.
    fn pushes(&self) -> [f64; 2] {
        let properties = &self.properties;
        let square = |speed: AngularVelocity| {
            let speed = speed.get::<angular_velocity::radian_per_second>();
            speed * speed
        };
        [
            -properties.backward * square(properties.max_reverse_speed),
            properties.forward * square(properties.max_speed),
        ]
    }

    /// The speed at which a propeller gives this push, in N.
    fn speed_for(&self, push: f64) -> AngularVelocity {
        let factor = if push > 0.0 {
            self.properties.forward
        } else {
            self.properties.backward
        };
        let speed = libm::sqrt(push.abs() / factor);
        AngularVelocity::new::<angular_velocity::radian_per_second>(libm::copysign(speed, push))
    }
}

/// Not with `clamp`, which panics if rounding puts the lowest above the highest.
const fn within(number: f64, lowest: f64, highest: f64) -> f64 {
    number.max(lowest).min(highest)
}

impl Vehicle for PropellerBoat {
    type Command = HeadingSpeed;
    type Motion = HeadingSpeed;
    type Actuators = PropellerSpeeds;

    fn motion(
        &mut self,
        command: &HeadingSpeed,
        _now: &FlightState,
        _elapsed: Time,
    ) -> Result<HeadingSpeed, ControlFault> {
        Ok(*command)
    }

    fn allocate(
        &mut self,
        demand: &YawThrust,
        _now: &FlightState,
    ) -> Result<Allocated<PropellerSpeeds, YawThrust>, ControlFault> {
        let (actuators, missing) = self.share(demand)?;
        Ok(Allocated { actuators, missing })
    }

    /// The boat's greatest turn rate, less a fifth. It is taken to be the same at every speed.
    fn max_course_rate(&self, _speed: Velocity, _height: Length) -> Result<AngularVelocity, ControlFault> {
        Ok(self.properties.max_turn_rate * PART_OF_COURSE_RATE)
    }
}

#[cfg(test)]
mod tests {
    use std::format;

    use super::*;
    use crate::otter;

    fn demand(torque: f64, thrust: f64) -> YawThrust {
        YawThrust {
            torque: Torque::new::<torque::newton_meter>(torque),
            thrust: Force::new::<force::newton>(thrust),
        }
    }

    /// What the propellers really give at these speeds, in N.
    fn pushes(speeds: PropellerSpeeds) -> [f64; 2] {
        let properties = otter::properties();
        [speeds.left, speeds.right].map(|speed| {
            let speed = speed.get::<angular_velocity::radian_per_second>();
            let factor = if speed > 0.0 {
                properties.forward
            } else {
                properties.backward
            };
            factor * speed.abs() * speed
        })
    }

    #[test]
    fn its_propellers_give_what_is_asked_and_the_turn_first() {
        let boat = PropellerBoat::new(&otter::properties()).unwrap();
        let side = otter::properties().side.value;
        // One gives 119.7 N forwards and 66.7 N backwards.
        for (torque, thrust, gives) in [
            (0.0, 100.0, [0.0, 100.0]),
            (20.0, 100.0, [20.0, 100.0]),
            (-30.0, 0.0, [-30.0, 0.0]),
            (0.0, 1_000.0, [0.0, 239.360_019]),
            (0.0, -1_000.0, [0.0, -133.424_745]),
            (20.0, 1_000.0, [20.0, 239.360_019 - 20.0 / side]),
            (500.0, 100.0, [side * 186.392_382, 52.967_637]),
            (-500.0, -100.0, [-side * 186.392_382, 52.967_637]),
        ] {
            let (speeds, missing) = boat.share(&demand(torque, thrust)).unwrap();
            let [left, right] = pushes(speeds);
            let found = [side * (left - right), left + right];
            let case = format!("{torque} N m and {thrust} N give {found:?}");
            assert!(
                found
                    .iter()
                    .zip(gives)
                    .all(|(found, gives)| (found - gives).abs() < 1e-3),
                "{case}"
            );
            assert!((missing.torque.value - (torque - gives[0])).abs() < 1e-3, "{case}");
            assert!((missing.thrust.value - (thrust - gives[1])).abs() < 1e-3, "{case}");
        }
    }

    #[test]
    fn numbers_that_cannot_be_are_refused() {
        let boat = PropellerBoat::new(&otter::properties()).unwrap();
        for bad in [demand(f64::NAN, 0.0), demand(0.0, f64::INFINITY)] {
            assert_eq!(boat.share(&bad), Err(ControlFault::Control(ControlError::NonFinite)));
        }
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let rate = AngularVelocity::new::<angular_velocity::radian_per_second>(bad);
            let properties = otter::properties();
            for properties in [
                PropellerBoatProperties {
                    side: Length::new::<length::meter>(bad),
                    ..properties
                },
                PropellerBoatProperties {
                    forward: bad,
                    ..properties
                },
                PropellerBoatProperties {
                    backward: bad,
                    ..properties
                },
                PropellerBoatProperties {
                    max_speed: rate,
                    ..properties
                },
                PropellerBoatProperties {
                    max_reverse_speed: rate,
                    ..properties
                },
                PropellerBoatProperties {
                    max_turn_rate: rate,
                    ..properties
                },
            ] {
                assert!(matches!(PropellerBoat::new(&properties), Err(ControlFault::Setting(_))));
            }
        }
    }
}

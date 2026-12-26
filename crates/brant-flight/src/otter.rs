//! The Otter of Maritime Robotics, a boat of 2 m with two propellers: the numbers that a [`PropellerBoat`](crate::PropellerBoat) sails
//! it with.
//!
//! They fit the simulated Otter of `strapdown-physics`, `Boat::otter`, which carries 25 kg. The tests of this crate sail with them, and
//! so does `brant sail`. For another boat, each function says how its numbers were found.

use regulate::OutputLimits;
use regulate::pid::{Gains, Pid};
use strapdown::HealthLimits;
use strapdown::uom::si::f64::{AngularVelocity, Length, Time, Velocity};
use strapdown::uom::si::{angular_velocity, length, time, velocity};

use crate::{ControlFault, PathLaws, PidSteering, PropellerBoatManoeuvres, PropellerBoatProperties, lost_limits, x500};

/// What its two propellers can give together, in N.
const MOST_THRUST: f64 = 239.0;

/// Its largest torque, in N m. One propeller pushes forwards with 120 N then and the other one backwards with 67 N, each 0.395 m
/// from the middle.
const MOST_TORQUE: f64 = 73.0;

/// The size and the propellers of the Otter, from the model of T. I. Fossen, on which the simulated one is based.
///
/// The greatest turn rate is ours. The propellers can turn the boat at 0.35 rad/s without going ahead.
pub fn properties() -> PropellerBoatProperties {
    let turning = AngularVelocity::new::<angular_velocity::radian_per_second>;
    PropellerBoatProperties {
        side: Length::new::<length::meter>(0.395),
        forward: 0.011_08,
        backward: 0.006_445,
        max_speed: turning(103.93),
        max_reverse_speed: turning(101.74),
        max_turn_rate: turning(0.3),
    }
}

/// How it turns to its heading and keeps its speed.
///
/// With the water that moves along, it takes 86 N to speed it up by 1 m/s in a second, and 43 N m to turn it faster by 1 rad/s in a
/// second. The gains make its speed follow within about a second, and its turn within a third of that.
///
/// The turn has to be that fast: at 1.5 m/s and more, the boat doesn't hold its course by itself, but turns ever more to one side.
///
/// # Errors
///
/// None in practice: the numbers are good.
pub fn steering() -> Result<PidSteering, ControlFault> {
    let controller = |proportional: f64, integral: f64, most: f64| {
        let gains = Gains::parallel(proportional, integral, 0.0)?;
        Ok::<_, ControlFault>(Pid::new(gains, OutputLimits::symmetric(most)?))
    };
    Ok(PidSteering::new(
        Time::new::<time::second>(2.0),
        properties().max_turn_rate,
        controller(130.0, 100.0, MOST_TORQUE)?,
        controller(90.0, 60.0, MOST_THRUST)?,
    )?)
}

/// The path laws for a leg at `speed`, which aim 4 s ahead of it, and 2 m at least.
///
/// The boat turns to a new heading within 2 s, and a law that aims closer than twice that goes to and fro across its leg.
///
/// # Errors
///
/// Returns a [`ControlFault`] if `speed` isn't finite.
pub fn path_laws(speed: Velocity) -> Result<PathLaws, ControlFault> {
    let least = Velocity::new::<velocity::meter_per_second>(0.5);
    // Those of the x500 aim 1.25 s ahead, and what they are made of grows with the speed.
    x500::path_laws(speed.max(least) * 3.2)
}

/// How it sails a mission: at 1.5 m/s, which is half of what it can do. So there is something left against a current.
///
/// The distances fit GNSS that is good to 1.5 m.
pub fn manoeuvres() -> PropellerBoatManoeuvres {
    let (meters, seconds) = (Length::new::<length::meter>, Time::new::<time::second>);
    PropellerBoatManoeuvres {
        line_speed: Velocity::new::<velocity::meter_per_second>(1.5),
        slowing_time: seconds(4.0),
        arrival_distance: meters(3.0),
        hold_distance: meters(4.0),
        mooring_time: seconds(10.0),
        waiting_time: seconds(120.0),
    }
}

/// When it counts as lost: if its position is more uncertain than 10 m, or as for any vehicle.
///
/// An aircraft goes on until 50 m, because it can't just stop.
pub fn lost() -> HealthLimits {
    HealthLimits {
        position: Length::new::<length::meter>(10.0),
        ..lost_limits()
    }
}

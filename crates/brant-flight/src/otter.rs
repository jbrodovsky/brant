//! The Otter of Maritime Robotics, a boat of 2 m with two propellers: the numbers that a [`PropellerBoat`](crate::PropellerBoat) sails
//! it with.
//!
//! They fit the simulated Otter of `strapdown-physics`, `Boat::otter`, which carries 25 kg. The tests of this crate sail with them, and
//! so does `brant sail`. For another boat, each function says how its numbers were found.

use regulate::OutputLimits;
use regulate::pid::{Gains, Pid};
use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, Time, Velocity};
use strapdown::uom::si::{acceleration, angle, angular_velocity, length, time, velocity};
use strapdown::{AccelNoise, HealthLimits, Micros, PlanarConfig, TangentPlane};

use crate::{
    ControlFault, LostLimits, PathLaws, PidSteering, PropellerBoatManoeuvres, PropellerBoatProperties, lost_limits,
    x500,
};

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

/// How a [`PidSteering`] turns a boat to its heading and keeps its speed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteeringTuning {
    /// An error of the heading shrinks to about a third in this time.
    pub heading_time: Time,
    /// How much torque each rad/s of a wrong turn asks for, in N m s/rad.
    pub turn: f64,
    /// How fast that torque grows for each rad/s of a wrong turn, in N m/rad.
    pub turn_integral: f64,
    /// How much thrust each m/s of a wrong speed asks for, in N s/m.
    pub speed: f64,
    /// How fast that thrust grows for each m/s of a wrong speed, in N/m.
    pub speed_integral: f64,
}

/// How it turns to its heading and keeps its speed.
///
/// With the water that moves along, it takes 86 N to speed it up by 1 m/s in a second, and 43 N m to turn it faster by 1 rad/s in a
/// second. The gains make its speed follow within about a second, and its turn within a third of that.
///
/// The turn has to be that fast: at 1.5 m/s and more, the boat doesn't hold its course by itself, but turns ever more to one side.
pub fn tuning() -> SteeringTuning {
    SteeringTuning {
        heading_time: Time::new::<time::second>(2.0),
        turn: 130.0,
        turn_integral: 100.0,
        speed: 90.0,
        speed_integral: 60.0,
    }
}

/// What steers it, with its [usual numbers](tuning) and the limits of its propellers.
///
/// # Errors
///
/// None in practice: the numbers are good.
pub fn steering() -> Result<PidSteering, ControlFault> {
    steering_with(&tuning())
}

/// The same with other numbers.
///
/// # Errors
///
/// Returns a [`ControlFault::Setting`] if a number isn't finite or isn't more than zero, but for the integral of the turn, which can
/// be zero. The one of the speed can't, because the drag of the water is steady.
pub fn steering_with(tuning: &SteeringTuning) -> Result<PidSteering, ControlFault> {
    let is_positive = |number: f64| number.is_finite() && number > 0.0;
    for (number, reason) in [
        (
            tuning.heading_time.value,
            "the time for the heading isn't a positive number",
        ),
        (tuning.turn, "the gain of the turn isn't a positive number"),
        (tuning.speed, "the gain of the speed isn't a positive number"),
        (
            tuning.speed_integral,
            "the integral gain of the speed isn't a positive number",
        ),
    ] {
        if !is_positive(number) {
            return Err(ControlFault::Setting(reason));
        }
    }
    if !tuning.turn_integral.is_finite() || tuning.turn_integral < 0.0 {
        return Err(ControlFault::Setting(
            "the integral gain of the turn is below zero, or isn't a number",
        ));
    }
    let controller = |proportional: f64, integral: f64, most: f64| {
        let gains = Gains::parallel(proportional, integral, 0.0)?;
        Ok::<_, ControlFault>(Pid::new(gains, OutputLimits::symmetric(most)?))
    };
    Ok(PidSteering::new(
        tuning.heading_time,
        properties().max_turn_rate,
        controller(tuning.turn, tuning.turn_integral, MOST_TORQUE)?,
        controller(tuning.speed, tuning.speed_integral, MOST_THRUST)?,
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

/// How it sails a mission in a basin or a harbour, where it knows its place to centimetres: at 1 m/s, and as [`manoeuvres`]
/// otherwise.
///
/// The distances are half as long as the boat, and too short for GNSS.
pub fn harbour_manoeuvres() -> PropellerBoatManoeuvres {
    let meters = Length::new::<length::meter>;
    PropellerBoatManoeuvres {
        line_speed: Velocity::new::<velocity::meter_per_second>(1.0),
        arrival_distance: meters(1.0),
        hold_distance: meters(1.5),
        ..manoeuvres()
    }
}

/// When it counts as lost in a basin or a harbour: if its position is more uncertain than its length of 2 m, its velocity than 0.5
/// m/s, or its heading than 20 degrees (RMS). It then stops its propellers.
///
/// **How soon that is depends on what is left.** With a log that shows its speed and its turns, it goes on by its motion for about a
/// hundred metres. With an IMU alone, it is that uncertain after some 1.5 s. It stops if that lasts for another second, so gaps of 2 s
/// in the fixes don't matter. If they are longer, it goes on when they are over.
pub fn harbour_lost() -> LostLimits {
    LostLimits {
        uncertainty: HealthLimits {
            position: Length::new::<length::meter>(2.0),
            velocity: Velocity::new::<velocity::meter_per_second>(0.5),
            heading: Angle::new::<angle::degree>(20.0),
            ..lost_limits().uncertainty
        },
        lasting: Micros(1_000_000),
    }
}

/// How the planar navigation expects it to move on this `plane`, for a boat without GNSS: slowly, and sideways as well.
///
/// The boat rolls and pitches in waves, and the navigation takes it for level. So its accelerometer shows a part of gravity as if
/// the boat sped up. The noise here is large enough for that, in waves of up to 30 cm. The drifts are for a log that is good to 1 %
/// of the way, with a gyroscope.
pub fn planar_config(plane: TangentPlane) -> PlanarConfig {
    PlanarConfig {
        acceleration: Acceleration::new::<acceleration::meter_per_second_squared>(0.5),
        acceleration_time: Time::new::<time::second>(1.0),
        turn_rate_change: AngularVelocity::new::<angular_velocity::radian_per_second>(0.5),
        position_drift: Length::new::<length::meter>(0.05),
        heading_drift: Angle::new::<angle::degree>(0.05),
        accel_noise: AccelNoise::per_root_hertz::<acceleration::meter_per_second_squared>(0.3),
        ..PlanarConfig::new(plane)
    }
}

/// When it counts as lost: if its position is more uncertain than 10 m, or as for any vehicle.
///
/// An aircraft goes on until 50 m, because it can't just stop.
pub fn lost() -> LostLimits {
    LostLimits::from(HealthLimits {
        position: Length::new::<length::meter>(10.0),
        ..lost_limits().uncertainty
    })
}

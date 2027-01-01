//! What a fixed-wing can be told during a mission, and the attitude and thrust with which it does that.

use crate::blocks::Block;
use regulate::ControlError;
use strapdown::uom::si::f64::{Time, Velocity};
use strapdown::uom::si::time;

use super::energy::{EnergyLoopError, EnergyNumbers, Goal};
use super::motion::{MotionLoopError, MotionLoopInput};
use super::{Airflow, CourseSpeedHeight, FixedWing, check_that_all_are_finite};
use crate::fault::time_step_error;
use crate::{AttitudeThrust, ControlFault, FlightState, FromPath, PathSetpoint};

/// What a [`FixedWingPilot`](super::FixedWingPilot) can be told. All but the first are flown straight ahead, with level
/// wings.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FixedWingCommand {
    /// Fly on this course, at this airspeed and height.
    Steer(CourseSpeedHeight),
    /// Climb as steeply as the motor can while the aircraft keeps this airspeed.
    ClimbOut {
        /// The true airspeed.
        airspeed: Velocity,
    },
    /// Switch the motor off, and sink as fast as it takes to keep this airspeed.
    Glide {
        /// The true airspeed.
        airspeed: Velocity,
    },
    /// Switch the motor off, and sink this fast, whatever that does to the airspeed.
    ///
    /// Each second takes some of it, so this is only for the last moments above the ground.
    Flare {
        /// How fast the aircraft should sink. Positive downwards.
        sink_rate: Velocity,
    },
    /// Sink this fast through the air with the motor on, without the navigation, which doesn't know how fast the aircraft sinks.
    ///
    /// The nose and the throttle are where the [properties](super::FixedWingProperties) of the aircraft say, so this is only as exact
    /// as they are.
    Sink {
        /// The true airspeed.
        airspeed: Velocity,
        /// How fast the aircraft should sink. Positive downwards.
        sink_rate: Velocity,
    },
    /// Switch the motor off, and keep the nose where it is in level flight. This is for an aircraft that slides over the ground, and
    /// doesn't need the navigation either.
    Slide,
}

impl FromPath for FixedWingCommand {
    fn from_path(setpoint: &PathSetpoint, now: &FlightState) -> Self {
        Self::Steer(CourseSpeedHeight::from_path(setpoint, now))
    }
}

/// Steeper than any motor can climb, as the climb rate over the airspeed. The energy control gives what the motor has.
const AS_STEEP_AS_IT_CAN: f64 = 1.0;

/// What the energy control should do for `command`, in a turn with this `bank` in rad.
pub(super) fn goal_of(
    command: FixedWingCommand,
    now: FlightState,
    air: Airflow,
    aircraft: EnergyNumbers,
    bank: f64,
) -> Goal {
    let full_thrust = aircraft.full_thrust(air.density);
    let straight = Goal {
        airspeed: 0.0,
        climb_rate: 0.0,
        height_to_go: 0.0,
        bank,
        most_thrust: 0.0,
        is_flaring: false,
        knows_climb: true,
    };
    match command {
        FixedWingCommand::Steer(command) => Goal {
            airspeed: command.airspeed.value,
            climb_rate: command.climb_rate.value,
            height_to_go: (command.height - now.height).value,
            most_thrust: full_thrust,
            ..straight
        },
        FixedWingCommand::ClimbOut { airspeed } => Goal {
            airspeed: airspeed.value,
            climb_rate: airspeed.value * AS_STEEP_AS_IT_CAN,
            most_thrust: full_thrust,
            ..straight
        },
        FixedWingCommand::Glide { airspeed } => Goal {
            airspeed: airspeed.value,
            ..straight
        },
        FixedWingCommand::Flare { sink_rate } => Goal {
            climb_rate: -sink_rate.value,
            is_flaring: true,
            ..straight
        },
        FixedWingCommand::Sink { airspeed, sink_rate } => Goal {
            airspeed: airspeed.value,
            climb_rate: -sink_rate.value,
            // With more, the motor would push an aircraft that is on the ground against what brakes it.
            most_thrust: aircraft.thrust_to_sink(sink_rate.value, airspeed.value, air.density),
            knows_climb: false,
            ..straight
        },
        FixedWingCommand::Slide => Goal {
            is_flaring: true,
            knows_climb: false,
            ..straight
        },
    }
}

impl FixedWing {
    /// The attitude and thrust for `command`, which is held for `elapsed`.
    pub(super) fn obey(
        &mut self,
        command: &FixedWingCommand,
        now: &FlightState,
        elapsed: Time,
    ) -> Result<AttitudeThrust, ControlFault> {
        if let FixedWingCommand::Steer(command) = command {
            check_that_all_are_finite(command, now)?;
        }
        let elapsed = elapsed.get::<time::second>();
        let input = MotionLoopInput {
            command: *command,
            now: *now,
            air: self.airflow(now)?,
        };
        let wanted = self.motion.step(input, elapsed);
        wanted.map_err(|error| control_error(error, elapsed).into())
    }

    /// The true airspeed in m/s, if the sensor has one that the aircraft believes.
    pub(super) fn measured_airspeed(&self, now: &FlightState) -> Option<f64> {
        let air = self.airflow(now).ok();
        air.filter(|air| air.is_measured)
            .map(|Airflow { airspeed, .. }| airspeed)
    }
}

/// Why the diagram refused a step of `elapsed` seconds.
const fn control_error(error: MotionLoopError, elapsed: f64) -> ControlError {
    match error {
        MotionLoopError::Energy(
            EnergyLoopError::LearnedDrag(error) | EnergyLoopError::LearnedPitch(error) | EnergyLoopError::Flare(error),
        ) => error,
        MotionLoopError::TimeStep
        | MotionLoopError::Elapsed(_)
        | MotionLoopError::Energy(EnergyLoopError::TimeStep | EnergyLoopError::Elapsed(_)) => time_step_error(elapsed),
        MotionLoopError::Energy(EnergyLoopError::LastAsked(never)) => match never {},
    }
}

#[cfg(test)]
mod tests {
    use super::FixedWingCommand;
    use crate::{FixedWing, FlightState, aerosonde};
    use strapdown::uom::si::f64::{Angle, Length, Pressure, Time, Velocity};
    use strapdown::uom::si::{angle, pressure, time, velocity};
    use strapdown::{Micros, Rot, Vec3};

    fn meters_per_second(number: f64) -> Velocity {
        Velocity::new::<velocity::meter_per_second>(number)
    }

    /// With its motor off, it can't hold any airspeed without sinking. So it sinks faster for a higher one, also if it
    /// is already faster than the least that it flies at.
    #[test]
    fn a_glide_points_the_nose_lower_for_a_higher_airspeed() {
        // 22 m/s at sea level.
        let now = FlightState {
            time: Micros(0),
            position: Vec3::zeros(),
            velocity: Vec3::north_east_down::<velocity::meter_per_second>(22.0, 0.0, 0.0),
            attitude: Rot::level_north(),
            rate: Vec3::zeros(),
            height: Length::default(),
            dynamic_pressure: Some(Pressure::new::<pressure::pascal>(0.5 * 1.225 * 22.0 * 22.0)),
        };
        let pitch = |airspeed| {
            let mut aircraft = FixedWing::new(&aerosonde::properties(), &aerosonde::response()).unwrap();
            let glide = FixedWingCommand::Glide {
                airspeed: meters_per_second(airspeed),
            };
            let wanted = aircraft.obey(&glide, &now, Time::new::<time::second>(0.02)).unwrap();
            assert!(wanted.thrust.value < 1e-9, "{:?}", wanted.thrust);
            wanted.attitude.roll_pitch_heading().pitch
        };
        let lower = pitch(22.0) - pitch(26.0);
        assert!(lower > Angle::new::<angle::degree>(5.0), "{lower:?}");
    }
}

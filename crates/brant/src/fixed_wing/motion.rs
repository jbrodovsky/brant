//! From a command to an attitude and a thrust, as a diagram: the turn and the energy control side by side.

use crate::blocks::diagram;
use crate::blocks::elements::TimeStep;
use strapdown::uom::si::f64::{Angle, Force};
use strapdown::uom::si::{angle, angular_velocity, force};
use strapdown::{AngularRate, Ltp, RollPitchHeading, Rot, Vec3};

use super::commands::goal_of;
use super::energy::{EnergyLoop, EnergyNumbers, Goal};
use super::turn::{TurnControl, heading_rate};
use super::{Airflow, FixedWingCommand};
use crate::{AttitudeThrust, FlightState};

diagram! {
    /// From what a fixed-wing is told to how it should point and push.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub(super) struct MotionLoop {
        input command: FixedWingCommand;
        input now: FlightState;
        /// How the air comes at the aircraft now.
        input air: Airflow;
        output wanted: AttitudeThrust;

        parameter turn: TurnControl;
        parameter aircraft: EnergyNumbers;
        block elapsed: TimeStep;

        // Step 1: the bank that turns the course.
        function bank: bank_of(turn: TurnControl, command: FixedWingCommand, now: FlightState, air: Airflow) -> f64;
        wire turn -> bank.turn;
        wire command -> bank.command;
        wire now -> bank.now;
        wire air -> bank.air;

        // Step 2: the pitch and the thrust for the height and the airspeed.
        function goal: goal_of(
            command: FixedWingCommand, now: FlightState, air: Airflow, aircraft: EnergyNumbers, bank: f64
        ) -> Goal;
        function present_climb: climb_rate_of(now: FlightState) -> f64;
        block energy: EnergyLoop;
        wire command -> goal.command;
        wire now -> goal.now;
        wire air -> goal.air;
        wire aircraft -> goal.aircraft;
        wire bank -> goal.bank;
        wire now -> present_climb;
        wire goal -> energy.goal;
        wire present_climb -> energy.believed_climb;
        wire air -> energy.air;

        // The aircraft turns with the bank that it has, and not yet with the one that it should have.
        function present_bank: TurnControl::present_bank(turn: TurnControl, now: FlightState, air: Airflow) -> f64;
        function turning: heading_rate(bank: f64, air: Airflow) -> f64;
        function attitude: attitude_and_thrust(
            bank: f64, pitch: f64, thrust: f64, now: FlightState, turning: f64, elapsed: f64
        ) -> AttitudeThrust;
        wire turn -> present_bank.turn;
        wire now -> present_bank.now;
        wire air -> present_bank.air;
        wire present_bank -> turning.bank;
        wire air -> turning.air;
        wire bank -> attitude.bank;
        wire energy.pitch -> attitude.pitch;
        wire energy.thrust -> attitude.thrust;
        wire now -> attitude.now;
        wire turning -> attitude.turning;
        wire elapsed -> attitude.elapsed;
        wire attitude -> wanted;
    }
}

/// The bank for `command`, in rad. All but one of the commands are flown with level wings.
fn bank_of(turn: TurnControl, command: FixedWingCommand, now: FlightState, air: Airflow) -> f64 {
    match command {
        FixedWingCommand::Steer(command) => turn.bank(&command, &now, air),
        FixedWingCommand::ClimbOut { .. }
        | FixedWingCommand::Glide { .. }
        | FixedWingCommand::Flare { .. }
        | FixedWingCommand::Sink { .. }
        | FixedWingCommand::Slide => 0.0,
    }
}

fn climb_rate_of(now: FlightState) -> f64 {
    -now.velocity.si().z
}

/// What the attitude controller should do for a bank and a pitch in rad and a thrust in N, while the heading turns at
/// `turning` in rad/s. `elapsed` is the time until the next call, in s.
fn attitude_and_thrust(
    bank: f64,
    pitch: f64,
    thrust: f64,
    now: FlightState,
    turning: f64,
    elapsed: f64,
) -> AttitudeThrust {
    // An aircraft has no heading of its own to want, so it gets the present one. The attitude is held until the next
    // call, though, and the aircraft turns on. So it is the heading in the middle of that time: with the one at its
    // start, the rudder would hold the turn back.
    let heading = now.attitude.roll_pitch_heading().heading.value + turning * elapsed / 2.0;
    let attitude = Rot::from_roll_pitch_heading(RollPitchHeading {
        roll: Angle::new::<angle::radian>(bank),
        pitch: Angle::new::<angle::radian>(pitch),
        heading: Angle::new::<angle::radian>(heading),
    });
    let rate = Vec3::<Ltp, AngularRate>::north_east_down::<angular_velocity::radian_per_second>(0.0, 0.0, turning);
    AttitudeThrust {
        attitude,
        rate: attitude.inverse() * rate,
        thrust: Force::new::<force::newton>(thrust),
    }
}

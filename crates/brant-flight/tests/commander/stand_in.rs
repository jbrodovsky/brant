//! A vehicle that only pretends to fly: each manoeuvre is over after a second.

use brant_flight::strapdown::uom::si::f64::{AngularVelocity, Force, Length, Time, Velocity};
use brant_flight::strapdown::uom::si::{angular_velocity, length, time, velocity};
use brant_flight::strapdown::{Rot, Vec3};
use brant_flight::{
    Allocated, AttitudeThrust, ControlFault, FlightState, FromPath, Instruction, Leg, Manoeuvre, Manoeuvres,
    MovingPoint, PathSetpoint, Progress, Situation, StickInput, TorqueThrust, Vehicle,
};

/// Its actuators say what it was told to do last.
#[derive(Debug, Clone, Default)]
pub(crate) struct StandIn {
    command: Word,
}

/// The only command that it has.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct Word(pub(crate) &'static str);

/// The one that it can't follow.
pub(crate) const NONSENSE: Word = Word("nonsense");

impl FromPath for Word {
    fn from_path(_: &PathSetpoint, _: &FlightState) -> Self {
        Self("follow a leg")
    }
}

impl Vehicle for StandIn {
    type Command = Word;
    type Motion = AttitudeThrust;
    type Actuators = Word;

    fn motion(&mut self, command: &Word, _: &FlightState, _: Time) -> Result<AttitudeThrust, ControlFault> {
        if *command == NONSENSE {
            return Err(ControlFault::Setting("nonsense"));
        }
        self.command = *command;
        Ok(AttitudeThrust {
            attitude: Rot::level_north(),
            rate: Vec3::zeros(),
            thrust: Force::default(),
        })
    }

    fn allocate(&mut self, _: &TorqueThrust, _: &FlightState) -> Result<Allocated<Word>, ControlFault> {
        Ok(Allocated {
            actuators: self.command,
            missing: Vec3::zeros(),
        })
    }

    fn max_course_rate(&self, _: Velocity, _: Length) -> Result<AngularVelocity, ControlFault> {
        Ok(AngularVelocity::new::<angular_velocity::radian_per_second>(
            f64::INFINITY,
        ))
    }
}

impl Manoeuvres for StandIn {
    /// It has nothing to remember.
    type Memory = ();

    fn fly(&self, manoeuvre: &Manoeuvre, now: &Situation, (): &mut ()) -> (Instruction<Word, Word>, Progress) {
        let instruction = match *manoeuvre {
            Manoeuvre::Wait => Instruction::Actuators(Word("idle")),
            Manoeuvre::TakeOff { .. } => Instruction::Command(Word("take off")),
            Manoeuvre::Line { from, to } => Instruction::Follow {
                leg: Leg::Line { from, to },
                speed: Velocity::new::<velocity::meter_per_second>(10.0),
            },
            Manoeuvre::Loiter { .. } => Instruction::Command(Word("stay")),
            Manoeuvre::Climb { .. } => Instruction::Command(Word("climb")),
            Manoeuvre::Land { .. } => Instruction::Command(Word("land")),
            Manoeuvre::Descend => Instruction::Command(Word("descend")),
        };
        (instruction, progress(manoeuvre, now.elapsed.get::<time::second>()))
    }

    /// It pretends to circle only at a distance of 100 m or more, and to go down by at most 100 m on a line.
    fn check(&self, manoeuvre: &Manoeuvre) -> Result<(), ControlFault> {
        match manoeuvre {
            Manoeuvre::Loiter {
                radius: Some(radius), ..
            } if radius.get::<length::meter>() < 100.0 => Err(ControlFault::Path("the circle is too tight")),
            Manoeuvre::Line { from, to } if (from.height - to.height).get::<length::meter>() > 100.0 => {
                Err(ControlFault::Path("the line is too steep"))
            }
            _ => Ok(()),
        }
    }

    /// It says which way the stick is.
    fn follow_stick(&self, stick: &StickInput, _: &Situation, _: &mut MovingPoint, _: Time) -> Option<Word> {
        Some(if stick.ahead > Velocity::default() {
            Word("by hand, ahead")
        } else {
            Word("by hand")
        })
    }
}

/// It is on the ground in the first quarter of a second of a take-off, and in the last one of a landing. In the one
/// before that, it can't break off the landing any more.
fn progress(manoeuvre: &Manoeuvre, elapsed: f64) -> Progress {
    match manoeuvre {
        Manoeuvre::Loiter { duration: None, .. } => Progress::InTheAir,
        _ if elapsed >= 1.0 => Progress::Done,
        Manoeuvre::Wait => Progress::OnTheGround,
        Manoeuvre::TakeOff { .. } if elapsed < 0.25 => Progress::OnTheGround,
        Manoeuvre::Land { .. } if elapsed >= 0.75 => Progress::OnTheGround,
        Manoeuvre::Land { .. } if elapsed >= 0.5 => Progress::Committed,
        _ => Progress::InTheAir,
    }
}

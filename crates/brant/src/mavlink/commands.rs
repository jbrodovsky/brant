//! What a ground station can ask for, and what the vehicle is asked then.

use brant_msgs::message::{Mode, Refusal, Request};
use mavlink::dialects::common::{COMMAND_INT_DATA, COMMAND_LONG_DATA, MavCmd, MavModeFlag, MavResult};

use crate::mavlink::modes::{request_for, request_for_standard};
use crate::mavlink::vehicle::whole;

/// With this as its second number, a command to disarm means a vehicle in the air too.
const FORCE: f32 = 21_196.0;

/// A command of a ground station, from either of the two messages that have one.
#[derive(Debug, Clone, Copy)]
pub(super) struct Command {
    pub(super) kind: MavCmd,
    /// The first four numbers.
    numbers: [f32; 4],
    /// Whether it names a place.
    has_place: bool,
}

impl From<&COMMAND_LONG_DATA> for Command {
    fn from(command: &COMMAND_LONG_DATA) -> Self {
        let is_place = |number: f32| number.is_finite() && number != 0.0;
        Self {
            kind: command.command,
            numbers: [command.param1, command.param2, command.param3, command.param4],
            has_place: is_place(command.param5) || is_place(command.param6),
        }
    }
}

impl From<&COMMAND_INT_DATA> for Command {
    fn from(command: &COMMAND_INT_DATA) -> Self {
        let is_place = |number: i32| number != i32::MAX && number != 0;
        Self {
            kind: command.command,
            numbers: [command.param1, command.param2, command.param3, command.param4],
            has_place: is_place(command.x) || is_place(command.y),
        }
    }
}

/// What to do about a command.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Decision {
    /// The vehicle decides.
    Ask(Request),
    /// Send the message with this number. The second number says which one of several.
    Show(u32, u8),
    /// It is done already.
    Accept,
    /// Refuse it, and say why.
    Refuse(MavResult, &'static str),
    /// Refuse it without a text, since the answer says it all.
    NotSupported,
}

/// What `command` means for a vehicle in this `mode`, which is `None` if it is disarmed.
pub(super) fn decide(command: &Command, mode: Option<Mode>) -> Decision {
    let [first, second, ..] = command.numbers;
    match command.kind {
        MavCmd::MAV_CMD_COMPONENT_ARM_DISARM => arm_or_disarm(first, second),
        MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH => Decision::Ask(Request::Return),
        MavCmd::MAV_CMD_NAV_LAND if command.has_place => {
            denied("It lands only where it is. Another place needs a mission")
        }
        MavCmd::MAV_CMD_NAV_LAND => Decision::Ask(Request::Land),
        MavCmd::MAV_CMD_DO_PAUSE_CONTINUE if is(first, 0.0) => Decision::Ask(Request::Hold),
        MavCmd::MAV_CMD_DO_PAUSE_CONTINUE if is(first, 1.0) => Decision::Ask(Request::Continue),
        MavCmd::MAV_CMD_DO_PAUSE_CONTINUE => denied("Its number has to be 0 or 1"),
        MavCmd::MAV_CMD_MISSION_START => start_mission(first, mode),
        MavCmd::MAV_CMD_DO_SET_MODE => match (whole(f64::from(first)), whole(f64::from(second))) {
            (Some(flags), Some(number)) => set_mode(flags, number, mode),
            _ => NO_SUCH_MODE,
        },
        MavCmd::MAV_CMD_DO_SET_STANDARD_MODE => whole(f64::from(first))
            .and_then(request_for_standard)
            .map_or(NO_SUCH_MODE, |request| ask_for_mode(request, mode)),
        MavCmd::MAV_CMD_REQUEST_MESSAGE => match (whole(f64::from(first)), whole(f64::from(second))) {
            (Some(message), index) => Decision::Show(message, index.unwrap_or(0)),
            _ => Decision::NotSupported,
        },
        _ => Decision::NotSupported,
    }
}

const NO_SUCH_MODE: Decision = denied("Only Mission, Hold, Return and Land can be asked for");

const fn denied(reason: &'static str) -> Decision {
    Decision::Refuse(MavResult::MAV_RESULT_DENIED, reason)
}

fn is(number: f32, wanted: f32) -> bool {
    (number - wanted).abs() < f32::EPSILON
}

fn arm_or_disarm(arms: f32, force: f32) -> Decision {
    if is(force, FORCE) {
        return denied("Arming and disarming can't be forced");
    }
    if is(arms, 1.0) {
        Decision::Ask(Request::Arm)
    } else if is(arms, 0.0) {
        Decision::Ask(Request::Disarm)
    } else {
        denied("Its number has to be 0 or 1")
    }
}

/// An armed vehicle flies its mission by itself. So this only ends a hold.
fn start_mission(first_item: f32, mode: Option<Mode>) -> Decision {
    if first_item > 0.0 {
        return denied("A mission can only be flown from its beginning");
    }
    match mode {
        None => Decision::Refuse(
            MavResult::MAV_RESULT_TEMPORARILY_REJECTED,
            "It is disarmed. It flies its mission once it is armed",
        ),
        Some(_) => ask_for_mode(Request::Continue, mode),
    }
}

/// What to do about a wish for the mode with this number. The flags have to say that it is one of Brant's own.
fn set_mode(flags: u8, number: u32, mode: Option<Mode>) -> Decision {
    let own = MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED.bits();
    request_for(number)
        .filter(|_| flags & own != 0)
        .map_or(NO_SUCH_MODE, |request| ask_for_mode(request, mode))
}

/// A vehicle that flies its mission has nothing to go on with, and still does what was asked.
const fn ask_for_mode(request: Request, mode: Option<Mode>) -> Decision {
    match (request, mode) {
        (Request::Continue, Some(Mode::TakeOff | Mode::Mission)) => Decision::Accept,
        _ => Decision::Ask(request),
    }
}

/// How MAVLink says what the vehicle has answered to `request`.
pub(super) const fn result_of(request: Request, answer: &Result<(), Refusal>) -> MavResult {
    let Err(refusal) = answer else {
        return MavResult::MAV_RESULT_ACCEPTED;
    };
    match (request, refusal) {
        // A command can come twice, and the second one has nothing left to do.
        (Request::Arm, Refusal::Armed)
        | (Request::Disarm, Refusal::Disarmed)
        | (Request::Hold, Refusal::Already(Mode::Hold))
        | (Request::Return, Refusal::Already(Mode::Return))
        | (Request::Land, Refusal::Already(Mode::Land)) => MavResult::MAV_RESULT_ACCEPTED,
        (_, Refusal::Fault(_)) => MavResult::MAV_RESULT_FAILED,
        (_, Refusal::OutsideFence | Refusal::Already(_)) => MavResult::MAV_RESULT_DENIED,
        _ => MavResult::MAV_RESULT_TEMPORARILY_REJECTED,
    }
}

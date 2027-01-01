//! The modes of a vehicle, as MAVLink counts and names them.

use brant_msgs::message::{CommanderStatus, Mode, Request};
use mavlink::dialects::common::{AVAILABLE_MODES_DATA, MavMessage, MavModeProperty, MavStandardMode};
use mavlink::types::CharArray;

/// One mode.
pub(super) struct ModeEntry {
    /// `None` is that of a disarmed vehicle.
    mode: Option<Mode>,
    name: &'static str,
    standard: MavStandardMode,
    /// What a ground station gets that asks for this mode. The others can't be asked for.
    pub(super) request: Option<Request>,
}

/// Every mode. The number of each is its place in here, so **a new one goes to the end**.
pub(super) const MODES: [ModeEntry; 7] = [
    ModeEntry {
        mode: None,
        name: "Standby",
        standard: MavStandardMode::MAV_STANDARD_MODE_NON_STANDARD,
        request: None,
    },
    ModeEntry {
        mode: Some(Mode::TakeOff),
        name: "Take off",
        standard: MavStandardMode::MAV_STANDARD_MODE_TAKEOFF,
        request: None,
    },
    ModeEntry {
        mode: Some(Mode::Mission),
        name: "Mission",
        standard: MavStandardMode::MAV_STANDARD_MODE_MISSION,
        request: Some(Request::Continue),
    },
    ModeEntry {
        mode: Some(Mode::Hold),
        name: "Hold",
        standard: MavStandardMode::MAV_STANDARD_MODE_NON_STANDARD,
        request: Some(Request::Hold),
    },
    ModeEntry {
        mode: Some(Mode::Return),
        name: "Return",
        standard: MavStandardMode::MAV_STANDARD_MODE_SAFE_RECOVERY,
        request: Some(Request::Return),
    },
    ModeEntry {
        mode: Some(Mode::Land),
        name: "Land",
        standard: MavStandardMode::MAV_STANDARD_MODE_LAND,
        request: Some(Request::Land),
    },
    ModeEntry {
        mode: Some(Mode::Descend),
        name: "Descend",
        standard: MavStandardMode::MAV_STANDARD_MODE_NON_STANDARD,
        request: None,
    },
];

/// What a vehicle does. `None` if it is disarmed.
pub(super) const fn mode_of(status: &CommanderStatus) -> Option<Mode> {
    match status {
        CommanderStatus::Disarmed(_) => None,
        CommanderStatus::Armed(armed) => Some(armed.stage.mode),
    }
}

/// The number of `mode` on the MAVLink side.
pub(super) fn number_of(mode: Option<Mode>) -> u32 {
    (0..)
        .zip(&MODES)
        .find_map(|(number, entry)| (entry.mode == mode).then_some(number))
        .unwrap_or(0)
}

/// What stands for `mode` among the modes that all autopilots have.
pub(super) fn standard_of(mode: Option<Mode>) -> MavStandardMode {
    MODES
        .iter()
        .find(|entry| entry.mode == mode)
        .map_or(MavStandardMode::MAV_STANDARD_MODE_NON_STANDARD, |entry| entry.standard)
}

/// What to ask of the vehicle for the mode with this number.
pub(super) fn request_for(number: u32) -> Option<Request> {
    MODES.get(usize::try_from(number).ok()?)?.request
}

/// What to ask of the vehicle for one of the modes that all autopilots have.
pub(super) fn request_for_standard(number: u32) -> Option<Request> {
    MODES
        .iter()
        .find(|entry| entry.standard as u32 == number && entry.standard as u32 != 0)?
        .request
}

/// The messages that list the modes: the one with this number, counted from 1, or all of them for 0.
pub(super) fn listed(index: u8) -> impl Iterator<Item = MavMessage> {
    let count = u8::try_from(MODES.len()).unwrap_or(u8::MAX);
    (1..=count)
        .zip(&MODES)
        .filter(move |(number, _)| index == 0 || *number == index)
        .map(move |(mode_index, entry)| {
            let properties = if entry.request.is_some() {
                MavModeProperty::empty()
            } else {
                MavModeProperty::MAV_MODE_PROPERTY_NOT_USER_SELECTABLE
            };
            MavMessage::AVAILABLE_MODES(AVAILABLE_MODES_DATA {
                custom_mode: u32::from(mode_index.saturating_sub(1)),
                properties,
                number_modes: count,
                mode_index,
                standard_mode: entry.standard,
                mode_name: CharArray::from(entry.name),
            })
        })
}

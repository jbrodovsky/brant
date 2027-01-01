//! Missions: from a ground station to the vehicle, and back to any ground station that asks.

mod convert;
mod transfer;

pub(super) use convert::{Flyable, Refused, StartPlace, convert, has_moved};
pub(super) use transfer::{Next, Transfer};

use crate::MOST_ITEMS;
use mavlink::dialects::common::{MISSION_ITEM_INT_DATA, MavCmd, MavFrame, MavMissionType};

use crate::mavlink::reader::Peer;

/// An item of a mission as it came, without what is only for its way.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Item {
    command: MavCmd,
    frame: MavFrame,
    /// The first four numbers.
    numbers: [f32; 4],
    x: i32,
    y: i32,
    z: f32,
    autocontinue: u8,
}

impl From<&MISSION_ITEM_INT_DATA> for Item {
    fn from(item: &MISSION_ITEM_INT_DATA) -> Self {
        Self {
            command: item.command,
            frame: item.frame,
            numbers: [item.param1, item.param2, item.param3, item.param4],
            x: item.x,
            y: item.y,
            z: item.z,
            autocontinue: item.autocontinue,
        }
    }
}

impl Item {
    /// The message that brings it to a ground station.
    pub(super) const fn to_message(self, seq: u16, to: Peer) -> MISSION_ITEM_INT_DATA {
        let [param1, param2, param3, param4] = self.numbers;
        MISSION_ITEM_INT_DATA {
            param1,
            param2,
            param3,
            param4,
            x: self.x,
            y: self.y,
            z: self.z,
            seq,
            command: self.command,
            target_system: to.system,
            target_component: to.component,
            frame: self.frame,
            current: 0,
            autocontinue: self.autocontinue,
            mission_type: MavMissionType::MAV_MISSION_TYPE_MISSION,
        }
    }
}

/// The items of a mission as they came.
#[derive(Debug, Clone, Copy, Default)]
pub(super) struct Items {
    items: [Option<Item>; MOST_ITEMS],
    count: usize,
}

impl Items {
    pub(super) fn iter(&self) -> impl Iterator<Item = &Item> {
        self.items.iter().take(self.count).flatten()
    }

    pub(super) fn get(&self, sequence: u16) -> Option<&Item> {
        self.items.get(usize::from(sequence))?.as_ref()
    }

    /// How many there are.
    pub(super) fn count(&self) -> u16 {
        u16::try_from(self.count).unwrap_or(u16::MAX)
    }

    pub(super) const fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// Adds one. The caller has checked that there is room.
    fn push(&mut self, item: Item) {
        if let Some(place) = self.items.get_mut(self.count) {
            *place = Some(item);
            self.count = self.count.saturating_add(1);
        }
    }
}

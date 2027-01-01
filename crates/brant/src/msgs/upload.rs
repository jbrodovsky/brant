//! A mission over the line, item by item. [`brant_msgs::upload`] says how.

use brant_msgs::ToVehicle;
use brant_msgs::message::{MissionItem, MissionRefusal, NumberedItem};

use crate::{MOST_ITEMS, Mission};

/// The messages that bring `mission` to the vehicle. There are none for its fences.
pub fn upload(mission: &Mission) -> impl Iterator<Item = ToVehicle> {
    brant_msgs::upload(mission.items().iter().map(MissionItem::from))
}

/// The number that stands for `mission` on the line: in each of its [items](NumberedItem::mission), and in the
/// [answer](brant_msgs::message::MissionAnswer::mission).
pub fn mission_checksum(mission: &Mission) -> u32 {
    brant_msgs::mission_checksum(mission.items().iter().map(MissionItem::from))
}

/// Puts a mission together from its items, on the vehicle.
#[derive(Debug, Clone)]
pub struct Upload {
    /// The checksum and the count that came with the items so far.
    mission: (u32, u8),
    items: [Option<MissionItem>; MOST_ITEMS],
}

impl Upload {
    /// One that has no items yet.
    pub const fn new() -> Self {
        Self {
            mission: (0, 0),
            items: [None; MOST_ITEMS],
        }
    }

    /// Takes in one item. If that was the last missing one, this returns the mission, or why it is none.
    ///
    /// The items of one mission can come in any order and more than once. An item of another mission begins anew.
    pub fn add(&mut self, numbered: &NumberedItem) -> Option<Result<Mission, MissionRefusal>> {
        let NumberedItem {
            mission,
            count,
            number,
            item,
        } = *numbered;
        if self.mission != (mission, count) {
            *self = Self {
                mission: (mission, count),
                ..Self::new()
            };
        }
        let Some(places) = self.items.get_mut(..usize::from(count)) else {
            return Some(Err(MissionRefusal::Invalid { item: None }));
        };
        let Some(place) = usize::from(number)
            .checked_sub(1)
            .and_then(|index| places.get_mut(index))
        else {
            return Some(Err(MissionRefusal::Invalid { item: Some(number) }));
        };
        *place = Some(item);

        let mut items = [MissionItem::Land; MOST_ITEMS];
        for (item, received) in items.iter_mut().zip(places) {
            *item = (*received)?;
        }
        *self = Self::new();
        let items = items.get(..usize::from(count))?;
        Some(mission_of(items, mission))
    }
}

impl Default for Upload {
    fn default() -> Self {
        Self::new()
    }
}

/// The mission that all its `items` make, if they are those that were sent.
fn mission_of(items: &[MissionItem], sent: u32) -> Result<Mission, MissionRefusal> {
    if brant_msgs::mission_checksum(items.iter().copied()) != sent {
        return Err(MissionRefusal::WrongChecksum);
    }
    let mut converted = [crate::MissionItem::Land; MOST_ITEMS];
    converted.iter_mut().zip(items).for_each(|(to, from)| *to = from.into());
    let converted = converted.get(..items.len()).unwrap_or_default();
    Ok(Mission::new(converted)?)
}

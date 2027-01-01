//! A mission over the line, item by item.
//!
//! Linux sends every item of a mission once, and waits for the [answer](crate::message::MissionAnswer). If none comes, it
//! sends them all again. That is the whole protocol: there is no beginning, no end and no answer to a single item,
//! because each [`NumberedItem`] says to which mission it belongs and how many there are.
//!
//! The vehicle puts the items in their places until none is missing. The mission that it had before stays until then.

use crc::{CRC_32_ISO_HDLC, Crc};

use crate::ToVehicle;
use crate::message::{MissionItem, NumberedItem};

/// CRC-32, and not the CRC-32C of a frame. The same one would miss just the damage that the frame's has missed.
const CHECKSUM: Crc<u32> = Crc::<u32>::new(&CRC_32_ISO_HDLC);

/// The messages that bring the mission with these `items` to the vehicle. Brant takes at most 32 items.
pub fn upload(items: impl Iterator<Item = MissionItem> + Clone) -> impl Iterator<Item = ToVehicle> {
    let mission = mission_checksum(items.clone());
    let count = u8::try_from(items.clone().count()).unwrap_or(u8::MAX);
    (1..=count).zip(items).map(move |(number, item)| {
        ToVehicle::MissionItem(NumberedItem {
            mission,
            count,
            number,
            item,
        })
    })
}

/// The number that stands for the mission with these `items` on the line: in each of its [items](NumberedItem::mission), and in the
/// [answer](crate::message::MissionAnswer::mission).
///
/// Each item is a byte for its kind and three numbers of 8 bytes, with the lowest byte first. The numbers that a kind doesn't
/// have are zero.
pub fn mission_checksum(items: impl Iterator<Item = MissionItem>) -> u32 {
    let mut digest = CHECKSUM.digest();
    for item in items {
        let (kind, numbers) = match item {
            MissionItem::TakeOff { height_m } => (0, [height_m, 0.0, 0.0]),
            MissionItem::Waypoint {
                north_m,
                east_m,
                height_m,
            } => (1, [north_m, east_m, height_m]),
            MissionItem::Loiter { duration_s, radius_m } => (2, [duration_s, radius_m, 0.0]),
            MissionItem::Return => (3, [0.0; 3]),
            MissionItem::Land => (4, [0.0; 3]),
        };
        digest.update(&[kind]);
        for number in numbers {
            digest.update(&number.to_le_bytes());
        }
    }
    digest.finalize()
}

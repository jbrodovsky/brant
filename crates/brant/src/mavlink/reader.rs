//! Finds the messages in the bytes from a ground station or a companion computer.

use mavlink::dialects::common::MavMessage;
use mavlink::{MAV_STX, MAV_STX_V2, MAVLinkV1MessageRaw, MAVLinkV2MessageRaw, MavlinkVersion, Message};

/// The bytes before the payload in the two versions of MAVLink, and those of the checksum after it.
const HEADER_LENGTH_1: usize = 6;
const HEADER_LENGTH: usize = 10;
const CHECKSUM_LENGTH: usize = 2;
/// How long the signature is that a frame can end with, and the flag that says that there is one.
const SIGNATURE_LENGTH: usize = 13;
const IS_SIGNED: u8 = 1;
/// The longest frame: a header, 255 bytes, a checksum and a signature.
const LONGEST: usize = 280;

const COMMAND_INT: u32 = 75;
const COMMAND_LONG: u32 = 76;
const MISSION_ITEM_INT: u32 = 73;

/// Who has sent a message, or is to get one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Peer {
    /// Its system id.
    pub system: u8,
    /// Its component id.
    pub component: u8,
}

/// A message that has come, and who sent it.
#[derive(Debug, Clone, PartialEq)]
pub struct Heard {
    /// The sender.
    pub from: Peer,
    /// What it said.
    pub(super) content: Content,
}

/// What came. The [`Adapter`](crate::mavlink::Adapter) answers all of it.
#[derive(Debug, Clone, PartialEq)]
pub(super) enum Content {
    /// A message of the `common` dialect.
    Message(MavMessage),
    /// A command with a number that isn't in the `common` dialect.
    UnknownCommand { number: u16, target: Peer },
    /// The same for an item of a mission.
    UnknownItem { sequence: u16, number: u16, target: Peer },
    /// A message in which another number means nothing.
    Unreadable { message: u32 },
    /// A message of MAVLink 1.
    Version1,
}

/// Puts the bytes of one sender together to messages.
///
/// It takes MAVLink 2. Damaged frames are dropped, and so are messages that aren't in the `common` dialect, since their
/// checksum can't be checked without their definition. A signature is **not** checked: Brant has no keys.
///
/// # Examples
///
/// ```
/// use brant::mavlink::Reader;
///
/// // A heartbeat of QGroundControl.
/// let frame = [
///     253, 9, 0, 0, 0, 255, 190, 0, 0, 0,
///     0, 0, 0, 0, 6, 8, 192, 4, 3, 228, 115,
/// ];
/// let mut reader = Reader::new();
/// let heard: Vec<_> = frame.iter().filter_map(|byte| reader.push(*byte)).collect();
/// assert_eq!(heard.len(), 1);
/// assert_eq!((heard[0].from.system, heard[0].from.component), (255, 190));
/// ```
#[derive(Debug, Clone)]
pub struct Reader {
    bytes: [u8; LONGEST],
    count: usize,
}

impl Reader {
    /// One that hasn't been given a byte yet.
    pub const fn new() -> Self {
        Self {
            bytes: [0; LONGEST],
            count: 0,
        }
    }

    /// Takes the next byte. If a message ends with it, this returns the message.
    pub fn push(&mut self, byte: u8) -> Option<Heard> {
        if self.count == 0 && byte != MAV_STX && byte != MAV_STX_V2 {
            return None;
        }
        *self.bytes.get_mut(self.count)? = byte;
        self.count = self.count.saturating_add(1);
        if self.count < self.frame_length() {
            return None;
        }
        self.count = 0;
        match self.bytes.first() {
            Some(&MAV_STX) => read_version_1(&self.bytes),
            _ => read(&self.bytes),
        }
    }

    /// Forgets the beginning of a frame. This is for datagrams, each of which begins a new one.
    pub const fn restart(&mut self) {
        self.count = 0;
    }

    /// How long the frame is that begins here, as far as it is known yet.
    fn frame_length(&self) -> usize {
        let [start, payload, flags, ..] = self.bytes;
        let (header, signature) = match start {
            MAV_STX => (HEADER_LENGTH_1, 0),
            // The flags have come.
            _ if self.count > 2 && flags & IS_SIGNED != 0 => (HEADER_LENGTH, SIGNATURE_LENGTH),
            _ => (HEADER_LENGTH, 0),
        };
        header
            .saturating_add(usize::from(payload))
            .saturating_add(CHECKSUM_LENGTH)
            .saturating_add(signature)
    }
}

impl Default for Reader {
    fn default() -> Self {
        Self::new()
    }
}

fn read_version_1(bytes: &[u8; LONGEST]) -> Option<Heard> {
    let mut frame = MAVLinkV1MessageRaw::new();
    frame
        .as_mut_slice()
        .iter_mut()
        .zip(bytes)
        .for_each(|(to, from)| *to = *from);
    frame.has_valid_crc::<MavMessage>().then(|| Heard {
        from: Peer {
            system: frame.system_id(),
            component: frame.component_id(),
        },
        content: Content::Version1,
    })
}

fn read(bytes: &[u8; LONGEST]) -> Option<Heard> {
    let mut frame = MAVLinkV2MessageRaw::new();
    frame
        .as_mut_slice()
        .iter_mut()
        .zip(bytes)
        .for_each(|(to, from)| *to = *from);
    let has_unknown_flags = frame.incompatibility_flags() & !IS_SIGNED != 0;
    if has_unknown_flags || !frame.has_valid_crc::<MavMessage>() {
        return None;
    }
    let (message, payload) = (frame.message_id(), frame.payload());
    let content = MavMessage::parse(MavlinkVersion::V2, message, payload)
        .map_or_else(|_| read_by_hand(message, payload), Content::Message);
    let from = Peer {
        system: u8::try_from(frame.system_id()).ok()?,
        component: frame.component_id(),
    };
    Some(Heard { from, content })
}

/// Reads as much of a message as an answer needs. The generated code refuses every message with a number that it doesn't
/// know, and a sender of an unknown command waits for an answer too.
fn read_by_hand(message: u32, payload: &[u8]) -> Content {
    // MAVLink 2 leaves out the zeros at the end.
    let byte = |place: usize| payload.get(place).copied().unwrap_or(0);
    let number = |place: usize| u16::from_le_bytes([byte(place), byte(place.saturating_add(1))]);
    let target = |place: usize| Peer {
        system: byte(place),
        component: byte(place.saturating_add(1)),
    };
    match message {
        COMMAND_INT | COMMAND_LONG => Content::UnknownCommand {
            number: number(28),
            target: target(30),
        },
        MISSION_ITEM_INT => Content::UnknownItem {
            sequence: number(28),
            number: number(30),
            target: target(32),
        },
        _ => Content::Unreadable { message },
    }
}

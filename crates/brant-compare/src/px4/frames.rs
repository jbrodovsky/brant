//! MAVLink 2 over a stream of bytes.

use std::io::{self, ErrorKind, Read};

use mavlink::dialects::common::MavMessage;
use mavlink::{MAV_STX_V2, MAVLinkV2MessageRaw, MavHeader, MavlinkVersion, Message};

/// The bytes before the payload, and those of the checksum after it.
const AROUND_PAYLOAD: usize = 12;
/// How many bytes to ask for at a time.
const CHUNK: usize = 4096;

/// Finds the messages in bytes. What the `common` dialect doesn't have is passed over, and so is what is damaged.
#[derive(Debug, Default)]
pub(super) struct Frames {
    bytes: Vec<u8>,
}

impl Frames {
    /// Adds bytes that have come.
    pub(super) fn push(&mut self, bytes: &[u8]) {
        self.bytes.extend_from_slice(bytes);
    }

    /// Reads once from `source`. Returns false if nothing came in time.
    pub(super) fn read(&mut self, source: &mut impl Read) -> io::Result<bool> {
        let mut chunk = [0; CHUNK];
        match source.read(&mut chunk) {
            Ok(0) => Err(io::Error::new(ErrorKind::UnexpectedEof, "PX4 has closed it")),
            Ok(count) => {
                self.push(chunk.get(..count).unwrap_or_default());
                Ok(true)
            }
            Err(error) if matches!(error.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => Ok(false),
            Err(error) => Err(error),
        }
    }

    /// The next message that is complete.
    pub(super) fn next(&mut self) -> Option<MavMessage> {
        loop {
            let begin = self.bytes.iter().position(|byte| *byte == MAV_STX_V2)?;
            self.bytes.drain(..begin);
            let length = AROUND_PAYLOAD.saturating_add(usize::from(*self.bytes.get(1)?));
            if self.bytes.len() < length {
                return None;
            }
            let mut raw = MAVLinkV2MessageRaw::new();
            let frame = self.bytes.iter().take(length);
            raw.as_mut_slice()
                .iter_mut()
                .zip(frame)
                .for_each(|(to, from)| *to = *from);
            if !raw.has_valid_crc::<MavMessage>() {
                // It can be a message of another dialect, or a byte that only looks like a beginning.
                self.bytes.drain(..1);
                continue;
            }
            self.bytes.drain(..length);
            if let Ok(message) = MavMessage::parse(MavlinkVersion::V2, raw.message_id(), raw.payload()) {
                return Some(message);
            }
        }
    }
}

/// Numbers messages and turns them into bytes.
#[derive(Debug)]
pub(super) struct Writer {
    header: MavHeader,
}

impl Writer {
    /// One that speaks as this `system` and `component`.
    pub(super) fn new(system_id: u8, component_id: u8) -> Self {
        Self {
            header: MavHeader {
                system_id: system_id.into(),
                component_id,
                sequence: 0,
            },
        }
    }

    /// The bytes of `message`.
    pub(super) fn write(&mut self, message: &MavMessage) -> Vec<u8> {
        let mut raw = MAVLinkV2MessageRaw::new();
        raw.serialize_message(self.header, message);
        self.header.sequence = self.header.sequence.wrapping_add(1);
        raw.raw_bytes().to_vec()
    }
}

#[cfg(test)]
mod tests {
    use mavlink::dialects::common::{COMMAND_LONG_DATA, HIL_ACTUATOR_CONTROLS_DATA};

    use super::*;

    #[test]
    fn messages_come_back_whole_from_any_pieces() {
        let controls = MavMessage::HIL_ACTUATOR_CONTROLS(HIL_ACTUATOR_CONTROLS_DATA {
            time_usec: 123,
            ..HIL_ACTUATOR_CONTROLS_DATA::default()
        });
        let command = MavMessage::COMMAND_LONG(COMMAND_LONG_DATA::default());
        let mut writer = Writer::new(1, 200);
        // What isn't a message is passed over.
        let bytes = [vec![1, 2, 3], writer.write(&controls), writer.write(&command)].concat();
        for size in [1, 7, bytes.len()] {
            let mut frames = Frames::default();
            let mut found = Vec::new();
            for piece in bytes.chunks(size) {
                frames.push(piece);
                while let Some(message) = frames.next() {
                    found.push(message);
                }
            }
            assert_eq!(found, [controls.clone(), command.clone()]);
        }
    }

    #[test]
    fn a_damaged_message_is_passed_over() {
        let message = MavMessage::COMMAND_LONG(COMMAND_LONG_DATA::default());
        let mut writer = Writer::new(1, 200);
        let mut damaged = writer.write(&message);
        *damaged.last_mut().unwrap() ^= 1;
        let mut frames = Frames::default();
        frames.push(&damaged);
        frames.push(&writer.write(&message));
        assert_eq!(frames.next(), Some(message));
        assert_eq!(frames.next(), None);
    }
}

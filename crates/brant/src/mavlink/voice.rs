//! What goes out, and the words in it.

use core::fmt::{self, Write as _};

use brant_msgs::ToVehicle;
use mavlink::dialects::common::{COMMAND_ACK_DATA, MavMessage, MavResult, MavSeverity, STATUSTEXT_DATA};
use mavlink::types::CharArray;
use mavlink::{MAVLinkV2MessageRaw, MavHeader, MavlinkVersion, MessageData};
use strapdown::Micros;

use crate::mavlink::parameters::ParameterWish;
use crate::mavlink::reader::Peer;

/// The component id of an autopilot.
pub(super) const AUTOPILOT: u8 = 1;
/// How many bytes of a text go into one message.
const CHUNK: usize = 50;
/// How long a text can be. What is longer is cut off.
const LONGEST_TEXT: usize = 250;

/// Something that the [`Adapter`](crate::mavlink::Adapter) wants to be sent.
#[derive(Debug, Clone)]
pub enum Output {
    /// To the vehicle, over its line.
    Vehicle(ToVehicle),
    /// To everybody who speaks MAVLink.
    Ground(Frame),
    /// To whoever has the vehicle: a ground station wants to set a parameter. It waits for the answer.
    Parameter(ParameterWish),
}

/// The bytes of one MAVLink message.
#[derive(Debug, Clone)]
pub struct Frame(MAVLinkV2MessageRaw);

impl Frame {
    /// The bytes to send, at most 280.
    pub fn as_bytes(&self) -> &[u8] {
        self.0.raw_bytes()
    }
}

/// Numbers the messages of the vehicle, and turns them into bytes.
#[derive(Debug, Clone)]
pub(super) struct Voice {
    system: u8,
    sequence: u8,
    /// The number of the last text that needed more than one message.
    text: u16,
}

impl Voice {
    pub(super) const fn new(system: u8) -> Self {
        Self {
            system,
            sequence: 0,
            text: 0,
        }
    }

    pub(super) const fn system(&self) -> u8 {
        self.system
    }

    pub(super) fn say(&mut self, message: &MavMessage, out: &mut impl FnMut(Output)) {
        let mut frame = MAVLinkV2MessageRaw::new();
        frame.serialize_message(self.header(), message);
        out(Output::Ground(Frame(frame)));
    }

    /// Answers a command. The number of the command can be one that `common` doesn't have.
    pub(super) fn answer(&mut self, command: u16, result: MavResult, to: Peer, out: &mut impl FnMut(Output)) {
        let mut frame = MAVLinkV2MessageRaw::new();
        frame.serialize_message_data(self.header(), &CommandAnswer { command, result, to });
        out(Output::Ground(Frame(frame)));
    }

    /// Sends a text for a person.
    pub(super) fn tell(&mut self, severity: MavSeverity, words: fmt::Arguments<'_>, out: &mut impl FnMut(Output)) {
        let mut text = Text::new();
        // It never fails: what doesn't fit is left out.
        let _ = text.write_fmt(words);
        let bytes = text.as_bytes();
        let id = if bytes.len() > CHUNK {
            self.text = self.text.checked_add(1).unwrap_or(1);
            self.text
        } else {
            0
        };
        for (chunk_seq, chunk) in (0..).zip(bytes.chunks(CHUNK)) {
            let mut text = [0; CHUNK];
            text.iter_mut().zip(chunk).for_each(|(to, from)| *to = *from);
            let message = STATUSTEXT_DATA {
                severity,
                text: CharArray::new(text),
                id,
                chunk_seq,
            };
            self.say(&MavMessage::STATUSTEXT(message), out);
        }
        // A text ends with a zero. If its last message is full, the zero needs another one.
        if id != 0 && bytes.len().is_multiple_of(CHUNK) {
            let end = STATUSTEXT_DATA {
                severity,
                text: CharArray::new([0; CHUNK]),
                id,
                chunk_seq: u8::try_from(bytes.len().div_euclid(CHUNK)).unwrap_or(u8::MAX),
            };
            self.say(&MavMessage::STATUSTEXT(end), out);
        }
    }

    fn header(&mut self) -> MavHeader {
        let sequence = self.sequence;
        self.sequence = sequence.wrapping_add(1);
        MavHeader {
            system_id: u32::from(self.system),
            component_id: AUTOPILOT,
            sequence,
        }
    }
}

/// A `COMMAND_ACK`. That of the `mavlink` crate has no room for a command that isn't in its dialect.
#[derive(Debug, Clone, Copy)]
struct CommandAnswer {
    command: u16,
    result: MavResult,
    to: Peer,
}

impl MessageData for CommandAnswer {
    type Message = MavMessage;

    const ID: u32 = COMMAND_ACK_DATA::ID;
    const NAME: &'static str = COMMAND_ACK_DATA::NAME;
    const EXTRA_CRC: u8 = COMMAND_ACK_DATA::EXTRA_CRC;
    const ENCODED_LEN: usize = COMMAND_ACK_DATA::ENCODED_LEN;

    fn ser(&self, _: MavlinkVersion, payload: &mut [u8]) -> usize {
        let [low, high] = self.command.to_le_bytes();
        // The progress and the second result are zero.
        let bytes = [
            low,
            high,
            self.result as u8,
            0,
            0,
            0,
            0,
            0,
            self.to.system,
            self.to.component,
        ];
        payload.iter_mut().zip(bytes).for_each(|(to, from)| *to = from);
        bytes.len()
    }

    fn deser(version: MavlinkVersion, payload: &[u8]) -> Result<Self, mavlink::error::ParserError> {
        COMMAND_ACK_DATA::deser(version, payload).map(|answer| Self {
            command: answer.command as u16,
            result: answer.result,
            to: Peer {
                system: answer.target_system,
                component: answer.target_component,
            },
        })
    }
}

/// A text without a heap.
struct Text {
    bytes: [u8; LONGEST_TEXT],
    length: usize,
}

impl Text {
    const fn new() -> Self {
        Self {
            bytes: [0; LONGEST_TEXT],
            length: 0,
        }
    }

    fn as_bytes(&self) -> &[u8] {
        self.bytes.get(..self.length).unwrap_or_default()
    }
}

impl fmt::Write for Text {
    fn write_str(&mut self, words: &str) -> fmt::Result {
        for letter in words.chars() {
            let mut buffer = [0; 4];
            let bytes = letter.encode_utf8(&mut buffer).as_bytes();
            let end = self.length.saturating_add(bytes.len());
            let Some(place) = self.bytes.get_mut(self.length..end) else {
                // Nothing may follow a letter that was left out.
                self.length = self.length.max(LONGEST_TEXT);
                return Ok(());
            };
            place.copy_from_slice(bytes);
            self.length = end;
        }
        Ok(())
    }
}

/// Remembers what was said lately, so that a text about something that comes many times a second isn't sent as often.
#[derive(Debug, Clone, Default)]
pub(super) struct Lately([Option<(u32, Micros)>; 16]);

impl Lately {
    /// Whether what has this number is worth a text at the time `now`: it is new, or was said long ago.
    pub(super) fn is_news(&mut self, number: u32, now: Micros) -> bool {
        /// How long nothing is said a second time.
        const QUIET: Micros = Micros(30_000_000);
        let is_recent = |said: &(u32, Micros)| now.since(said.1).is_some_and(|age| age < QUIET);
        if self.0.iter().flatten().any(|said| said.0 == number && is_recent(said)) {
            return false;
        }
        let oldest = self.0.iter_mut().min_by_key(|said| match said {
            Some((said, _)) if *said == number => Micros(0),
            Some((_, at)) => Micros(at.0.saturating_add(1)),
            None => Micros(0),
        });
        if let Some(place) = oldest {
            *place = Some((number, now));
        }
        true
    }
}

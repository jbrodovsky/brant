//! The lidar RPLIDAR C1.

use std::collections::VecDeque;

use crate::map::{Beam, LaserScan};
use num_traits::ToPrimitive;
use strapdown::Micros;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::length::millimeter;

use crate::devices::Sent;

const POINTS: usize = 40;

/// The number of the mode with the dense format, which a C1 recommends.
const DENSE: u8 = 1;

/// It doesn't listen for so long after it was stopped.
const DEAF: Micros = Micros(10_000);

/// The lidar RPLIDAR C1. It measures only after it was told to, and only in the mode that it recommends.
///
/// The format is that of [the protocol][manual]. It doesn't say when a packet is sent, nor whether the angle in it is that of its
/// first point. Here a packet leaves as soon as its last point is measured, and the angle is that of the first.
///
/// It knows the requests to stop, to name its recommended mode, and to start in a mode. It answers no others.
///
/// [manual]: https://bucket-download.slamtec.com/092a529bc9e38724c498739392f196b46c0958ce/LR001_SLAMTEC_rplidar_S&C%20series_protocol_v2.8_cn.pdf
#[derive(Clone, Debug, Default)]
pub struct Rplidar {
    /// Requests that aren't complete.
    received: Vec<u8>,
    deaf_until: Micros,
    is_measuring: bool,
    /// The next packet is the first since it was started.
    begins: bool,
    /// Points that wait until there are enough for a packet.
    waiting: VecDeque<Beam>,
}

impl Rplidar {
    /// A lidar that stands still.
    pub fn new() -> Self {
        Self::default()
    }

    /// Takes its power away and gives it back: it stands still again.
    pub fn restart(&mut self) {
        *self = Self::default();
    }

    /// Whether it turns and measures.
    pub const fn is_measuring(&self) -> bool {
        self.is_measuring
    }

    /// Takes requests that come at `now`, and gives the bytes with which it answers.
    pub fn receive(&mut self, bytes: &[u8], now: Micros) -> Vec<u8> {
        if now < self.deaf_until {
            return Vec::new();
        }
        self.received.extend(bytes);
        let mut answers = Vec::new();
        while let Some((command, body)) = self.next_request() {
            match (command, body.as_slice()) {
                (0x25, _) => {
                    self.restart();
                    self.deaf_until = Micros(now.0.saturating_add(DEAF.0));
                }
                (0x84, [0x7C, 0, 0, 0]) => {
                    answers.extend([0xA5, 0x5A, 6, 0, 0, 0, 0x20]);
                    answers.extend([0x7C, 0, 0, 0, DENSE, 0]);
                }
                (0x82, [DENSE, 0, 0, 0, 0]) => {
                    answers.extend([0xA5, 0x5A, 84, 0, 0, 0x40, 0x85]);
                    self.waiting.clear();
                    self.is_measuring = true;
                    self.begins = true;
                }
                _ => {}
            }
        }
        answers
    }

    /// Measures one turn, and gives the packets that it sends. That is nothing if it stands still.
    ///
    /// Give it the turns in their order, and with beams that go to the right, as those of a C1 do.
    pub fn see(&mut self, scan: &LaserScan<'_>) -> Vec<Sent> {
        if !self.is_measuring {
            return Vec::new();
        }
        self.waiting.extend(scan.beams());
        let mut sent = Vec::new();
        while self.waiting.len() >= POINTS {
            let beams: Vec<Beam> = self.waiting.drain(..POINTS).collect();
            sent.extend(packet(&beams, self.begins));
            self.begins = false;
        }
        sent
    }

    /// The command of the next request whose checksum is right, and its body.
    fn next_request(&mut self) -> Option<(u8, Vec<u8>)> {
        loop {
            let start = self.received.iter().position(|byte| *byte == 0xA5)?;
            self.received.drain(..start);
            let command = *self.received.get(1)?;
            // Only the upper half of the commands has a body.
            if command < 0x80 {
                self.received.drain(..2);
                return Some((command, Vec::new()));
            }
            let end = usize::from(*self.received.get(2)?).checked_add(3)?;
            let checksum = *self.received.get(end)?;
            let request = self.received.get(..end)?.to_vec();
            if checksum == exclusive_or(&request) {
                self.received.drain(..=end);
                return Some((command, request.get(3..)?.to_vec()));
            }
            self.received.drain(..1);
        }
    }
}

fn exclusive_or(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0, |checksum, byte| checksum ^ byte)
}

fn packet(beams: &[Beam], begins: bool) -> Option<Sent> {
    let (first, last) = (beams.first()?, beams.last()?);
    // In units of 1/64 of a degree. The highest bit says that this is the first packet.
    let angle = (first.angle.get::<degree>().rem_euclid(360.0) * 64.0).round() % 23_040.0;
    let angle = angle.to_u16()? | if begins { 0x8000 } else { 0 };
    let mut body = angle.to_le_bytes().to_vec();
    for beam in beams {
        let distance = beam.range.map_or(0.0, |range| range.get::<millimeter>());
        let distance = distance.round().clamp(0.0, f64::from(u16::MAX)).to_u16()?;
        body.extend(distance.to_le_bytes());
    }
    let checksum = exclusive_or(&body);
    let mut bytes = vec![0xA0 | (checksum & 0x0F), 0x50 | (checksum >> 4)];
    bytes.extend(body);
    Some(Sent {
        // 84 bytes of 10 bits, at 460800 bits per second.
        at: Micros(last.time.0.checked_add(1_823)?),
        bytes,
    })
}

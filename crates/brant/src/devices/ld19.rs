//! The lidar LD19.

use std::collections::VecDeque;

use crate::map::{Beam, LaserScan};
use num_traits::ToPrimitive;
use strapdown::Micros;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::length::millimeter;

use crate::devices::Sent;

const POINTS: usize = 12;

/// The lidar LD19. It sends its packets by itself, and takes no commands.
///
/// The format is that of
/// [the manual](https://elecrow.com/download/product/SLD06360F/LD19_Development%20Manual_V2.3.pdf). The manual doesn't say which
/// moment the time in a packet is, nor how it looks if nothing comes back. Here it is that of the last point, and a distance of
/// zero.
#[derive(Clone, Debug, Default)]
pub struct Ld19 {
    /// Points that wait until there are enough for a packet.
    waiting: VecDeque<Beam>,
}

impl Ld19 {
    /// A lidar that hasn't sent anything.
    pub fn new() -> Self {
        Self::default()
    }

    /// Measures one turn, and gives the packets that it sends. Give it the turns in their order, and with beams that go to the
    /// right, as those of an LD19 do.
    pub fn see(&mut self, scan: &LaserScan<'_>) -> Vec<Sent> {
        self.waiting.extend(scan.beams());
        let duration = scan.duration.as_seconds();
        let turn_rate = if duration > 0.0 { 360.0 / duration } else { 0.0 };
        let mut sent = Vec::new();
        while self.waiting.len() >= POINTS {
            let beams: Vec<Beam> = self.waiting.drain(..POINTS).collect();
            sent.extend(packet(&beams, turn_rate));
        }
        sent
    }
}

/// `number` as two bytes, the low one first. What doesn't fit becomes the nearest that does.
fn two_bytes(number: f64) -> [u8; 2] {
    number
        .round()
        .clamp(0.0, f64::from(u16::MAX))
        .to_u16()
        .unwrap_or(0)
        .to_le_bytes()
}

fn packet(beams: &[Beam], turn_rate: f64) -> Option<Sent> {
    let (first, last) = (beams.first()?, beams.last()?);
    let hundredths = |beam: &Beam| two_bytes((beam.angle.get::<degree>().rem_euclid(360.0) * 100.0).round() % 36_000.0);
    let mut bytes = vec![0x54, 0x2C];
    bytes.extend(two_bytes(turn_rate));
    bytes.extend(hundredths(first));
    for beam in beams {
        bytes.extend(two_bytes(beam.range.map_or(0.0, |range| range.get::<millimeter>())));
        // The simulated room doesn't know how bright its walls are.
        bytes.push(if beam.range.is_some() { 200 } else { 0 });
    }
    bytes.extend(hundredths(last));
    let milliseconds = last.time.0.checked_div(1_000)?.checked_rem(30_000)?;
    bytes.extend(u16::try_from(milliseconds).ok()?.to_le_bytes());
    bytes.push(checksum(&bytes));
    Some(Sent {
        // 47 bytes of 10 bits, at 230400 bits per second.
        at: Micros(last.time.0.checked_add(2_040)?),
        bytes,
    })
}

/// Bit by bit, and not with the table of the manual: the example packet in the manual has this checksum, too.
fn checksum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0, |checksum, byte| {
        (0..8).fold(checksum ^ byte, |checksum, _| {
            let shifted = checksum << 1;
            if checksum & 0x80 == 0 { shifted } else { shifted ^ 0x4D }
        })
    })
}

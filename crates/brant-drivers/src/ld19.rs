//! The 2D lidars LD19 and LD06.
//!
//! They send by themselves as soon as they have power, at [`BAUD_RATE`], and take no commands. Each packet has 12 points.
//! [The manual](https://elecrow.com/download/product/SLD06360F/LD19_Development%20Manual_V2.3.pdf) has the format.
//!
//! Two things aren't in the manual, and are taken to be so until a real one shows otherwise: the time in a packet is that of
//! its last point, and a distance of zero means that nothing came back.

use crc::{Algorithm, Crc};
use num_traits::ToPrimitive;
use strapdown::Micros;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::angular_velocity::degree_per_second;
use strapdown::uom::si::f64::{Angle, AngularVelocity, Length};
use strapdown::uom::si::length::millimeter;

use crate::lidar::LidarPoint;
use crate::{DeviceClock, Link, LinkState};

/// Bits per second on the line, with 8 data bits, no parity and one stop bit.
pub const BAUD_RATE: u32 = 230_400;

/// How many points are in a packet.
pub const POINTS: usize = 12;

/// How many bytes a packet has.
const LENGTH: usize = 47;

/// Every packet begins with these: a fixed byte, and one with its type and the number of points.
const HEADER: [u8; 2] = [0x54, 0x2C];

/// In hundredths of a degree.
const WHOLE_TURN: u16 = 36_000;

/// How long a packet is on the line: 10 bits for each byte.
const ON_THE_LINE: Micros = Micros(2_040);

/// The count in a packet is in milliseconds and begins anew after this many.
const COUNT_WRAPS_AFTER: u32 = 30_000;

/// A lidar that works sends hundreds of packets in this time.
const PATIENCE: Micros = Micros(500_000);

const CHECKSUM: Crc<u8> = Crc::<u8>::new(&Algorithm {
    width: 8,
    poly: 0x4D,
    init: 0,
    refin: false,
    refout: false,
    xorout: 0,
    check: 0xC3,
    residue: 0,
});

/// Twelve points.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Packet {
    /// How fast the lidar turns.
    pub turn_rate: AngularVelocity,
    /// In the order in which they were measured.
    pub points: [LidarPoint; POINTS],
}

/// Reads what an LD19 or LD06 sends.
///
/// Broken bytes cost only the packets that they are in. The crate's documentation has an example.
#[derive(Clone, Debug)]
pub struct Ld19 {
    buffer: [u8; LENGTH],
    length: usize,
    clock: DeviceClock,
    link: Link,
    broken_packets: u32,
}

impl Default for Ld19 {
    fn default() -> Self {
        Self::new()
    }
}

impl Ld19 {
    /// Nothing has come so far.
    pub fn new() -> Self {
        Self {
            buffer: [0; LENGTH],
            length: 0,
            clock: DeviceClock::new(Micros(1_000), COUNT_WRAPS_AFTER),
            link: Link::new(PATIENCE),
            broken_packets: 0,
        }
    }

    /// Takes the next byte, and gives the packet that it completes.
    pub fn receive(&mut self, byte: u8, arrived_at: Micros) -> Option<Packet> {
        self.link.byte(arrived_at);
        if let Some(place) = self.buffer.get_mut(self.length) {
            *place = byte;
            self.length = self.length.saturating_add(1);
        }
        self.find_header();
        if self.length < LENGTH {
            return None;
        }
        if CHECKSUM.checksum(&self.buffer) != 0 || !self.has_angles() {
            self.broken_packets = self.broken_packets.saturating_add(1);
            // The next packet may begin inside of this one, if bytes were lost.
            self.drop_first();
            self.find_header();
            return None;
        }
        self.length = 0;
        self.link.message(arrived_at);
        self.packet(arrived_at)
    }

    /// Whether the lidar works.
    pub fn state(&self, now: Micros) -> LinkState {
        self.link.state(now)
    }

    /// How many packets had a wrong checksum or impossible angles. A few come when the program starts in the middle of one.
    pub const fn broken_packets(&self) -> u32 {
        self.broken_packets
    }

    /// Drops bytes until the rest can be the beginning of a packet.
    fn find_header(&mut self) {
        while self.length > 0 && !self.can_begin() {
            self.drop_first();
        }
    }

    fn can_begin(&self) -> bool {
        self.buffer
            .iter()
            .take(self.length)
            .zip(HEADER)
            .all(|(byte, expected)| *byte == expected)
    }

    /// Whether both angles are within a turn. The checksum has only 8 bits, so one broken packet in 256 passes it.
    fn has_angles(&self) -> bool {
        let [_, _, _, _, start_low, start_high, .., end_low, end_high, _, _, _] = self.buffer;
        let is_within = |low, high| u16::from_le_bytes([low, high]) <= WHOLE_TURN;
        is_within(start_low, start_high) && is_within(end_low, end_high)
    }

    const fn drop_first(&mut self) {
        self.buffer.rotate_left(1);
        self.length = self.length.saturating_sub(1);
    }

    /// The packet in the buffer, or `None` if the lidar stands still, as its points have no place and no time then.
    fn packet(&mut self, arrived_at: Micros) -> Option<Packet> {
        let [_, _, speed_low, speed_high, start_low, start_high, rest @ ..] = self.buffer;
        let (points, rest) = rest.split_first_chunk::<{ 3 * POINTS }>()?;
        let [end_low, end_high, count_low, count_high, _] = rest else {
            return None;
        };
        let count = u16::from_le_bytes([*count_low, *count_high]);
        let rate = f64::from(u16::from_le_bytes([speed_low, speed_high]));
        let start = hundredths(start_low, start_high);
        let step = libm::fmod(hundredths(*end_low, *end_high) - start + 360.0, 360.0) / (POINTS - 1) as f64;
        if rate <= 0.0 {
            return None;
        }
        let left_at = Micros(arrived_at.0.saturating_sub(ON_THE_LINE.0));
        let last_at = self.clock.measured_at(u32::from(count), left_at);
        let mut packet = Packet {
            turn_rate: AngularVelocity::new::<degree_per_second>(rate),
            points: [LidarPoint::default(); POINTS],
        };
        let (points, _) = points.as_chunks::<3>();
        for (index, (point, bytes)) in packet.points.iter_mut().zip(points).enumerate() {
            let [low, high, intensity] = *bytes;
            let before_last = (POINTS - 1).saturating_sub(index) as f64 * step / rate * 1e6;
            let before_last = libm::round(before_last).to_u64().unwrap_or(0);
            let distance = u16::from_le_bytes([low, high]);
            *point = LidarPoint {
                measured_at: Micros(last_at.0.saturating_sub(before_last)),
                angle: Angle::new::<degree>(libm::fmod(start + step * index as f64, 360.0)),
                range: (distance > 0).then(|| Length::new::<millimeter>(f64::from(distance))),
                intensity,
            };
        }
        Some(packet)
    }
}

/// An angle in degrees, sent in hundredths of one.
fn hundredths(low: u8, high: u8) -> f64 {
    f64::from(u16::from_le_bytes([low, high])) / 100.0
}

#[cfg(test)]
mod tests {
    use super::{Ld19, Packet};
    use crate::LinkState;
    use std::vec::Vec;
    use strapdown::Micros;
    use strapdown::uom::si::angle::degree;
    use strapdown::uom::si::angular_velocity::degree_per_second;
    use strapdown::uom::si::length::millimeter;

    /// The example of the manual.
    const EXAMPLE: [u8; 47] = [
        0x54, 0x2C, 0x68, 0x08, 0xAB, 0x7E, 0xE0, 0x00, 0xE4, 0xDC, 0x00, 0xE2, 0xD9, 0x00, 0xE5, 0xD5, 0x00, 0xE3,
        0xD3, 0x00, 0xE4, 0xD0, 0x00, 0xE9, 0xCD, 0x00, 0xE4, 0xCA, 0x00, 0xE2, 0xC7, 0x00, 0xE9, 0xC5, 0x00, 0xE5,
        0xC2, 0x00, 0xE5, 0xC0, 0x00, 0xE5, 0xBE, 0x82, 0x3A, 0x1A, 0x50,
    ];
    const NOW: Micros = Micros(1_000_000);

    fn receive(lidar: &mut Ld19, bytes: impl IntoIterator<Item = u8>) -> Vec<Packet> {
        bytes.into_iter().filter_map(|byte| lidar.receive(byte, NOW)).collect()
    }

    /// The numbers are those that the manual gives for its example.
    #[test]
    fn the_example_of_the_manual_is_read_as_the_manual_says() {
        let packets = receive(&mut Ld19::new(), EXAMPLE);
        assert_eq!(packets.len(), 1);
        let packet = &packets[0];
        assert!((packet.turn_rate.get::<degree_per_second>() - 2_152.0).abs() < 1e-9);
        let angle = |point: usize| packet.points[point].angle.get::<degree>();
        assert!((angle(0) - 324.27).abs() < 1e-9 && (angle(11) - 334.7).abs() < 1e-9);
        let ranges = packet
            .points
            .map(|point| point.range.unwrap().get::<millimeter>().round());
        assert_eq!(ranges[..3], [224.0, 220.0, 217.0]);
        assert_eq!([packet.points[0].intensity, packet.points[1].intensity], [228, 226]);
    }

    #[test]
    fn the_last_point_is_as_old_as_the_packet_was_long_on_the_line() {
        let packets = receive(&mut Ld19::new(), EXAMPLE);
        let [first, .., last] = packets[0].points;
        assert_eq!(last.measured_at, Micros(1_000_000 - 2_040));
        // 10.43 degrees at 2152 degrees a second.
        assert_eq!(last.measured_at.since(first.measured_at), Some(Micros(4_847)));
    }

    #[test]
    fn a_broken_bit_costs_one_packet() {
        for bit in 0..EXAMPLE.len() * 8 {
            let mut broken = EXAMPLE;
            broken[bit / 8] ^= 1 << (bit % 8);
            let mut lidar = Ld19::new();
            let bytes = EXAMPLE.into_iter().chain(broken).chain(EXAMPLE);
            assert_eq!(receive(&mut lidar, bytes).len(), 2, "bit {bit}");
        }
    }

    #[test]
    fn a_lost_byte_costs_one_packet() {
        for lost in 0..EXAMPLE.len() {
            let broken = EXAMPLE.into_iter().enumerate().filter(|(index, _)| *index != lost);
            let bytes = broken.map(|(_, byte)| byte).chain(EXAMPLE).chain(EXAMPLE);
            assert_eq!(receive(&mut Ld19::new(), bytes).len(), 2, "byte {lost}");
        }
    }

    #[test]
    fn nonsense_is_reported() {
        let mut lidar = Ld19::new();
        assert_eq!(lidar.state(NOW), LinkState::Waiting);
        for step in 0_u32..100_000 {
            let [.., byte] = step.wrapping_mul(2_654_435_761).to_le_bytes();
            assert_eq!(lidar.receive(byte, Micros(u64::from(step) * 43)), None);
        }
        assert!(matches!(lidar.state(Micros(4_300_000)), LinkState::Garbled { .. }));
        assert!(matches!(lidar.state(Micros(9_000_000)), LinkState::Silent { .. }));
    }

    #[test]
    fn an_angle_of_more_than_a_turn_breaks_the_packet() {
        for (place, angle, packets) in [(4, 36_000_u16, 1), (4, 36_001, 0), (4, 65_535, 0), (42, 36_001, 0)] {
            let mut packet = EXAMPLE;
            packet[place..place + 2].copy_from_slice(&angle.to_le_bytes());
            packet[46] = super::CHECKSUM.checksum(&packet[..46]);
            let mut lidar = Ld19::new();
            let found = receive(&mut lidar, packet);
            assert_eq!(found.len(), packets, "{angle}");
            assert_eq!(lidar.broken_packets(), u32::from(packets == 0));
            let mut angles = found
                .iter()
                .flat_map(|packet| packet.points)
                .map(|point| point.angle.get::<degree>());
            assert!(angles.all(|angle| (0.0..360.0).contains(&angle)));
        }
    }

    #[test]
    fn a_lidar_that_stands_still_gives_no_points() {
        let mut lidar = Ld19::new();
        let mut packet = EXAMPLE;
        packet[2..4].fill(0);
        packet[46] = super::CHECKSUM.checksum(&packet[..46]);
        assert_eq!(receive(&mut lidar, packet), []);
        assert_eq!(lidar.broken_packets(), 0);
    }
}

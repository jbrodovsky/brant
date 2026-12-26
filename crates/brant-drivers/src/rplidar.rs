//! The 2D lidars RPLIDAR C1 and S1 of Slamtec.
//!
//! They stand still until they are told to measure. This driver asks for the mode that the lidar recommends, and reads the
//! format that is called dense, which has a checksum. [The protocol][manual] has both. The RPLIDARs A1, A2 and A3 send other
//! formats, and are not read. An S2 or S3 has more points in a turn than [`Turns`](crate::lidar::Turns) keeps.
//!
//! Two things aren't in the manual, and are taken to be so until a real one shows otherwise: a packet is sent as soon as its last
//! point is measured, and its first point is at the angle that the packet gives.
//!
//! [manual]: https://bucket-download.slamtec.com/092a529bc9e38724c498739392f196b46c0958ce/LR001_SLAMTEC_rplidar_S&C%20series_protocol_v2.8_cn.pdf

use num_traits::ToPrimitive;
use strapdown::Micros;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::millimeter;

use crate::lidar::LidarPoint;
use crate::stream_clock::StreamClock;
use crate::{Link, LinkState};

/// Bits per second on the line of a C1, with 8 data bits, no parity and one stop bit.
pub const C1_BAUD_RATE: u32 = 460_800;

/// Bits per second on the line of an S1.
pub const S1_BAUD_RATE: u32 = 256_000;

/// How many points are in a packet.
pub const POINTS: usize = 40;

/// How many bytes a packet has: two with the checksum, two with the angle, and two for each point.
const LENGTH: usize = 84;

const STOP: [u8; 2] = [0xA5, 0x25];
/// Which mode does the lidar recommend?
const ASK_FOR_MODE: [u8; 8] = [0xA5, 0x84, 0x04, 0x7C, 0x00, 0x00, 0x00, 0x59];
/// What comes before the number of the mode, after the first three bytes.
const MODE_FOLLOWS: [u8; 8] = [0x00, 0x00, 0x00, 0x20, 0x7C, 0x00, 0x00, 0x00];
/// What comes before the first packet, if the mode has the dense format.
const PACKETS_FOLLOW: [u8; 7] = [0xA5, 0x5A, 0x54, 0x00, 0x00, 0x40, 0x85];
/// The longest answer: the one with the mode.
const ANSWER: usize = 13;

/// How long the lidar is left alone after it was stopped. The manual asks for 1 ms at one place and for 10 ms at another.
const REST: Micros = Micros(50_000);

/// How long to wait for an answer before the lidar is asked again.
const ANSWER_WITHIN: Micros = Micros(500_000);

/// It sends nothing until it turns at its pace.
const SPIN_UP: Micros = Micros(10_000_000);

/// A lidar that works sends a hundred packets in this time.
const PATIENCE: Micros = Micros(500_000);

/// Between two packets the lidar turns by some 29 degrees. By more or less than these, something is wrong.
const LARGEST_SWEEP: f64 = 90.0;
const SMALLEST_SWEEP: f64 = 1.0;

/// What the lidar is doing, as far as this driver told it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    /// It hasn't been told anything.
    New,
    Stopped {
        since: Micros,
    },
    AskedForMode {
        since: Micros,
    },
    /// The lidar said its mode, and wasn't told yet to use it.
    KnowsMode(u16),
    ToldToStart {
        since: Micros,
    },
    /// It said that packets follow, but none came yet.
    SpinningUp {
        since: Micros,
    },
    Measuring {
        /// When the last good packet came.
        last: Micros,
    },
}

/// A packet whose points wait for the angle of the next one.
#[derive(Clone, Copy, Debug)]
struct Packet {
    /// In degrees.
    start: f64,
    ranges: [Option<Length>; POINTS],
}

/// Starts an RPLIDAR C1 or S1, and reads what it sends.
///
/// Broken bytes cost only the packets that they are in. If the lidar lost its power, it is started again.
///
/// # Examples
///
/// ```
/// use brant_drivers::rplidar::{C1_BAUD_RATE, Rplidar};
/// use strapdown::Micros;
///
/// let mut lidar = Rplidar::new(C1_BAUD_RATE);
/// // Ask this each time before you read, and send the lidar what it gives.
/// let mut requests = Vec::new();
/// lidar.set_up(Micros(1_000_000), &mut requests);
/// // Stop, in case it was still running.
/// assert_eq!(requests, [0xA5, 0x25]);
/// ```
#[derive(Clone, Debug)]
pub struct Rplidar {
    phase: Phase,
    buffer: [u8; LENGTH],
    length: usize,
    /// Bytes that came since the last good packet.
    since_packet: usize,
    /// How long a packet is on the line, in microseconds.
    on_the_line: f64,
    clock: StreamClock,
    link: Link,
    waiting: Option<Packet>,
    /// How far the lidar turned from one packet to the next, in degrees.
    sweep: Option<f64>,
    broken_packets: u32,
}

impl Rplidar {
    /// Nothing has come so far. The line has `baud_rate` bits per second.
    pub fn new(baud_rate: u32) -> Self {
        Self {
            phase: Phase::New,
            buffer: [0; LENGTH],
            length: 0,
            since_packet: 0,
            on_the_line: LENGTH as f64 * 10.0 * 1e6 / f64::from(baud_rate.max(1)),
            clock: StreamClock::new(),
            link: Link::new(PATIENCE),
            waiting: None,
            sweep: None,
            broken_packets: 0,
        }
    }

    /// Adds to `requests` what the lidar has to be told now. Most of the time that is nothing.
    ///
    /// Call it at least some times a second, also after the lidar has started: it notices if the lidar has to be started again.
    pub fn set_up(&mut self, now: Micros, requests: &mut impl Extend<u8>) {
        let is_over = |since: Micros, wait| now.since(since).is_some_and(|passed| passed >= wait);
        match self.phase {
            Phase::Stopped { since } if is_over(since, REST) => {
                requests.extend(ASK_FOR_MODE);
                self.enter(Phase::AskedForMode { since: now });
            }
            Phase::KnowsMode(mode) => {
                requests.extend(start(mode));
                self.enter(Phase::ToldToStart { since: now });
            }
            Phase::New => self.stop(now, requests),
            Phase::AskedForMode { since } | Phase::ToldToStart { since } if is_over(since, ANSWER_WITHIN) => {
                self.stop(now, requests);
            }
            Phase::SpinningUp { since } if is_over(since, SPIN_UP) => self.stop(now, requests),
            Phase::Measuring { last } if is_over(last, PATIENCE) => self.stop(now, requests),
            _ => {}
        }
    }

    /// Takes the next byte, and gives the points that are complete with it.
    ///
    /// They are those of the packet before, as only the next packet says how far the lidar has turned. Their
    /// [`intensity`](LidarPoint::intensity) is always zero, because the lidar doesn't say it in this format.
    pub fn receive(&mut self, byte: u8, arrived_at: Micros) -> Option<[LidarPoint; POINTS]> {
        self.link.byte(arrived_at);
        match self.phase {
            Phase::New | Phase::Stopped { .. } | Phase::KnowsMode(_) => None,
            Phase::AskedForMode { .. } | Phase::ToldToStart { .. } => {
                self.receive_answer(byte, arrived_at);
                None
            }
            Phase::SpinningUp { .. } | Phase::Measuring { .. } => self.receive_packet(byte, arrived_at),
        }
    }

    /// Whether the lidar works. While it gets up to speed it is `Silent`.
    pub fn state(&self, now: Micros) -> LinkState {
        self.link.state(now)
    }

    /// How many packets had a wrong checksum or an impossible angle, or were lost.
    pub const fn broken_packets(&self) -> u32 {
        self.broken_packets
    }

    fn stop(&mut self, now: Micros, requests: &mut impl Extend<u8>) {
        requests.extend(STOP);
        self.waiting = None;
        self.sweep = None;
        self.enter(Phase::Stopped { since: now });
    }

    const fn enter(&mut self, phase: Phase) {
        self.phase = phase;
        self.length = 0;
        self.since_packet = 0;
    }

    fn receive_answer(&mut self, byte: u8, now: Micros) {
        // The last bytes are at the end of the first `ANSWER` places.
        let Some(answer) = self.buffer.first_chunk_mut::<ANSWER>() else {
            return;
        };
        answer.rotate_left(1);
        if let Some(last) = answer.last_mut() {
            *last = byte;
        }
        let [0xA5, 0x5A, _, middle @ .., low, high] = *answer else {
            if matches!(self.phase, Phase::ToldToStart { .. }) && answer.ends_with(&PACKETS_FOLLOW) {
                self.enter(Phase::SpinningUp { since: now });
            }
            return;
        };
        if matches!(self.phase, Phase::AskedForMode { .. }) && middle == MODE_FOLLOWS {
            self.enter(Phase::KnowsMode(u16::from_le_bytes([low, high])));
        }
    }

    fn receive_packet(&mut self, byte: u8, arrived_at: Micros) -> Option<[LidarPoint; POINTS]> {
        self.since_packet = self.since_packet.saturating_add(1);
        if let Some(place) = self.buffer.get_mut(self.length) {
            *place = byte;
            self.length = self.length.saturating_add(1);
        }
        self.find_header();
        if self.length < LENGTH {
            return None;
        }
        let Some((start, begins_anew)) = self.header() else {
            self.broken_packets = self.broken_packets.saturating_add(1);
            // The next packet may begin inside of this one, if bytes were lost.
            self.drop_first();
            self.find_header();
            return None;
        };
        // Those that were lost count too, as the lidar measured on.
        let by_bytes = self.since_packet.div_ceil(LENGTH);
        let steps = by_bytes.max(self.steps_to(start));
        // Those of which a part came were counted when it was found broken.
        let lost_whole = steps.saturating_sub(by_bytes).to_u32().unwrap_or(u32::MAX);
        self.broken_packets = self.broken_packets.saturating_add(lost_whole);
        self.length = 0;
        self.since_packet = 0;
        self.link.message(arrived_at);
        self.phase = Phase::Measuring { last: arrived_at };
        let sending = self.clock.message(steps as f64, arrived_at);
        let ranges = self.ranges();
        let before = self.waiting.replace(Packet { start, ranges });
        if begins_anew {
            // The lidar has thrown away what it had. This packet doesn't follow on the last one.
            return None;
        }
        let before = before?;
        if steps == 1 {
            self.sweep = Some(libm::fmod(start - before.start + 360.0, 360.0));
        }
        let interval = sending.interval?;
        // When the last point of the packet before was measured.
        let ended_at = sending.time - steps as f64 * interval - self.on_the_line;
        self.place(&before, ended_at, interval / POINTS as f64)
    }

    /// How many packets further one is that begins at `start` than the last one, by how far the lidar has turned. That shows those of
    /// which not a single byte came. It is 1 while nobody knows how far the lidar turns in a packet.
    fn steps_to(&self, start: f64) -> usize {
        let steps = self.waiting.zip(self.usual_sweep()).and_then(|(last, sweep)| {
            let turned = libm::fmod(start - last.start + 360.0, 360.0);
            libm::round(turned / sweep).to_usize()
        });
        steps.unwrap_or(1).max(1)
    }

    /// How far the lidar turns in a packet, in degrees, if that can be right.
    fn usual_sweep(&self) -> Option<f64> {
        self.sweep
            .filter(|sweep| (SMALLEST_SWEEP..LARGEST_SWEEP).contains(sweep))
    }

    /// Places the points of `packet`. The last was measured at `ended_at`, and the others `interval` apart, in microseconds.
    fn place(&self, packet: &Packet, ended_at: f64, interval: f64) -> Option<[LidarPoint; POINTS]> {
        // If the next packet is missing, the lidar still turns as fast as before.
        let sweep = self.usual_sweep()?;
        let mut points = [LidarPoint::default(); POINTS];
        for (index, (point, range)) in points.iter_mut().zip(packet.ranges).enumerate() {
            let before_last = (POINTS - 1).saturating_sub(index) as f64;
            let angle = packet.start + sweep * index as f64 / POINTS as f64;
            *point = LidarPoint {
                measured_at: Micros(libm::round(ended_at - before_last * interval).to_u64().unwrap_or(0)),
                angle: Angle::new::<degree>(libm::fmod(angle, 360.0)),
                range,
                intensity: 0,
            };
        }
        Some(points)
    }

    /// The start angle in degrees, and whether the lidar began anew with it, or `None` if the packet is broken.
    fn header(&self) -> Option<(f64, bool)> {
        let [low, high, rest @ ..] = &self.buffer;
        let checksum = (low & 0x0F) | (high << 4);
        let [angle_low, angle_high, ..] = *rest;
        let start = f64::from(u16::from_le_bytes([angle_low, angle_high & 0x7F])) / 64.0;
        let is_good = rest.iter().fold(checksum, |checksum, byte| checksum ^ byte) == 0;
        (is_good && start < 360.0).then_some((start, angle_high & 0x80 != 0))
    }

    /// The ranges in the buffer, in whole millimetres. Zero means that nothing came back.
    fn ranges(&self) -> [Option<Length>; POINTS] {
        let mut ranges = [None; POINTS];
        let (pairs, _) = self.buffer.as_chunks::<2>();
        for (range, bytes) in ranges.iter_mut().zip(pairs.iter().skip(2)) {
            let distance = u16::from_le_bytes(*bytes);
            *range = (distance > 0).then(|| Length::new::<millimeter>(f64::from(distance)));
        }
        ranges
    }

    /// Drops bytes until the rest can be the beginning of a packet.
    const fn find_header(&mut self) {
        while self.length > 0 && !self.can_begin() {
            self.drop_first();
        }
    }

    /// The upper halves of the first two bytes are always the same.
    const fn can_begin(&self) -> bool {
        let [first, second, ..] = self.buffer;
        first >> 4 == 0xA && (self.length < 2 || second >> 4 == 0x5)
    }

    const fn drop_first(&mut self) {
        self.buffer.rotate_left(1);
        self.length = self.length.saturating_sub(1);
    }
}

/// The request to measure in `mode`.
fn start(mode: u16) -> [u8; 9] {
    // The lidar has far less than 256 modes, and the request has only one byte for them.
    let [mode, _] = mode.to_le_bytes();
    let request = [0xA5, 0x82, 0x05, mode, 0, 0, 0, 0];
    let checksum = request.iter().fold(0, |checksum, byte| checksum ^ byte);
    let [a, b, c, d, e, f, g, h] = request;
    [a, b, c, d, e, f, g, h, checksum]
}

#[cfg(test)]
mod tests {
    use super::{ASK_FOR_MODE, C1_BAUD_RATE, PACKETS_FOLLOW, POINTS, Rplidar, STOP, start};
    use crate::LinkState;
    use crate::lidar::LidarPoint;
    use std::vec::Vec;
    use strapdown::Micros;
    use strapdown::uom::si::angle::degree;
    use strapdown::uom::si::length::millimeter;

    const MODE: [u8; 13] = [0xA5, 0x5A, 0x06, 0, 0, 0, 0x20, 0x7C, 0, 0, 0, 1, 0];

    /// What the driver says at `now`, in milliseconds.
    fn requests(lidar: &mut Rplidar, now: u64) -> Vec<u8> {
        let mut requests = Vec::new();
        lidar.set_up(Micros(now.saturating_mul(1_000)), &mut requests);
        requests
    }

    fn receive(lidar: &mut Rplidar, bytes: &[u8], now: u64) -> Vec<[LidarPoint; POINTS]> {
        let bytes = bytes.iter();
        bytes
            .filter_map(|byte| lidar.receive(*byte, Micros(now.saturating_mul(1_000))))
            .collect()
    }

    /// One that was started at 1000 ms.
    fn started() -> Rplidar {
        let mut lidar = Rplidar::new(C1_BAUD_RATE);
        assert_eq!(requests(&mut lidar, 900), STOP);
        assert_eq!(requests(&mut lidar, 940), []);
        assert_eq!(requests(&mut lidar, 960), ASK_FOR_MODE);
        // Bytes that were still on their way from before.
        receive(&mut lidar, &[0xA5, 0x5A, 0xA5], 970);
        receive(&mut lidar, &MODE, 970);
        assert_eq!(requests(&mut lidar, 980), start(1));
        receive(&mut lidar, &PACKETS_FOLLOW, 1_000);
        lidar
    }

    /// The packet with this number. The lidar turns by 28.75 degrees in each, and the range is the number of the point in it.
    fn packet(number: u16) -> Vec<u8> {
        let angle = number.saturating_mul(1_840) % 23_040;
        let mut body = angle.to_le_bytes().to_vec();
        for point in 0_u16..40 {
            body.extend(point.saturating_mul(100).to_le_bytes());
        }
        let checksum = body.iter().fold(0_u8, |checksum, byte| checksum ^ byte);
        let mut packet = [0xA0 | (checksum & 0x0F), 0x50 | (checksum >> 4)].to_vec();
        packet.extend(body);
        packet
    }

    #[test]
    fn the_requests_have_the_checksum_of_the_manual() {
        // The manual's example for mode 0.
        assert_eq!(start(0), [0xA5, 0x82, 0x05, 0, 0, 0, 0, 0, 0x22]);
        assert_eq!(ASK_FOR_MODE.iter().fold(0, |checksum, byte| checksum ^ byte), 0);
    }

    #[test]
    fn a_packet_is_placed_when_the_next_one_comes() {
        let mut lidar = started();
        assert_eq!(receive(&mut lidar, &packet(12), 1_008).len(), 0);
        let found = receive(&mut lidar, &packet(13), 1_016);
        assert_eq!(found.len(), 1);
        let angle = |point: usize| found[0][point].angle.get::<degree>();
        // Over the front.
        assert!((angle(0) - 345.0).abs() < 1e-9 && (angle(39) - 13.031_25).abs() < 1e-9);
        assert_eq!(found[0][0].range, None);
        let last = found[0][39];
        assert!((last.range.unwrap().get::<millimeter>() - 3_900.0).abs() < 1e-9);
        // 84 bytes are on the line for 1823 us. The points are 200 us apart.
        assert_eq!(last.measured_at, Micros(1_008_000 - 1_823));
        assert_eq!(last.measured_at.since(found[0][0].measured_at), Some(Micros(7_800)));
    }

    #[test]
    fn a_broken_bit_costs_one_packet() {
        for bit in 0..84 * 8 {
            let mut lidar = started();
            let mut broken = packet(1);
            broken[bit / 8] ^= 1 << (bit % 8);
            let bytes = [packet(0), broken, packet(2), packet(3), packet(4)].concat();
            // The first of them has no neighbour from which its angles could be known.
            assert_eq!(receive(&mut lidar, &bytes, 1_010).len(), 2, "bit {bit}");
        }
    }

    #[test]
    fn a_lost_byte_costs_one_packet() {
        for lost in 0..84 {
            let mut lidar = started();
            let mut broken = packet(2);
            broken.remove(lost);
            let bytes = [packet(0), packet(1), broken, packet(3), packet(4)].concat();
            let found = receive(&mut lidar, &bytes, 1_010);
            let starts: Vec<f64> = found.iter().map(|points| points[0].angle.get::<degree>()).collect();
            assert_eq!(starts, [0.0, 28.75, 86.25], "byte {lost}");
            let end = found[1][39].angle.get::<degree>();
            assert!((end - 56.781_25).abs() < 1e-9, "byte {lost}");
        }
    }

    /// Nothing in the bytes shows it, only that the lidar has turned further.
    #[test]
    fn whole_packets_that_are_lost_leave_the_others_in_place() {
        for (lost, next_start) in [(1, 115.0), (3, 172.5)] {
            let mut lidar = started();
            // They come every 8 ms.
            let numbers = [0, 1, 2].into_iter().chain([3, 4, 5].map(|number| number + lost));
            let mut found = Vec::new();
            for number in numbers {
                found.extend(receive(&mut lidar, &packet(number), 1_000 + u64::from(number) * 8));
            }
            let starts: Vec<f64> = found.iter().map(|points| points[0].angle.get::<degree>()).collect();
            let expected = [0.0, 28.75, 57.5, next_start, next_start + 28.75];
            assert_eq!(starts.len(), expected.len(), "{lost} lost");
            let is_right = |(start, expected): (&f64, f64)| (start - expected).abs() < 1e-9;
            assert!(starts.iter().zip(expected).all(is_right), "{starts:?} with {lost} lost");
            for (points, number) in found.iter().zip([0, 1, 2, 3 + lost, 4 + lost]) {
                let turned = points[39].angle.get::<degree>() - points[0].angle.get::<degree>();
                assert!((turned - 28.031_25).abs() < 1e-9, "{turned} degrees with {lost} lost");
                let sent = Micros(1_000_000 + u64::from(number) * 8_000 - 1_823);
                assert_eq!(points[39].measured_at, sent, "{lost} lost");
            }
            assert_eq!(lidar.broken_packets(), u32::from(lost));
        }
    }

    #[test]
    fn a_lidar_that_does_not_answer_is_asked_again() {
        let mut lidar = Rplidar::new(C1_BAUD_RATE);
        assert_eq!(requests(&mut lidar, 0), STOP);
        assert_eq!(requests(&mut lidar, 60), ASK_FOR_MODE);
        assert_eq!(requests(&mut lidar, 500), []);
        assert_eq!(requests(&mut lidar, 600), STOP);
        assert_eq!(lidar.state(Micros(600_000)), LinkState::Waiting);
    }

    #[test]
    fn a_lidar_has_time_to_spin_up_and_is_started_again_when_it_stops() {
        let mut lidar = started();
        assert_eq!(requests(&mut lidar, 10_900), []);
        receive(&mut lidar, &packet(0), 10_950);
        assert_eq!(requests(&mut lidar, 11_400), []);
        assert_eq!(requests(&mut lidar, 11_500), STOP);
        let mut lidar = started();
        assert_eq!(requests(&mut lidar, 11_100), STOP);
    }

    #[test]
    fn a_format_that_cannot_be_read_gives_nothing() {
        let mut lidar = Rplidar::new(C1_BAUD_RATE);
        requests(&mut lidar, 0);
        requests(&mut lidar, 60);
        receive(&mut lidar, &MODE, 70);
        requests(&mut lidar, 80);
        // The format that an A1 or A2 calls express.
        receive(&mut lidar, &[0xA5, 0x5A, 0x54, 0, 0, 0x40, 0x82], 90);
        assert_eq!(receive(&mut lidar, &packet(0).repeat(3), 100).len(), 0);
        assert_eq!(requests(&mut lidar, 600), STOP);
    }

    #[test]
    fn nonsense_does_no_harm() {
        let mut lidar = started();
        for step in 0_u32..100_000 {
            let [.., byte] = step.wrapping_mul(2_654_435_761).to_le_bytes();
            let now = Micros(1_000_000 + u64::from(step) * 22);
            assert_eq!(lidar.receive(byte, now), None);
        }
        assert!(matches!(lidar.state(Micros(3_200_000)), LinkState::Garbled { .. }));
    }
}

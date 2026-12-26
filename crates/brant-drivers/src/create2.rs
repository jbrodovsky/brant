//! The robot base iRobot Create 2, and the Roombas of the series 500 and 600, which speak the same language.
//!
//! The driver sends speeds, and reads the counts of the wheels, the bumpers, the wheel drops and the mode 67 times a second.
//! [The manual][manual] has the protocol. Three things aren't in it, or have to be known:
//!
//! - **The base doesn't notice when nobody talks to it any more.** It goes on at the last speed. This driver stops it if no new
//!   speed was asked for in [`COMMAND_PATIENCE`]. But if the computer dies or the cable is pulled, only the base's own sensors
//!   for cliffs and lifted wheels stop it.
//! - **An encoder doesn't see which way its wheel turns.** It counts the way that was asked for. When a wheel is told to turn the
//!   other way, it still rolls on for a moment, and the driver counts that nearly right, up to some
//!   3 mm each time. But somebody who pushes the robot back while it
//!   drives on makes it count forward.
//! - **How far apart the wheels are isn't in it.** Find it with a [test drive](crate::wheels::TestDrive).
//!
//! [manual]: https://edu.irobot.com/learning-library/create-2-open-interface-spec

use num_traits::ToPrimitive;
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{AngularVelocity, Length, Velocity};
use strapdown::uom::si::length::millimeter;
use strapdown::{DifferentialDrive, Micros, WheelTicks};

use crate::stream_clock::StreamClock;
use crate::{Link, LinkState};

/// Bits per second on the line, with 8 data bits, no parity and one stop bit.
pub const BAUD_RATE: u32 = 115_200;

/// Counts in a turn of a wheel, for an [`EncoderConfig`](strapdown::EncoderConfig). By the manual there are 508.8, and
/// [`wheel_radius`] makes up for the rest.
pub const TICKS_PER_TURN: u32 = 509;

/// If no new speed is asked for in this time, the driver stops the base.
pub const COMMAND_PATIENCE: Micros = Micros(500_000);

/// The fastest that a wheel can go, in millimetres per second.
const FASTEST: f64 = 500.0;

/// How far a wheel goes in one count, by the manual, in millimetres.
const PER_TICK: f64 = core::f64::consts::PI * 72.0 / 508.8;

/// The packets that the base is asked for, and how many bytes each has: bumpers and wheel drops, the mode, and the counts of the
/// left and the right wheel.
const PACKETS: [(u8, usize); 4] = [(7, 1), (35, 1), (43, 2), (44, 2)];

/// A message: its start, the length of the rest, each packet after its number, and the checksum.
const LENGTH: usize = 13;
const HEADER: [u8; 2] = [19, 10];

const START: u8 = 128;
const SAFE: u8 = 131;
const DRIVE_WHEELS: u8 = 145;
const STREAM: u8 = 148;

/// The mode in which the base drives, and stops itself at a cliff or if it is lifted.
const SAFE_MODE: u8 = 2;

/// The base sends a message every 15 ms.
const PATIENCE: Micros = Micros(500_000);

/// Two messages are at least so far apart: half of what they should be.
const LEAST_INTERVAL: Micros = Micros(7_500);

/// How long to wait before a base that doesn't answer is started again.
const ANSWER_WITHIN: Micros = Micros(1_000_000);

/// Twice the counts of a wheel at its fastest, for each microsecond.
const MOST_TICKS: f64 = 2.0 * FASTEST / PER_TICK / 1e6;

/// For how many messages a wheel can roll on after it was told to turn the other way.
const LONGEST_ROLL: f64 = 30.0;

/// Messages can come this much later than others.
const JITTER: f64 = 100_000.0;

/// The radius of the wheels by the manual, for [`TICKS_PER_TURN`]. Worn wheels are smaller, and on a carpet they sink in, so a
/// [test drive](crate::wheels::TestDrive) knows better.
pub fn wheel_radius() -> Length {
    Length::new::<millimeter>(PER_TICK * f64::from(TICKS_PER_TURN) / core::f64::consts::TAU)
}

/// Where something pushes the bumper.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bump {
    /// On the left side.
    Left,
    /// On both sides, so in the middle.
    Front,
    /// On the right side.
    Right,
}

/// What the base says of itself.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BaseReport {
    /// When it sent this, which is never after it came. If several messages come at once, their times aren't known, and some can
    /// have the time of the report before. Their counts are in the next report too, so leave those out for odometry.
    pub measured_at: Micros,
    /// The counts of the wheels, for [`WheelEncoders`](strapdown::WheelEncoders).
    pub ticks: WheelTicks,
    /// Counts are missing between the last report and this one, because nothing came for a while. Begin a new
    /// [`WheelEncoders`](strapdown::WheelEncoders) from these. The robot may stand elsewhere now.
    pub is_new_count: bool,
    /// Where something pushes the bumper, if it does. The base doesn't stop for it.
    pub bump: Option<Bump>,
    /// The left or the right wheel hangs in the air.
    pub is_lifted: bool,
    /// The base stopped itself, at a cliff, because it was lifted or because it is being charged. It drives again after
    /// [`resume`](Create2::resume).
    pub has_stopped_itself: bool,
}

/// What the base is doing, as far as this driver told it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    /// It hasn't been told anything.
    New,
    Started {
        since: Micros,
    },
    /// It is in the mode in which it drives.
    Ready,
    /// It left that mode by itself, or never took it.
    StoppedItself,
}

/// Starts a Create 2, makes it drive, and reads what it says.
///
/// Broken bytes cost only the messages that they are in. If the base lost its power or its cable was pulled, it is stopped
/// and started again.
///
/// # Examples
///
/// ```
/// use brant_drivers::create2::{Create2, wheel_radius};
/// use strapdown::uom::si::f64::{AngularVelocity, Length, Velocity};
/// use strapdown::uom::si::{length::millimeter, velocity::meter_per_second};
/// use strapdown::{DifferentialDrive, Micros};
///
/// let wheels = DifferentialDrive::new(wheel_radius(), Length::new::<millimeter>(235.0))?;
/// let mut base = Create2::new(wheels);
/// let mut bytes = Vec::new();
/// // Ask this each time before you read, and send the base what it gives.
/// base.keep_up(Micros(0), &mut bytes);
/// assert_eq!(bytes, [128, 131, 148, 4, 7, 35, 43, 44]);
///
/// // 0.2 m/s straight ahead: 200 for each wheel.
/// bytes.clear();
/// let speed = Velocity::new::<meter_per_second>(0.2);
/// base.drive(speed, AngularVelocity::default(), Micros(20_000), &mut bytes);
/// assert_eq!(bytes, [145, 0, 200, 0, 200]);
/// # Ok::<(), strapdown::NavError>(())
/// ```
#[derive(Clone, Debug)]
pub struct Create2 {
    wheels: DifferentialDrive,
    phase: Phase,
    /// When a speed was last asked for. `None` while the base is to stand still.
    driven_at: Option<Micros>,
    /// The base may still drive as it was told before the cable was pulled.
    has_to_stop: bool,
    buffer: [u8; LENGTH],
    length: usize,
    /// Bytes that came since the last good message.
    since_message: usize,
    clock: StreamClock,
    link: Link,
    last: Option<Count>,
    /// Of the left and the right wheel.
    rolling: [Rolling; 2],
    broken_messages: u32,
}

/// What the wheels had counted, and when.
#[derive(Clone, Copy, Debug)]
struct Count {
    /// When the message came.
    at: Micros,
    sent_at: Micros,
    /// As the base sends them.
    raw: [i16; 2],
    ticks: WheelTicks,
}

impl Create2 {
    /// Nothing has come so far. The base has these `wheels`.
    pub const fn new(wheels: DifferentialDrive) -> Self {
        Self {
            wheels,
            phase: Phase::New,
            driven_at: None,
            has_to_stop: false,
            buffer: [0; LENGTH],
            length: 0,
            since_message: 0,
            clock: StreamClock::new(),
            link: Link::new(PATIENCE),
            last: None,
            rolling: [Rolling::STILL; 2],
            broken_messages: 0,
        }
    }

    /// Adds to `requests` what the base has to be told now. Most of the time that is nothing.
    ///
    /// **Call it at least ten times a second**: it stops the base if nobody asked for a speed in [`COMMAND_PATIENCE`], and
    /// starts it again after it lost its power or its cable was pulled.
    pub fn keep_up(&mut self, now: Micros, requests: &mut impl Extend<u8>) {
        let is_over = |since: Micros, wait| now.since(since).is_some_and(|passed| passed >= wait);
        let is_working = self.link.state(now) == LinkState::Working;
        let has_to_start = match self.phase {
            Phase::New => true,
            Phase::Started { since } => is_over(since, ANSWER_WITHIN) && !is_working,
            Phase::Ready | Phase::StoppedItself => matches!(self.link.state(now), LinkState::Silent { .. }),
        };
        if has_to_start {
            // The start puts it into a mode in which it stands, whatever it did before.
            requests.extend([START, SAFE, STREAM, 4]);
            requests.extend(PACKETS.map(|(number, _)| number));
            self.phase = Phase::Started { since: now };
            self.driven_at = None;
            self.last = None;
            self.rolling = [Rolling::STILL; 2];
        } else if self.has_to_stop || self.driven_at.is_some_and(|since| is_over(since, COMMAND_PATIENCE)) {
            self.stop(requests);
        } else if matches!(self.phase, Phase::Started { since } if is_over(since, ANSWER_WITHIN)) {
            // It answers, but didn't take the mode.
            self.phase = Phase::StoppedItself;
        }
    }

    /// Adds to `requests` this speed ahead and this turn rate, positive to the right. If a wheel would have to go faster than
    /// 0.5 m/s, both go slower, so that the robot takes the same curve.
    ///
    /// Ask again at least some times a second, also for the same speed. One that isn't finite stops the base. A base that
    /// [stopped itself](BaseReport::has_stopped_itself) isn't asked.
    pub fn drive(
        &mut self,
        forward: Velocity,
        turn_rate: AngularVelocity,
        now: Micros,
        requests: &mut impl Extend<u8>,
    ) {
        if matches!(self.phase, Phase::New | Phase::StoppedItself) {
            return;
        }
        let rates = self.wheels.wheel_rates(forward, turn_rate);
        let radius = wheel_radius().get::<millimeter>();
        let speeds = [rates.right, rates.left].map(|rate| rate.get::<radian_per_second>() * radius);
        if !speeds.iter().all(|speed| speed.is_finite()) {
            self.stop(requests);
            return;
        }
        let slower = speeds
            .iter()
            .fold(1.0, |slower: f64, speed| slower.min(FASTEST / speed.abs()));
        self.driven_at = Some(now);
        self.has_to_stop = false;
        requests.extend(command(speeds.map(|speed| speed * slower)));
    }

    /// Adds to `requests` that the base has to stop.
    pub fn stop(&mut self, requests: &mut impl Extend<u8>) {
        self.driven_at = None;
        self.has_to_stop = false;
        requests.extend(command([0.0; 2]));
    }

    /// Adds to `requests` that a base that [stopped itself](BaseReport::has_stopped_itself) may drive again. **Look first whether
    /// it still stands at the cliff.**
    pub fn resume(&mut self, now: Micros, requests: &mut impl Extend<u8>) {
        if self.phase == Phase::StoppedItself {
            requests.extend([SAFE]);
            self.stop(requests);
            self.phase = Phase::Started { since: now };
        }
    }

    /// Takes the next byte, which came at `now`. With the last byte of a message, it gives what the base said.
    pub fn receive(&mut self, byte: u8, now: Micros) -> Option<BaseReport> {
        self.link.byte(now);
        self.since_message = self.since_message.saturating_add(1);
        if let Some(place) = self.buffer.get_mut(self.length) {
            *place = byte;
            self.length = self.length.saturating_add(1);
        }
        self.find_start();
        if self.length < LENGTH {
            return None;
        }
        let Some(report) = self.read_message(now) else {
            // Another message may begin inside of the broken one.
            self.broken_messages = self.broken_messages.saturating_add(1);
            self.drop_first();
            self.find_start();
            return None;
        };
        self.length = 0;
        self.since_message = 0;
        self.link.message(now);
        Some(report)
    }

    /// Whether the base is working.
    pub fn state(&self, now: Micros) -> LinkState {
        self.link.state(now)
    }

    /// Whether the base drives if it is asked to.
    pub fn is_ready(&self) -> bool {
        self.phase == Phase::Ready
    }

    /// How many messages were broken so far.
    pub const fn broken_messages(&self) -> u32 {
        self.broken_messages
    }

    /// Drops bytes until the rest could be the start of a message.
    fn find_start(&mut self) {
        while !self.is_start() {
            self.drop_first();
        }
    }

    fn is_start(&self) -> bool {
        let bytes = self.buffer.get(..self.length).unwrap_or_default();
        bytes.iter().zip(HEADER).all(|(byte, expected)| *byte == expected)
    }

    const fn drop_first(&mut self) {
        self.buffer.rotate_left(1);
        self.length = self.length.saturating_sub(1);
    }

    /// Reads the message in the buffer, or gives nothing if it is broken.
    fn read_message(&mut self, now: Micros) -> Option<BaseReport> {
        let sum = self.buffer.iter().fold(0_u8, |sum, byte| sum.wrapping_add(*byte));
        let [
            _,
            _,
            7,
            bumpers,
            35,
            mode,
            43,
            left_high,
            left_low,
            44,
            right_high,
            right_low,
            _,
        ] = self.buffer
        else {
            return None;
        };
        if sum != 0 {
            return None;
        }
        let raw = [[left_high, left_low], [right_high, right_low]].map(i16::from_be_bytes);
        let (ticks, is_new_count) = self.count(raw, now)?;
        let sent_at = self.sent_at(now);
        self.last = Some(Count {
            at: now,
            sent_at,
            raw,
            ticks,
        });
        self.notice_mode(mode);
        let bit = |number: u8| bumpers & number != 0;
        Some(BaseReport {
            measured_at: sent_at,
            ticks,
            is_new_count,
            bump: match (bit(2), bit(1)) {
                (true, true) => Some(Bump::Front),
                (true, false) => Some(Bump::Left),
                (false, true) => Some(Bump::Right),
                (false, false) => None,
            },
            is_lifted: bit(4 | 8),
            has_stopped_itself: self.phase == Phase::StoppedItself,
        })
    }

    /// Goes on with the counts, which the base sends in 16 bits. It gives nothing if no wheel can have gone that far, because
    /// two broken bytes can still have the right checksum.
    fn count(&mut self, raw: [i16; 2], now: Micros) -> Option<(WheelTicks, bool)> {
        let Some(last) = self.last else {
            return Some((WheelTicks::default(), true));
        };
        let [left, right] = [0, 1].map(|wheel: usize| {
            let of = |counts: &[i16; 2]| counts.get(wheel).copied().unwrap_or_default();
            i32::from(of(&raw).wrapping_sub(of(&last.raw)))
        });
        let passed = now.since(last.at).map_or(0.0, |passed| passed.0 as f64);
        let most = MOST_TICKS * (passed + JITTER);
        let is_possible = [left, right].iter().all(|gone| f64::from(gone.abs()) <= most);
        if !is_possible {
            return None;
        }
        let messages = self.messages();
        let [left_wheel, right_wheel] = &mut self.rolling;
        let ticks = WheelTicks {
            left: last.ticks.left.wrapping_add(left_wheel.step(left, messages)),
            right: last.ticks.right.wrapping_add(right_wheel.step(right, messages)),
        };
        Some((ticks, false))
    }

    /// The base leaves its mode by itself if it isn't safe to drive.
    const fn notice_mode(&mut self, mode: u8) {
        match (self.phase, mode) {
            (Phase::Started { .. }, SAFE_MODE) => {
                self.phase = Phase::Ready;
                // The start can have been lost on the way, while the base went on.
                self.has_to_stop = self.driven_at.is_none();
            }
            (Phase::Ready, SAFE_MODE) => {}
            (Phase::Ready, _) => {
                self.phase = Phase::StoppedItself;
                self.driven_at = None;
            }
            _ => {}
        }
    }

    /// How many messages the base has sent since the last good one, with this one.
    fn messages(&self) -> f64 {
        libm::round(self.since_message as f64 / LENGTH as f64).max(1.0)
    }

    /// When the message was sent that was complete at `now`.
    fn sent_at(&mut self, now: Micros) -> Micros {
        let sending = self.clock.message(self.messages(), now);
        let on_the_line = LENGTH as f64 * 10.0 * 1e6 / f64::from(BAUD_RATE);
        let found = Micros((sending.time - on_the_line).max(0.0).to_u64().unwrap_or(now.0));
        // When a message shows that those before it came late, the time found for it can be before theirs.
        self.last.as_ref().map_or(found, |last| {
            let earliest = Micros(last.sent_at.0.saturating_add(LEAST_INTERVAL.0));
            let time = found.max(earliest);
            // It can't have been sent after it came. Less than `LEAST_INTERVAL` after the last one, its speeds would be nonsense.
            if time <= now { time } else { last.sent_at }
        })
    }
}

/// Finds out which way a wheel turns, though its encoder counts the way that was asked for.
///
/// A wheel that is told to turn the other way gets slower first. So as long as it does, it still turns the old way.
#[derive(Clone, Copy, Debug)]
struct Rolling {
    /// Which way it turns: 1 is forward, -1 is back, and 0 is not known.
    way: i32,
    /// The fewest counts in a message since the base counts the other way.
    slowest: f64,
    /// For how many messages it has been so.
    messages: f64,
}

impl Rolling {
    const STILL: Self = Self {
        way: 0,
        slowest: f64::INFINITY,
        messages: 0.0,
    };

    /// By how much the wheel went on, if the base counted `gone` in the last few `messages`.
    fn step(&mut self, gone: i32, messages: f64) -> i32 {
        let speed = f64::from(gone.saturating_abs()) / messages;
        self.messages += messages;
        let has_turned = speed < 0.5 || speed > self.slowest + 1.5 || self.messages > LONGEST_ROLL;
        if self.way == 0 || gone.signum() == self.way || has_turned {
            *self = Self {
                way: gone.signum(),
                ..Self::STILL
            };
            return gone;
        }
        self.slowest = self.slowest.min(speed);
        gone.saturating_abs().saturating_mul(self.way)
    }
}

/// The command for these speeds of the right and the left wheel, in millimetres per second.
fn command(speeds: [f64; 2]) -> [u8; 5] {
    let [right, left] = speeds.map(|speed| libm::round(speed).to_i16().unwrap_or(0).to_be_bytes());
    [DRIVE_WHEELS, right[0], right[1], left[0], left[1]]
}

#[cfg(test)]
mod tests {
    use super::{Create2, LENGTH, PACKETS, wheel_radius};
    use std::vec::Vec;
    use strapdown::uom::si::f64::Length;
    use strapdown::uom::si::length::millimeter;
    use strapdown::{DifferentialDrive, Micros, WheelTicks};

    fn message(left: i16, right: i16) -> [u8; LENGTH] {
        let ([left_high, left_low], [right_high, right_low]) = (left.to_be_bytes(), right.to_be_bytes());
        let mut bytes = [
            19, 10, 7, 0, 35, 2, 43, left_high, left_low, 44, right_high, right_low, 0,
        ];
        bytes[12] = bytes.iter().fold(0_u8, |sum, byte| sum.wrapping_sub(*byte));
        bytes
    }

    fn base() -> Create2 {
        Create2::new(DifferentialDrive::new(wheel_radius(), Length::new::<millimeter>(235.0)).unwrap())
    }

    #[test]
    fn a_message_has_the_length_of_its_packets() {
        let packets: usize = PACKETS.iter().map(|(_, length)| length + 1).sum();
        assert_eq!(packets, usize::from(super::HEADER[1]));
        assert_eq!(packets + 3, LENGTH);
    }

    #[test]
    fn counts_go_on_over_the_end_of_the_counter() {
        let mut base = base();
        let mut read = |bytes: &[u8], now: u64| -> Vec<_> {
            bytes
                .iter()
                .filter_map(|byte| base.receive(*byte, Micros(now)))
                .collect()
        };
        let first = read(&message(i16::MAX, i16::MIN), 1_000_000);
        assert!(first[0].is_new_count);
        assert_eq!(first[0].ticks, WheelTicks::default());
        let second = read(&message(i16::MIN + 9, i16::MAX - 4), 1_015_000);
        assert_eq!(second[0].ticks, WheelTicks { left: 10, right: -5 });
    }

    /// As from a USB adapter that gives everything it has at once.
    #[test]
    fn no_time_is_after_the_message_came() {
        let mut base = base();
        let (mut last, mut standstills) = (Micros(0), 0);
        for batch in 1..=100_u64 {
            let now = Micros(batch * 100_000);
            for number in 0..7 {
                let count = i16::try_from(batch * 7 + number).unwrap();
                let reports: Vec<_> = message(count, count)
                    .iter()
                    .filter_map(|byte| base.receive(*byte, now))
                    .collect();
                let time = reports[0].measured_at;
                assert!(time <= now, "{time:?} is after {now:?}");
                let passed = time.since(last).unwrap();
                assert!(passed == Micros(0) || passed >= super::LEAST_INTERVAL, "{passed:?}");
                standstills += u32::from(passed == Micros(0));
                last = time;
            }
        }
        assert_eq!(base.broken_messages(), 0);
        // Once the pace is known, nearly every message has a time of its own.
        assert!(standstills < 40, "{standstills}");
    }

    /// Two broken bytes can make the same sum.
    #[test]
    fn a_jump_that_no_wheel_can_make_is_not_read() {
        let mut base = base();
        let read = |base: &mut Create2, bytes: &[u8], now: u64| -> Vec<_> {
            bytes
                .iter()
                .filter_map(|byte| base.receive(*byte, Micros(now)))
                .collect()
        };
        read(&mut base, &message(100, 100), 1_000_000);
        assert_eq!(read(&mut base, &message(5_000, 100), 1_015_000), []);
        assert_eq!(base.broken_messages(), 1);
        let after = read(&mut base, &message(110, 110), 1_030_000);
        assert_eq!(after[0].ticks, WheelTicks { left: 10, right: 10 });
    }

    #[test]
    fn a_good_message_after_the_start_of_a_broken_one_is_read() {
        let mut base = base();
        let mut bytes = Vec::from([19, 10, 7, 19, 10]);
        bytes.extend(message(1, 2));
        let reports = bytes.iter().filter_map(|byte| base.receive(*byte, Micros(1_000_000)));
        assert_eq!(reports.count(), 1);
    }
}

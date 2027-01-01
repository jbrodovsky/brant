//! The robot base iRobot Create 2.

use std::collections::VecDeque;
use std::f64::consts::TAU;

use num_traits::ToPrimitive;
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::AngularVelocity;
use strapdown::{Micros, WheelRates};

use crate::devices::Sent;

/// Counts in a turn of a wheel.
const COUNTS_PER_TURN: f64 = 508.8;

/// What the base takes for the radius of its wheels, in millimetres.
const RADIUS: f64 = 36.0;

/// The fastest that it lets a wheel go, in millimetres per second.
const FASTEST: i16 = 500;

/// It sends what it was asked for every 15 ms.
const PERIOD: Micros = Micros(15_000);

/// In which mode the base is. The numbers are those that it says.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Mode {
    #[default]
    Off = 0,
    Passive = 1,
    Safe = 2,
    Full = 3,
}

/// The robot base iRobot Create 2, by its [manual][manual]. It drives as it is told, counts its wheels, and says so every 15 ms.
///
/// **It goes on at the last speed until it is told another one**, as the real one does. In the safe mode it stops itself if it is
/// [lifted](Self::lift) or comes to a [cliff](Self::come_to_a_cliff).
///
/// It knows the commands to start, to change its mode, to set the speed of each wheel, and to send sensor packets all the time. Of
/// these it knows the packets for the bumpers and wheel drops, the mode, and the counts of the wheels. It has no motion of its
/// own: [`wheel_rates`](Self::wheel_rates) is what its motors want, and [`advance`](Self::advance) takes what the wheels did.
///
/// [manual]: https://edu.irobot.com/learning-library/create-2-open-interface-spec
///
/// # Examples
///
/// ```
/// use brant::devices::Create2;
/// use strapdown::Micros;
///
/// let mut base = Create2::new();
/// // Start, safe mode, and 100 mm/s for both wheels.
/// base.receive(&[128, 131, 145, 0, 100, 0, 100]);
/// let rates = base.wheel_rates();
/// assert_eq!(rates.left, rates.right);
///
/// // Send the counts of the left wheel. It sends them at 0, 15, 30 ms and so on.
/// base.receive(&[148, 1, 43]);
/// let sent = base.advance(Micros(100_000), rates);
/// assert_eq!(sent.len(), 7);
/// assert_eq!(sent[6].bytes[..3], [19, 3, 43]);
/// ```
#[derive(Clone, Debug, Default)]
pub struct Create2 {
    mode: Mode,
    /// Commands that aren't complete.
    received: VecDeque<u8>,
    /// Of the left and the right wheel, in millimetres per second.
    speeds: [i16; 2],
    /// What the wheels counted. The part after the point is on its way to the next count.
    counts: [f64; 2],
    stream: Vec<u8>,
    now: Micros,
    next_message: Micros,
    is_bumped: [bool; 2],
    is_lifted: bool,
}

impl Create2 {
    /// A base that was just switched on. It has to be told to start.
    pub fn new() -> Self {
        Self::default()
    }

    /// Takes its power away and gives it back: it knows nothing any more, and counts from zero.
    pub fn restart(&mut self) {
        *self = Self {
            now: self.now,
            next_message: self.next_message,
            ..Self::default()
        };
    }

    /// Lifts it, so that its wheels drop, or puts it down again.
    pub const fn lift(&mut self, is_lifted: bool) {
        self.is_lifted = is_lifted;
        self.guard();
    }

    /// Its sensors see no floor for a moment.
    pub const fn come_to_a_cliff(&mut self) {
        if matches!(self.mode, Mode::Safe) {
            self.become_passive();
        }
    }

    /// Pushes the left and the right side of the bumper, or lets them go. It says so, and drives on.
    pub const fn bump(&mut self, left: bool, right: bool) {
        self.is_bumped = [left, right];
    }

    /// Takes the bytes of commands. A command can come in parts.
    pub fn receive(&mut self, bytes: &[u8]) {
        self.received.extend(bytes);
        while let Some(command) = self.next_command() {
            self.obey(&command);
        }
    }

    /// How fast its motors want to turn the wheels.
    pub fn wheel_rates(&self) -> WheelRates {
        let [left, right] = self
            .speeds
            .map(|speed| AngularVelocity::new::<radian_per_second>(f64::from(speed) / RADIUS));
        WheelRates { left, right }
    }

    /// Goes on to `now`, while its wheels turn at these `rates`. It gives what it sent.
    pub fn advance(&mut self, now: Micros, rates: WheelRates) -> Vec<Sent> {
        let mut sent = Vec::new();
        while self.next_message <= now {
            self.turn_wheels(self.next_message, rates);
            sent.extend(self.message());
            self.next_message = Micros(self.next_message.0.saturating_add(PERIOD.0));
        }
        self.turn_wheels(now, rates);
        sent
    }

    fn turn_wheels(&mut self, until: Micros, rates: WheelRates) {
        let seconds = until.since(self.now).map_or(0.0, Micros::as_seconds);
        self.now = self.now.max(until);
        let rates = [rates.left, rates.right].map(|rate| rate.get::<radian_per_second>());
        for ((count, rate), speed) in self.counts.iter_mut().zip(rates).zip(self.speeds) {
            // The encoder sees that the wheel turns, but not which way: it takes the way that the motor should turn.
            let way = if speed < 0 { -1.0 } else { 1.0 };
            *count += way * rate.abs() * seconds / TAU * COUNTS_PER_TURN;
        }
    }

    /// The next command with all its bytes. Bytes that begin none are dropped.
    fn next_command(&mut self) -> Option<Vec<u8>> {
        loop {
            let length = match self.received.front()? {
                128 | 131 | 132 | 173 => 1,
                145 => 5,
                148 => usize::from(*self.received.get(1)?).saturating_add(2),
                _ => {
                    self.received.pop_front();
                    continue;
                }
            };
            return (self.received.len() >= length).then(|| self.received.drain(..length).collect());
        }
    }

    fn obey(&mut self, command: &[u8]) {
        match (command, self.mode) {
            ([128], _) => self.become_passive(),
            ([173], _) => {
                self.become_passive();
                self.mode = Mode::Off;
                self.stream.clear();
            }
            // Before the start it listens to nothing else.
            (_, Mode::Off) => {}
            ([131], _) => {
                self.mode = Mode::Safe;
                self.guard();
            }
            ([132], _) => self.mode = Mode::Full,
            ([145, right_high, right_low, left_high, left_low], Mode::Safe | Mode::Full) => {
                let speeds = [[*left_high, *left_low], [*right_high, *right_low]];
                self.speeds = speeds.map(|speed| i16::from_be_bytes(speed).clamp(-FASTEST, FASTEST));
            }
            ([148, _, packets @ ..], _) => self.stream = packets.to_vec(),
            _ => {}
        }
    }

    const fn become_passive(&mut self) {
        self.mode = Mode::Passive;
        self.speeds = [0; 2];
    }

    /// In the safe mode, it doesn't drive while it is lifted.
    const fn guard(&mut self) {
        if self.is_lifted && matches!(self.mode, Mode::Safe) {
            self.become_passive();
        }
    }

    /// What it says now, if it was asked for something.
    fn message(&self) -> Option<Sent> {
        let mut packets = Vec::new();
        for number in &self.stream {
            packets.push(*number);
            match number {
                7 => {
                    let [left, right] = self.is_bumped.map(u8::from);
                    let lifted = u8::from(self.is_lifted);
                    packets.push(right | left << 1 | lifted << 2 | lifted << 3);
                }
                35 => packets.push(self.mode as u8),
                43 => packets.extend(count(self.counts[0])),
                44 => packets.extend(count(self.counts[1])),
                // It doesn't know the length of the others.
                _ => return None,
            }
        }
        let length = packets.len().to_u8().filter(|length| *length > 0)?;
        let mut bytes = vec![19, length];
        bytes.extend(packets);
        let sum = bytes.iter().fold(0_u8, |sum, byte| sum.wrapping_add(*byte));
        bytes.push(sum.wrapping_neg());
        // Bytes of 10 bits, at 115200 bits per second.
        let on_the_line = bytes.len() as f64 * 10.0 / 115_200.0 * 1e6;
        Some(Sent {
            at: Micros(self.now.0.saturating_add(on_the_line.to_u64()?)),
            bytes,
        })
    }
}

/// A count as it is sent: 16 bits, which go on at the other end.
fn count(counts: f64) -> [u8; 2] {
    let wrapped = (counts.floor() + 32_768.0).rem_euclid(65_536.0) - 32_768.0;
    wrapped.to_i16().unwrap_or(0).to_be_bytes()
}

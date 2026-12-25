//! The IMU chip ICM-42688-P.

use std::cell::RefCell;
use std::collections::VecDeque;
use std::convert::Infallible;
use std::rc::Rc;

use embedded_hal::delay::DelayNs;
use embedded_hal::spi::{ErrorType, Operation, SpiDevice};
use num_traits::ToPrimitive;
use strapdown::Micros;
use strapdown::nalgebra::Vector3;

/// The registers of the first bank that are more than zero after a reset. The chip has more that it doesn't simulate.
const AFTER_RESET: [(u8, u8); 8] = [
    (0x13, 0x05),
    (0x4C, 0x30),
    (0x4D, 0x91),
    (0x4F, 0x06),
    (0x50, 0x06),
    (0x54, 0x23),
    (0x64, 0x10),
    (0x75, 0x47),
];
/// Those that a driver may set. All others are a mistake.
const CAN_BE_SET: [u8; 10] = [0x11, 0x16, 0x4B, 0x4C, 0x4D, 0x4E, 0x4F, 0x50, 0x5F, 0x76];
const DATA: u8 = 0x30;
const MEMORY: usize = 2_048;

/// In nanoseconds.
const RESET_TAKES: u64 = 1_000_000;
const SWITCHING_ON_TAKES: u64 = 200_000;
const GYROSCOPE_STARTS_IN: u64 = 45_000_000;

/// How the chip moves, in its own axes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ImuMotion {
    /// In radians per second.
    pub turn_rate: Vector3<f64>,
    /// In metres per second squared. A chip that lies still with its print up has +9.8 in z.
    pub specific_force: Vector3<f64>,
}

/// The chip, with those of its registers that a driver needs.
///
/// It doesn't forgive what the real one doesn't: a write that comes too early is lost, and noted in
/// [`mistakes`](Self::mistakes). It has no noise and no bias of its own, so put them into the motion.
#[derive(Clone, Debug)]
pub struct Icm42688 {
    /// The real time in nanoseconds.
    now: u64,
    /// How much faster than right its clock runs, as a part of one.
    clock_error: f64,
    registers: [u8; 128],
    memory: VecDeque<u8>,
    /// Until then, it takes no writes.
    busy_until: u64,
    /// When the gyroscope has numbers.
    turning_from: u64,
    /// When the next sample is due.
    next_at: f64,
    motion: ImuMotion,
    is_connected: bool,
    mistakes: Vec<String>,
}

impl Icm42688 {
    /// A chip that just got power, whose clock runs too fast by `clock_error` parts of one: 0.01 is one percent.
    pub fn new(clock_error: f64) -> Self {
        let mut chip = Self {
            now: 0,
            clock_error,
            registers: [0; 128],
            memory: VecDeque::new(),
            busy_until: 0,
            turning_from: 0,
            next_at: 0.0,
            motion: ImuMotion::default(),
            is_connected: true,
            mistakes: Vec::new(),
        };
        chip.restart();
        chip
    }

    /// Takes its power away and gives it back: it forgets its settings.
    pub fn restart(&mut self) {
        self.registers = [0; 128];
        for (register, value) in AFTER_RESET {
            self.put(register, value);
        }
        self.memory.clear();
        self.busy_until = self.now.saturating_add(RESET_TAKES);
    }

    /// Breaks the line on which it answers, or mends it. Without it, the driver reads only ones.
    pub const fn connect(&mut self, is_connected: bool) {
        self.is_connected = is_connected;
    }

    /// What the driver did that the real chip doesn't allow.
    pub fn mistakes(&self) -> &[String] {
        &self.mistakes
    }

    /// The real time.
    pub fn now(&self) -> Micros {
        Micros(self.now.checked_div(1_000).unwrap_or(0))
    }

    /// Lets the time go on until `until`. The chip moves as `motion` says at each time in seconds.
    pub fn run(&mut self, until: Micros, mut motion: impl FnMut(f64) -> ImuMotion) {
        self.go_on(until.0.saturating_mul(1_000), &mut motion);
    }

    fn go_on(&mut self, until: u64, motion: &mut dyn FnMut(f64) -> ImuMotion) {
        while let Some(interval) = self.interval()
            && self.next_at <= until as f64
        {
            self.now = self.next_at.round().to_u64().unwrap_or(until);
            self.motion = motion(self.next_at * 1e-9);
            self.sample();
            self.next_at += interval;
        }
        self.now = self.now.max(until);
    }

    /// The nanoseconds between two samples, or `None` if it is off.
    fn interval(&self) -> Option<f64> {
        let hertz = match self.get(0x4F) & 0x0F {
            0x04 => 4_000.0,
            0x05 => 2_000.0,
            0x06 => 1_000.0,
            0x0F => 500.0,
            _ => return None,
        };
        (self.get(0x4E) & 0x0F == 0x0F).then(|| 1e9 / hertz / (1.0 + self.clock_error))
    }

    /// Puts a sample into the memory, if it is told to keep them.
    fn sample(&mut self) {
        if self.get(0x16) >> 6 != 1 || self.get(0x5F) & 0x03 != 0x03 {
            return;
        }
        let force = self.motion.specific_force * 32_768.0 / (16.0 * 9.806_65);
        let rate = self.motion.turn_rate.map(f64::to_degrees) * 32_768.0 / 2_000.0;
        let is_turning = self.now >= self.turning_from;
        let high_first = self.get(0x4C) & 0x10 != 0;
        // It has acceleration and turn rate, and the chip's time.
        self.memory.push_back(0x68);
        for (number, is_known) in force
            .iter()
            .map(|x| (x, true))
            .chain(rate.iter().map(|x| (x, is_turning)))
        {
            let number = number.round().clamp(-32_767.0, 32_767.0).to_i16();
            let number = number.filter(|_| is_known).unwrap_or(i16::MIN);
            self.memory.extend(if high_first {
                number.to_be_bytes()
            } else {
                number.to_le_bytes()
            });
        }
        let time = self.next_at * 1e-3 * (1.0 + self.clock_error) % 65_536.0;
        self.memory.push_back(0);
        self.memory.extend(time.to_u16().unwrap_or(0).to_be_bytes());
        while self.memory.len() > MEMORY {
            self.memory.drain(..16);
        }
    }

    fn get(&self, register: u8) -> u8 {
        self.registers.get(usize::from(register)).copied().unwrap_or(0)
    }

    fn put(&mut self, register: u8, value: u8) {
        if let Some(place) = self.registers.get_mut(usize::from(register)) {
            *place = value;
        }
    }

    fn note(&mut self, mistake: &str, register: u8) {
        self.mistakes.push(format!("{mistake}: register {register:#04x}"));
    }

    fn write(&mut self, register: u8, value: u8) {
        if self.now < self.busy_until {
            return self.note("written to too early", register);
        }
        if !CAN_BE_SET.contains(&register) {
            return self.note("not simulated, or read only", register);
        }
        let is_on = self.get(0x4E) & 0x0F != 0;
        if is_on && matches!(register, 0x16 | 0x4C | 0x4D | 0x5F) {
            self.note("changed while it measures", register);
        }
        match register {
            0x11 if value & 1 == 1 => self.restart(),
            0x4B if value == 0x02 => self.memory.clear(),
            0x4E => {
                self.put(register, value);
                if !is_on {
                    self.busy_until = self.now.saturating_add(SWITCHING_ON_TAKES);
                    self.turning_from = self.now.saturating_add(GYROSCOPE_STARTS_IN);
                    self.next_at = self.now as f64 + self.interval().unwrap_or(0.0);
                }
            }
            0x76 if value != 0 => self.note("this bank isn't simulated", register),
            _ => self.put(register, value),
        }
    }

    /// One byte from `register`.
    fn read(&mut self, register: u8) -> u8 {
        if self.now < self.busy_until && self.get(0x4E) == 0 {
            self.note("read too early", register);
            return 0;
        }
        let count = self.memory.len();
        let in_samples = self.get(0x4C) & 0x40 != 0;
        let count = if in_samples { count.checked_div(16) } else { Some(count) };
        let [mut first, mut second] = count.and_then(|count| count.to_u16()).unwrap_or(0).to_be_bytes();
        if self.get(0x4C) & 0x20 == 0 {
            (first, second) = (second, first);
        }
        match register {
            0x2E => first,
            0x2F => second,
            DATA => self.memory.pop_front().unwrap_or(0xFF),
            _ => self.get(register),
        }
    }

    fn transfer(&mut self, operations: &mut [Operation<'_, u8>]) {
        let mut register = None;
        for operation in operations {
            match operation {
                Operation::Write([address, values @ ..]) if register.is_none() => {
                    register = Some(address & 0x7F);
                    if address & 0x80 == 0 {
                        for (value, to) in values.iter().zip(*address..) {
                            self.write(to, *value);
                        }
                    }
                }
                Operation::Read(values) => {
                    for value in values.iter_mut() {
                        let from = register.unwrap_or(0);
                        *value = self.read(from);
                        // The memory is read at one address, and the others one after another.
                        register = Some(if from == DATA { from } else { from.saturating_add(1) });
                        if !self.is_connected {
                            *value = 0xFF;
                        }
                    }
                }
                Operation::DelayNs(time) => self.wait(*time),
                _ => self.note("this kind of transfer isn't simulated", register.unwrap_or(0)),
            }
        }
    }

    /// Lets the time go on while the chip moves as before.
    fn wait(&mut self, nanoseconds: u32) {
        let motion = self.motion;
        self.go_on(self.now.saturating_add(u64::from(nanoseconds)), &mut |_| motion);
    }
}

/// The bus to a chip, for its driver. It is also the clock with which the driver waits, during which the chip goes on.
#[derive(Clone, Debug)]
pub struct ImuBus(Rc<RefCell<Icm42688>>);

impl ImuBus {
    /// Connects the chip. The simulation keeps a hold of it, too.
    pub const fn new(chip: Rc<RefCell<Icm42688>>) -> Self {
        Self(chip)
    }
}

impl ErrorType for ImuBus {
    type Error = Infallible;
}

impl SpiDevice for ImuBus {
    fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), Infallible> {
        self.0.borrow_mut().transfer(operations);
        Ok(())
    }
}

impl DelayNs for ImuBus {
    fn delay_ns(&mut self, nanoseconds: u32) {
        self.0.borrow_mut().wait(nanoseconds);
    }
}

//! The IMU chip ICM-42688-P, on an SPI bus.
//!
//! The chip measures by its own clock and keeps the samples until they are read, up to 128 of them. So none is lost if the
//! autopilot is late, and it doesn't need an interrupt line. The driver finds out how fast that clock really runs, as the
//! datasheet allows it to be wrong by a percent or more, and every angle with it.
//!
//! The bus is anything with the traits of [`embedded_hal`], up to 24 MHz in mode 0 or 3. Nothing on it has a checksum: a bit
//! that is flipped in a number is not noticed.
//!
//! [The datasheet](https://invensense.tdk.com/products/icm-42688-p/) has the registers. We could only read a part
//! of it, so the addresses and bits here are those of the open `icm426xx` crate. One setting isn't in it: the chip
//! changes its scale by itself when it turns slowly, which other open drivers switch off, and so does this one.

use core::fmt;
use core::iter;

use embedded_hal::delay::DelayNs;
use embedded_hal::spi::{Operation, SpiDevice};
use num_traits::ToPrimitive;
use strapdown::nalgebra::{Matrix3, Rotation3, UnitQuaternion, Vector3};
use strapdown::{Body, Frame, ImuIncrement, Micros, Rot, SensorEvent, SensorSample, Vec3};

use crate::sample_clock::{SampleClock, Taken};
use crate::{Link, LinkState};

/// What the chip says that it is.
const WHO_AM_I: u8 = 0x47;

/// Set in the address to read and not to write.
const READ: u8 = 0x80;

/// How many bytes a sample has: a header, six numbers of two bytes, the temperature and the chip's time.
const LENGTH: usize = 16;

/// The memory of the chip is full with this many samples.
const FULL: usize = 128;

/// The chip never has more, as one more may come while it is read.
const MOST: usize = 130;

/// The header of a sample with acceleration and turn rate in 16 bits. The lower half says other things.
const HEADER: u8 = 0x60;

/// Stands for a number that the chip doesn't have.
const NO_NUMBER: i16 = i16::MIN;

/// Radians per second for each step of a turn rate, at up to 2000 degrees per second.
const TURN_RATE_STEP: f64 = 2_000.0 * core::f64::consts::PI / 180.0 / 32_768.0;

/// Metres per second squared for each step of an acceleration, at up to 16 g.
const ACCELERATION_STEP: f64 = 16.0 * 9.806_65 / 32_768.0;

/// A chip that works has samples much sooner.
const PATIENCE: Micros = Micros(20_000);

mod register {
    pub(super) const DEVICE_CONFIG: u8 = 0x11;
    pub(super) const FIFO_CONFIG: u8 = 0x16;
    pub(super) const FIFO_COUNT: u8 = 0x2E;
    pub(super) const FIFO_DATA: u8 = 0x30;
    pub(super) const SIGNAL_PATH_RESET: u8 = 0x4B;
    pub(super) const INTF_CONFIG0: u8 = 0x4C;
    pub(super) const INTF_CONFIG1: u8 = 0x4D;
    pub(super) const PWR_MGMT0: u8 = 0x4E;
    pub(super) const GYRO_CONFIG0: u8 = 0x4F;
    pub(super) const ACCEL_CONFIG0: u8 = 0x50;
    pub(super) const FIFO_CONFIG1: u8 = 0x5F;
    pub(super) const WHO_AM_I: u8 = 0x75;
    pub(super) const REG_BANK_SEL: u8 = 0x76;
}

/// The axes that are printed on the chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Chip;

impl Frame for Chip {}

/// A direction of the vehicle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// To the front.
    Forward,
    /// To the back.
    Backward,
    /// To the right.
    Right,
    /// To the left.
    Left,
    /// Downwards.
    Down,
    /// Upwards.
    Up,
}

impl Direction {
    /// In forward, right and down.
    fn unit(self) -> Vector3<f64> {
        match self {
            Self::Forward => Vector3::x(),
            Self::Backward => -Vector3::x(),
            Self::Right => Vector3::y(),
            Self::Left => -Vector3::y(),
            Self::Down => Vector3::z(),
            Self::Up => -Vector3::z(),
        }
    }
}

/// How the chip sits in the vehicle, if its x-axis and its y-axis point there. Returns `None` if both are along the same line.
///
/// # Examples
///
/// ```
/// use brant_drivers::icm42688::{Direction, mounting};
///
/// // With the print on top and the x-axis to the front.
/// assert!(mounting(Direction::Forward, Direction::Left).is_some());
/// assert!(mounting(Direction::Forward, Direction::Backward).is_none());
/// ```
pub fn mounting(x: Direction, y: Direction) -> Option<Rot<Chip, Body>> {
    let (x, y) = (x.unit(), y.unit());
    let z = x.cross(&y);
    let axes = Rotation3::from_matrix_unchecked(Matrix3::from_columns(&[x, y, z]));
    (z.norm() > 0.5).then(|| Rot::from_raw(UnitQuaternion::from_rotation_matrix(&axes)))
}

/// How many samples the chip takes in a second.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SampleRate {
    /// 500. The memory of the chip lasts for 256 ms.
    Hz500,
    /// 1000. The memory of the chip lasts for 128 ms.
    #[default]
    Hz1000,
    /// 2000. The memory of the chip lasts for 64 ms.
    Hz2000,
    /// 4000. The memory of the chip lasts for 32 ms.
    Hz4000,
}

impl SampleRate {
    const fn interval(self) -> Micros {
        Micros(match self {
            Self::Hz500 => 2_000,
            Self::Hz1000 => 1_000,
            Self::Hz2000 => 500,
            Self::Hz4000 => 250,
        })
    }

    const fn code(self) -> u8 {
        match self {
            Self::Hz500 => 0x0F,
            Self::Hz1000 => 0x06,
            Self::Hz2000 => 0x05,
            Self::Hz4000 => 0x04,
        }
    }
}

/// Why the chip couldn't be set up or read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Error<Bus> {
    /// The bus itself failed.
    Bus(Bus),
    /// Another chip answered, or none: then this is mostly 0 or 255.
    WrongChip {
        /// What it says that it is, and not 0x47.
        found: u8,
    },
    /// The chip didn't keep a setting.
    NotSet {
        /// The address of the register.
        register: u8,
    },
}

impl<Bus: fmt::Debug> fmt::Display for Error<Bus> {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Bus(error) => write!(formatter, "the SPI bus failed: {error:?}"),
            Self::WrongChip { found } => {
                write!(
                    formatter,
                    "not an ICM-42688-P: it says {found:#04x} and not {WHO_AM_I:#04x}"
                )
            }
            Self::NotSet { register } => write!(formatter, "register {register:#04x} didn't keep its setting"),
        }
    }
}

impl<Bus: fmt::Debug> core::error::Error for Error<Bus> {}

/// Sets up and reads an ICM-42688-P. `brant-drivers`' README has an example.
#[derive(Clone, Debug)]
pub struct Icm42688<Spi> {
    spi: Spi,
    mounting: Rot<Chip, Body>,
    rate: SampleRate,
    clock: SampleClock,
    link: Link,
    /// When the last sample that was read ended.
    read_until: Option<Micros>,
    buffer: [[u8; LENGTH]; MOST],
}

impl<Spi: SpiDevice> Icm42688<Spi> {
    /// A chip on `spi` that sits in the vehicle as `mounting` says. It has to be [set up](Self::set_up).
    pub const fn new(spi: Spi, mounting: Rot<Chip, Body>, rate: SampleRate) -> Self {
        Self {
            spi,
            mounting,
            rate,
            clock: SampleClock::new(rate.interval()),
            link: Link::new(PATIENCE),
            read_until: None,
            buffer: [[0; LENGTH]; MOST],
        }
    }

    /// Resets the chip and starts it. This waits for some 55 ms. Call it again if [`state`](Self::state) says that the chip went
    /// silent, as it forgets everything without power.
    ///
    /// # Errors
    ///
    /// Returns an [`Error`] if the bus fails, if it is another chip, or if it doesn't keep a setting.
    pub fn set_up(&mut self, delay: &mut impl DelayNs) -> Result<(), Error<Spi::Error>> {
        self.clock.interrupt();
        self.write(register::REG_BANK_SEL, 0)?;
        self.write(register::DEVICE_CONFIG, 1)?;
        delay.delay_ms(2);
        let [found] = self.read_registers(register::WHO_AM_I)?;
        if found != WHO_AM_I {
            return Err(Error::WrongChip { found });
        }
        let settings = [
            // Counts samples and not bytes, the high byte first, and I2C is off.
            (register::INTF_CONFIG0, 0x73),
            // The scale stays as it is.
            (register::INTF_CONFIG1, 0x51),
            (register::GYRO_CONFIG0, self.rate.code()),
            (register::ACCEL_CONFIG0, self.rate.code()),
            // Acceleration, turn rate and temperature, and a read can take a part of them.
            (register::FIFO_CONFIG1, 0x47),
            // When it is full, the oldest go.
            (register::FIFO_CONFIG, 0x40),
        ];
        for (register, value) in settings {
            self.write(register, value)?;
            if self.read_registers(register)? != [value] {
                return Err(Error::NotSet { register });
            }
        }
        // Both on, with low noise. The chip can't be written to for 200 us, and the gyroscope needs some 45 ms.
        self.write(register::PWR_MGMT0, 0x0F)?;
        delay.delay_ms(50);
        self.write(register::SIGNAL_PATH_RESET, 0x02)?;
        // Whatever was wrong before is over.
        self.link = Link::new(PATIENCE);
        Ok(())
    }

    /// Reads all samples that the chip has. Look at the clock for `now` right before.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Bus`] if the bus fails.
    pub fn read(&mut self, now: Micros) -> Result<Reading<'_>, Error<Spi::Error>> {
        let count = usize::from(u16::from_be_bytes(self.read_registers(register::FIFO_COUNT)?));
        let Some(samples) = self.buffer.get_mut(..count).filter(|samples| !samples.is_empty()) else {
            // The first read after a set-up counts even if it finds nothing, or a chip that never starts would seem to be waited
            // for all the time.
            if count > 0 || self.link.state(now) == LinkState::Waiting {
                self.link.byte(now);
            }
            return Ok(Reading::empty(now));
        };
        let address = [register::FIFO_DATA | READ];
        let mut operations = [Operation::Write(&address), Operation::Read(samples.as_flattened_mut())];
        self.spi.transaction(&mut operations).map_err(Error::Bus)?;
        self.link.byte(now);
        if samples.iter().any(|[header, ..]| header & 0xF0 != HEADER) {
            // Whatever this is, the next read shall begin with a whole sample.
            self.clock.interrupt();
            self.write(register::SIGNAL_PATH_RESET, 0x02)?;
            return Ok(Reading::empty(now));
        }
        self.link.message(now);
        if count >= FULL {
            self.clock.interrupt();
        }
        let taken = self.clock.read(count.to_u32().unwrap_or(u32::MAX), now);
        Ok(self.reading(count, taken, now))
    }

    /// Whether the chip works.
    pub fn state(&self, now: Micros) -> LinkState {
        self.link.state(now)
    }

    fn reading(&mut self, count: usize, taken: Taken, now: Micros) -> Reading<'_> {
        let end = taken.from + count as f64 * taken.interval;
        let before = self.read_until.filter(|_| !taken.follows);
        // Samples can't begin before the last ones ended.
        let from = before.map_or(taken.from, |before| taken.from.max(before.0 as f64));
        let from = from.min(end);
        self.read_until = Some(as_micros(end));
        Reading {
            samples: self.buffer.get(..count).unwrap_or_default(),
            mounting: self.mounting,
            taken: Taken {
                from,
                interval: (end - from) / count as f64,
                follows: taken.follows,
            },
            gap_from: before.filter(|before| *before < as_micros(from)),
            read_at: now,
        }
    }

    fn write(&mut self, register: u8, value: u8) -> Result<(), Error<Spi::Error>> {
        self.spi.write(&[register, value]).map_err(Error::Bus)
    }

    fn read_registers<const COUNT: usize>(&mut self, first: u8) -> Result<[u8; COUNT], Error<Spi::Error>> {
        let mut values = [0; COUNT];
        self.spi
            .transaction(&mut [Operation::Write(&[first | READ]), Operation::Read(&mut values)])
            .map_err(Error::Bus)?;
        Ok(values)
    }
}

fn as_micros(time: f64) -> Micros {
    Micros(libm::round(time).to_u64().unwrap_or(0))
}

/// What one read gave.
#[derive(Clone, Copy, Debug)]
pub struct Reading<'a> {
    samples: &'a [[u8; LENGTH]],
    mounting: Rot<Chip, Body>,
    taken: Taken,
    /// If samples are missing, when the last one before them ended.
    gap_from: Option<Micros>,
    read_at: Micros,
}

impl Reading<'_> {
    fn empty(now: Micros) -> Self {
        Self {
            samples: &[],
            mounting: Rot::from_raw(UnitQuaternion::identity()),
            taken: Taken {
                from: now.0 as f64,
                interval: 0.0,
                follows: false,
            },
            gap_from: None,
            read_at: now,
        }
    }

    /// The samples for `strapdown`, in the axes of the vehicle, the oldest first. Each begins where the last one ended. If some
    /// are missing, there is a gap between them, which is an event of its own.
    pub fn events(&self) -> impl Iterator<Item = SensorEvent> + '_ {
        let begins = iter::successors(Some(0.0), |index| Some(index + 1.0))
            .map(|index: f64| as_micros(self.taken.from + index * self.taken.interval));
        let ends = begins.clone().skip(1);
        let gap = self
            .gap_from
            .map(|from| self.event(from, gap_until(as_micros(self.taken.from))));
        let samples = self.samples.iter().zip(begins.zip(ends));
        gap.into_iter()
            .chain(samples.map(|(sample, (begin, end))| self.sample_event(sample, begin, end)))
    }

    /// Whether the vehicle turned or shook more than the chip can measure, so that some numbers are too small.
    pub fn is_clipped(&self) -> bool {
        let mut numbers = self.samples.iter().filter_map(numbers).flatten();
        numbers.any(|number| number.unsigned_abs() >= i16::MAX.unsigned_abs())
    }

    fn sample_event(&self, sample: &[u8; LENGTH], begin: Micros, end: Micros) -> SensorEvent {
        let interval = end.since(begin).unwrap_or(Micros(0));
        let Some([force_x, force_y, force_z, rate_x, rate_y, rate_z]) = numbers(sample) else {
            return self.event(begin, gap_until(end));
        };
        let in_axes = |x: i16, y: i16, z: i16, step: f64| {
            Vector3::new(f64::from(x), f64::from(y), f64::from(z)) * (step * interval.as_seconds())
        };
        let angle = in_axes(rate_x, rate_y, rate_z, TURN_RATE_STEP);
        let velocity = in_axes(force_x, force_y, force_z, ACCELERATION_STEP);
        let increment = ImuIncrement {
            angle: self.mounting * Vec3::from_si(angle),
            velocity: self.mounting * Vec3::from_si(velocity),
            interval,
        };
        self.event(end, SensorSample::Imu(increment))
    }

    const fn event(&self, measured_at: Micros, sample: SensorSample) -> SensorEvent {
        SensorEvent {
            measured_at,
            available_at: self.read_at,
            sample,
        }
    }
}

const fn gap_until(until: Micros) -> SensorSample {
    SensorSample::ImuGap { until }
}

/// The acceleration and the turn rate, or `None` if one of the numbers is missing.
fn numbers(sample: &[u8; LENGTH]) -> Option<[i16; 6]> {
    let [_, numbers @ .., _, _, _] = sample;
    let (pairs, _) = numbers.as_chunks::<2>();
    let mut found = [0; 6];
    for (number, pair) in found.iter_mut().zip(pairs) {
        *number = i16::from_be_bytes(*pair);
    }
    (!found.contains(&NO_NUMBER)).then_some(found)
}

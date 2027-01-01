//! The devices of a recording, and what they measure.

use std::path::PathBuf;

use brant_drivers::icm42688::{Direction, Icm42688, SampleRate, mounting};
use brant_drivers::u_blox::{Config, Port, UBlox};
use brant_drivers::{LinkState, serial::SerialLine};
use embedded_hal::delay::DelayNs;
use embedded_hal::spi::SpiDevice;
use num_traits::ToPrimitive;
use strapdown::{Micros, SensorEvent};

use super::RecordError;
use super::mocap::Mocap;
use crate::config::{ImuChipConfig, MocapConfig, ReceiverConfig, SensorAxis};

/// How long to wait before a silent chip is set up again. That takes 55 ms, which the receiver can wait for.
const RETRY: Micros = Micros(1_000_000);

/// The bytes to and from a receiver.
pub(super) trait Line {
    /// The next bytes. It waits for some milliseconds at most.
    fn read<'a>(&mut self, buffer: &'a mut [u8]) -> &'a [u8];
    fn write(&mut self, bytes: &[u8]);
    /// Why nothing can be read.
    fn problem(&self) -> Option<&str>;
}

impl Line for SerialLine {
    fn read<'a>(&mut self, buffer: &'a mut [u8]) -> &'a [u8] {
        Self::read(self, buffer)
    }

    fn write(&mut self, bytes: &[u8]) {
        Self::write(self, bytes);
    }

    fn problem(&self) -> Option<&str> {
        Self::problem(self)
    }
}

/// The bus of an IMU chip, and a clock to wait with.
pub(super) trait Sensor: SpiDevice + DelayNs + Clone {}

impl<S: SpiDevice + DelayNs + Clone> Sensor for S {}

/// How long to wait for more samples of the chip if there is no receiver to wait for. It keeps those of at least 30 ms.
const PAUSE_MS: u32 = 5;

/// A GNSS receiver and the line to it.
pub(super) struct Receiver<L> {
    line: L,
    driver: UBlox,
}

impl<L: Line> Receiver<L> {
    pub(super) fn new(line: L, config: &ReceiverConfig) -> Result<Self, RecordError> {
        let driver = UBlox::new(receiver_config(config)?);
        Ok(Self { line, driver })
    }

    /// Waits for some milliseconds at most.
    fn read(&mut self, now: &impl Fn() -> Micros) -> Vec<SensorEvent> {
        let time = now();
        if self.driver.needs_set_up(time) {
            let mut settings = Vec::new();
            self.driver.set_up(time, &mut settings);
            self.line.write(&settings);
        }
        let mut buffer = [0; 256];
        let bytes = self.line.read(&mut buffer);
        let time = now();
        let driver = &mut self.driver;
        let events = bytes.iter().filter_map(|byte| driver.receive(*byte, time)?.event());
        events.collect()
    }

    fn problem(&self, now: Micros) -> Option<String> {
        let problem = self.line.problem().map(ToOwned::to_owned);
        problem.or_else(|| described(self.driver.state(now)).map(ToOwned::to_owned))
    }
}

/// The IMU, and the optional receiver and motion-capture connection.
pub(super) struct Devices<L, S> {
    receiver: Option<Receiver<L>>,
    /// Where the chip is, for messages.
    bus: PathBuf,
    /// The clock of the chip's bus.
    delay: S,
    imu: Icm42688<S>,
    /// What the bus or the chip said last, if it didn't work.
    imu_problem: Option<String>,
    set_up_at: Micros,
    mocap: Option<Mocap>,
}

impl<L: Line, S: Sensor> Devices<L, S> {
    pub(super) fn new(receiver: Option<Receiver<L>>, spi: S, imu: &ImuChipConfig) -> Result<Self, RecordError> {
        let axes = mounting(direction(imu.x_axis), direction(imu.y_axis)).ok_or_else(|| RecordError::Setting {
            section: "[imu]",
            problem: "x_axis and y_axis: they can't point along the same line".to_owned(),
        })?;
        Ok(Self {
            receiver,
            bus: imu.bus.clone(),
            delay: spi.clone(),
            imu: Icm42688::new(spi, axes, sample_rate(imu.rate_hz)?),
            imu_problem: None,
            set_up_at: Micros(0),
            mocap: None,
        })
    }

    /// Starts the IMU. The receiver is told what to send with the first [`read`](Self::read).
    pub(super) fn set_up(&mut self, now: Micros) -> Result<(), RecordError> {
        self.set_up_at = now;
        self.imu.set_up(&mut self.delay).map_err(|error| RecordError::Imu {
            bus: self.bus.clone(),
            problem: error.to_string(),
        })
    }

    /// Opens the motion-capture socket. The server needn't be running yet.
    pub(super) fn open_mocap(&mut self, config: Option<&MocapConfig>) -> Result<(), RecordError> {
        self.mocap = config.map(Mocap::open).transpose()?;
        Ok(())
    }

    /// Waits for what comes next, and gives all of it. The measurements of each device are in the order of their times.
    pub(super) fn read(&mut self, now: &impl Fn() -> Micros) -> Vec<SensorEvent> {
        let mut events = if let Some(receiver) = &mut self.receiver {
            receiver.read(now)
        } else {
            self.delay.delay_ms(PAUSE_MS);
            Vec::new()
        };
        events.extend(self.read_imu(now()));
        if let Some(mocap) = &mut self.mocap {
            mocap.read(now, &mut events);
        }
        events
    }

    fn read_imu(&mut self, now: Micros) -> Vec<SensorEvent> {
        let is_silent = matches!(
            self.imu.state(now),
            LinkState::Silent { .. } | LinkState::Garbled { .. }
        );
        if is_silent && now.since(self.set_up_at).is_some_and(|passed| passed > RETRY) {
            self.set_up_at = now;
            if let Err(error) = self.imu.set_up(&mut self.delay) {
                self.imu_problem = Some(error.to_string());
            }
            return Vec::new();
        }
        match self.imu.read(now) {
            Ok(reading) => {
                let events: Vec<_> = reading.events().collect();
                if !events.is_empty() {
                    self.imu_problem = None;
                }
                events
            }
            Err(error) => {
                self.imu_problem = Some(error.to_string());
                Vec::new()
            }
        }
    }

    /// What is wrong with the receiver, if there is one and something is wrong.
    pub(super) fn receiver_problem(&self, now: Micros) -> Option<String> {
        self.receiver.as_ref()?.problem(now)
    }

    /// What is wrong with motion capture, if configured and something is wrong.
    pub(super) fn mocap_problem(&self, now: Micros) -> Option<String> {
        self.mocap.as_ref()?.problem(now)
    }

    /// What is wrong with the IMU, if anything is.
    pub(super) fn imu_problem(&self, now: Micros) -> Option<String> {
        let state = self.imu.state(now);
        // It was only just set up, and its first samples are on the way.
        let is_starting = now.since(self.set_up_at).is_some_and(|passed| passed < RETRY);
        if state == LinkState::Waiting && is_starting {
            return self.imu_problem.clone();
        }
        let problem = described(state)?;
        Some(self.imu_problem.clone().unwrap_or_else(|| problem.to_owned()))
    }
}

pub(super) const fn described(state: LinkState) -> Option<&'static str> {
    match state {
        LinkState::Working => None,
        LinkState::Waiting => Some("nothing has come from it yet"),
        LinkState::Silent { .. } => Some("nothing comes from it any more"),
        LinkState::Garbled { .. } => Some("what comes from it makes no sense"),
    }
}

/// Opens the devices that `config` names. The receiver needn't be there yet.
#[cfg(target_os = "linux")]
pub(super) fn open(config: &crate::config::RecordConfig) -> Result<Devices<SerialLine, linux::SpiBus>, RecordError> {
    let receiver = config.gnss.as_ref().map(|gnss| {
        // A USB port takes any rate.
        let line = SerialLine::new(&gnss.port, gnss.baud_rate.unwrap_or(115_200));
        Receiver::new(line, gnss)
    });
    let bus = linux::SpiBus::open(&config.imu.bus, config.imu.bus_speed_hz).map_err(|problem| RecordError::Imu {
        bus: config.imu.bus.clone(),
        problem,
    })?;
    Devices::new(receiver.transpose()?, bus, &config.imu)
}

#[cfg(target_os = "linux")]
mod linux {
    use std::path::Path;
    use std::sync::{Arc, Mutex, PoisonError};

    use embedded_hal::delay::DelayNs;
    use embedded_hal::spi::{ErrorType, Operation, SpiDevice};
    use linux_embedded_hal::spidev::{SpiModeFlags, SpidevOptions};
    use linux_embedded_hal::{Delay, SPIError, SpidevDevice};

    /// A bus of Linux, which also waits.
    #[derive(Clone)]
    pub(in crate::record) struct SpiBus(Arc<Mutex<SpidevDevice>>);

    impl SpiBus {
        pub(super) fn open(path: &Path, speed: u32) -> Result<Self, String> {
            let mut device = SpidevDevice::open(path).map_err(|error| error.to_string())?;
            let options = SpidevOptions::new()
                .bits_per_word(8)
                .max_speed_hz(speed)
                .mode(SpiModeFlags::SPI_MODE_0)
                .build();
            device.configure(&options).map_err(|error| error.to_string())?;
            Ok(Self(Arc::new(Mutex::new(device))))
        }
    }

    impl ErrorType for SpiBus {
        type Error = SPIError;
    }

    impl SpiDevice for SpiBus {
        fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), SPIError> {
            self.0
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .transaction(operations)
        }
    }

    impl DelayNs for SpiBus {
        fn delay_ns(&mut self, nanoseconds: u32) {
            Delay.delay_ns(nanoseconds);
        }
    }
}

const fn direction(axis: SensorAxis) -> Direction {
    match axis {
        SensorAxis::Forward => Direction::Forward,
        SensorAxis::Backward => Direction::Backward,
        SensorAxis::Right => Direction::Right,
        SensorAxis::Left => Direction::Left,
        SensorAxis::Down => Direction::Down,
        SensorAxis::Up => Direction::Up,
    }
}

fn sample_rate(hertz: u32) -> Result<SampleRate, RecordError> {
    match hertz {
        500 => Ok(SampleRate::Hz500),
        1_000 => Ok(SampleRate::Hz1000),
        2_000 => Ok(SampleRate::Hz2000),
        4_000 => Ok(SampleRate::Hz4000),
        _ => Err(RecordError::Setting {
            section: "[imu]",
            problem: "rate_hz: it has to be 500, 1000, 2000 or 4000".to_owned(),
        }),
    }
}

fn receiver_config(config: &ReceiverConfig) -> Result<Config, RecordError> {
    let refused = |problem: &str| RecordError::Setting {
        section: "[gnss]",
        problem: problem.to_owned(),
    };
    // As whole milliseconds, the way the receiver takes them.
    let micros = |seconds: f64| Some(Micros((seconds * 1e3).round().to_u64()?.checked_mul(1_000)?));
    let interval = micros(config.interval_s).filter(|interval| (25_000..=10_000_000).contains(&interval.0));
    let latency = micros(config.latency_s).filter(|latency| latency.0 <= 1_000_000);
    let port = match config.baud_rate {
        None => Port::Usb,
        Some(0) => return Err(refused("baud_rate: it has to be more than zero")),
        Some(baud_rate) => Port::Serial { baud_rate },
    };
    Ok(Config {
        port,
        interval: interval.ok_or_else(|| refused("interval_s: it has to be from 0.025 to 10 seconds"))?,
        latency: latency.ok_or_else(|| refused("latency_s: it has to be from 0 to 1 second"))?,
    })
}

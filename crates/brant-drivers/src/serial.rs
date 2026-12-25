//! Serial ports of a computer, such as USB adapters.

use std::io::ErrorKind;
use std::path::PathBuf;
use std::string::{String, ToString};
use std::thread;
use std::time::{Duration, Instant};

use serial2::SerialPort;
use strapdown::Micros;

/// The longest that a read waits.
const WAIT: Duration = Duration::from_millis(20);

/// How long to wait before a port is opened again.
const RETRY: Duration = Duration::from_millis(200);

/// The clock of the computer, which starts at zero. It never jumps.
///
/// Give the same one to every device of a robot, or their times don't fit together.
#[derive(Clone, Copy, Debug)]
pub struct Clock(Instant);

impl Clock {
    /// A clock that starts now.
    pub fn start() -> Self {
        Self(Instant::now())
    }

    /// The time since the start.
    pub fn now(&self) -> Micros {
        Micros(u64::try_from(self.0.elapsed().as_micros()).unwrap_or(u64::MAX))
    }
}

/// A serial port that is opened again if its cable was pulled.
///
/// On Linux, give it a path from `/dev/serial/by-id`: the number in `/dev/ttyUSB0` can change when the cable is plugged in again.
/// Your user has to be in the group that may open serial ports, which is often `dialout`.
#[derive(Debug)]
pub struct SerialLine {
    path: PathBuf,
    baud_rate: u32,
    port: Option<SerialPort>,
    last_try: Option<Instant>,
    problem: Option<String>,
}

impl SerialLine {
    /// The port at `path`. It is opened with the first read, so the device needn't be there yet.
    pub fn new(path: impl Into<PathBuf>, baud_rate: u32) -> Self {
        Self {
            path: path.into(),
            baud_rate,
            port: None,
            last_try: None,
            problem: None,
        }
    }

    /// The next bytes. It waits for at most 20 ms, and gives none if nothing came or the port isn't there.
    ///
    /// Take the time right after it: the bytes came just before.
    pub fn read<'a>(&mut self, buffer: &'a mut [u8]) -> &'a [u8] {
        self.open();
        // Reading into no place gives no bytes, and that looks as if the device had gone.
        if buffer.is_empty() {
            return &[];
        }
        let Some(port) = &self.port else {
            thread::sleep(WAIT);
            return &[];
        };
        match port.read(buffer) {
            Ok(length) if length > 0 => return buffer.get(..length).unwrap_or_default(),
            Ok(_) => self.close("the device has gone".to_string()),
            Err(error) if is_harmless(error.kind()) => {}
            Err(error) => self.close(error.to_string()),
        }
        &[]
    }

    /// Sends bytes to the device, such as settings. They are lost if the port isn't open, and [`problem`](Self::problem) says why.
    pub fn write(&mut self, bytes: &[u8]) {
        self.open();
        if let Some(port) = &self.port
            && let Err(error) = port.write_all(bytes)
        {
            self.close(error.to_string());
        }
    }

    /// Why the port can't be read at the moment, or `None` if it is open.
    pub fn problem(&self) -> Option<&str> {
        self.problem.as_deref()
    }

    /// Opens the port if it is closed and the last try is long enough ago.
    fn open(&mut self) {
        let is_too_early = self.last_try.is_some_and(|last_try| last_try.elapsed() < RETRY);
        if self.port.is_some() || is_too_early {
            return;
        }
        self.last_try = Some(Instant::now());
        let port = SerialPort::open(&self.path, self.baud_rate).and_then(|mut port| {
            port.set_read_timeout(WAIT)?;
            Ok(port)
        });
        match port {
            Ok(port) => {
                self.port = Some(port);
                self.problem = None;
            }
            Err(error) => self.problem = Some(error.to_string()),
        }
    }

    fn close(&mut self, problem: String) {
        self.port = None;
        self.problem = Some(problem);
    }
}

/// Whether the port is still there after such an error.
const fn is_harmless(error: ErrorKind) -> bool {
    matches!(
        error,
        ErrorKind::TimedOut | ErrorKind::WouldBlock | ErrorKind::Interrupted
    )
}

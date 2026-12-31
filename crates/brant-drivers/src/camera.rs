//! USB cameras on Linux, in shades of grey.
//!
//! A [`Camera`] always gives the newest picture. If your program is slow, it misses some, but none of those that it gets are old.
//!
//! Tags blur when the vehicle moves, so set a short [exposure](Config::exposure) and add light until the pictures are bright enough.
//!
//! It takes the brightness as the camera sends it, so it only knows formats without compression. Nearly every USB camera has one, but
//! often only up to 640 by 480 pixels at 30 pictures a second.

use std::io::{Error, ErrorKind, Result};
use std::path::{Path, PathBuf};
use std::string::{String, ToString};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};
use std::vec::Vec;
use std::{format, fs};

use linuxvideo::controls::Cid;
use linuxvideo::format::{PixFormat, PixelFormat};
use linuxvideo::stream::ReadStream;
use linuxvideo::{Device, Fract};
use rustix::event::{PollFd, PollFlags, Timespec, poll};
use strapdown::Micros;
use strapdown::uom::si::f64::Time;
use strapdown::uom::si::time::microsecond;

pub use crate::computer::Clock;

/// How long to wait before a camera is opened again.
const RETRY: Duration = Duration::from_millis(500);
/// A camera that sends nothing for so long is opened again. With a long exposure, the first picture takes a while.
const SILENCE: Duration = Duration::from_secs(3);
/// So often it is looked whether the camera is still wanted, in nanoseconds.
const LOOK: i64 = 100_000_000;
/// The exposure is told in these, in microseconds.
const EXPOSURE_STEP: f64 = 100.0;
/// What `EXPOSURE_AUTO` has to be, so that the exposure stays.
const MANUAL: i32 = 1;

/// What pictures to ask the camera for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Config {
    /// How many pixels are in a row. If the camera doesn't have this size, it gives the nearest that it has: see [`Shot::width`].
    pub width: u32,
    /// How many rows.
    pub height: u32,
    /// How many pictures in a second. The camera takes the nearest number that it has.
    pub rate: u32,
    /// For how long each picture is exposed. Then the camera doesn't change it when the light changes. `None` leaves it to the camera.
    pub exposure: Option<Time>,
    /// From the middle of the exposure until the whole picture is here. Most USB cameras take about the time between two pictures.
    pub latency: Micros,
}

impl Default for Config {
    /// 640 by 480 pixels, 30 times a second, which nearly every camera has. The camera chooses the exposure.
    fn default() -> Self {
        Self {
            width: 640,
            height: 480,
            rate: 30,
            exposure: None,
            latency: Micros(33_000),
        }
    }
}

/// A picture in shades of grey, from black, 0, to white, 255.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Shot {
    /// When it was taken: the middle of its exposure, as well as the [latency](Config::latency) is known.
    pub taken_at: Micros,
    /// Its pixels, row by row, from the upper left.
    pub pixels: Vec<u8>,
    /// How many pixels are in a row.
    pub width: usize,
    /// How many rows it has.
    pub height: usize,
}

/// A camera that is opened again if its cable was pulled.
///
/// A thread of its own takes the pictures, and keeps only the newest. It ends when the camera is dropped.
#[derive(Debug)]
pub struct Camera {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

/// What the thread and the program both see.
#[derive(Debug, Default)]
struct Shared {
    state: Mutex<State>,
    has_news: Condvar,
}

#[derive(Debug, Default)]
struct State {
    newest: Option<Shot>,
    problem: Option<String>,
    is_over: bool,
}

impl Shared {
    fn state(&self) -> MutexGuard<'_, State> {
        // Nothing panics while it has the lock, and a half-written state can't come of it.
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn is_over(&self) -> bool {
        self.state().is_over
    }

    fn put(&self, shot: Shot) {
        let mut state = self.state();
        state.newest = Some(shot);
        state.problem = None;
        drop(state);
        self.has_news.notify_all();
    }
}

impl Camera {
    /// The camera at `path`, such as `/dev/video0`. It needn't be there yet.
    ///
    /// Give it a path from `/dev/v4l/by-id`: the number in `/dev/video0` can change when the cable is plugged in again. Your user has
    /// to be in the group that may open cameras, which is often `video`. `clock` is that of all devices of the robot.
    pub fn new(path: impl Into<PathBuf>, config: Config, clock: Clock) -> Self {
        let shared = Arc::new(Shared::default());
        let (path, theirs) = (path.into(), Arc::clone(&shared));
        Self {
            shared,
            thread: Some(thread::spawn(move || keep_taking(&path, &config, &clock, &theirs))),
        }
    }

    /// The newest picture, if there is one that you haven't had yet. It doesn't wait.
    pub fn newest(&self) -> Option<Shot> {
        self.shared.state().newest.take()
    }

    /// The next picture that you haven't had yet. It waits for it for at most so long.
    pub fn next_within(&self, longest: Duration) -> Option<Shot> {
        let news = &self.shared.has_news;
        let waited = news.wait_timeout_while(self.shared.state(), longest, |state| state.newest.is_none());
        waited.unwrap_or_else(PoisonError::into_inner).0.newest.take()
    }

    /// Why the camera gives no pictures at the moment. `None` once one has come.
    pub fn problem(&self) -> Option<String> {
        self.shared.state().problem.clone()
    }
}

impl Drop for Camera {
    fn drop(&mut self) {
        self.shared.state().is_over = true;
        self.shared.has_news.notify_all();
        if let Some(thread) = self.thread.take() {
            // It can only fail if the thread panicked, and then there is nothing left to end.
            let _ = thread.join();
        }
    }
}

/// Takes pictures until nobody wants them any more, and opens the camera again after each problem.
fn keep_taking(path: &Path, config: &Config, clock: &Clock, shared: &Shared) {
    while !shared.is_over() {
        if let Err(problem) = take(path, config, clock, shared) {
            let mut state = shared.state();
            state.problem = Some(problem.to_string());
            // It would be woken early if the camera was dropped.
            let is_wanted = |state: &mut State| !state.is_over;
            drop(shared.has_news.wait_timeout_while(state, RETRY, is_wanted));
        }
    }
}

/// Opens the camera, and takes pictures until something goes wrong or nobody wants them any more.
fn take(path: &Path, config: &Config, clock: &Clock, shared: &Shared) -> Result<()> {
    let (mut stream, layout) = open(path, config)?;
    let mut last = Instant::now();
    while !shared.is_over() {
        if last.elapsed() > SILENCE {
            return Err(Error::new(ErrorKind::TimedOut, "the camera sends no pictures"));
        }
        if !is_ready(&stream)? {
            continue;
        }
        let arrived_at = clock.now();
        // The camera says so if it knows that a picture is broken.
        let pixels = stream.dequeue(|seen| Ok((!seen.is_error()).then(|| layout.grey(&seen)).flatten()))?;
        let Some(pixels) = pixels else { continue };
        last = Instant::now();
        shared.put(Shot {
            taken_at: Micros(arrived_at.0.saturating_sub(config.latency.0)),
            pixels,
            width: layout.width,
            height: layout.height,
        });
    }
    Ok(())
}

/// Waits a moment for the next picture.
fn is_ready(stream: &ReadStream) -> Result<bool> {
    let mut wanted = [PollFd::new(stream, PollFlags::IN)];
    let longest = Timespec {
        tv_sec: 0,
        tv_nsec: LOOK,
    };
    match poll(&mut wanted, Some(&longest)) {
        // If the camera has gone, taking the picture says so.
        Ok(count) => Ok(count > 0),
        Err(rustix::io::Errno::INTR) => Ok(false),
        Err(error) => Err(error.into()),
    }
}

fn open(path: &Path, config: &Config) -> Result<(ReadStream, Layout)> {
    // Opening a file that is no device would only say that something isn't supported.
    fs::metadata(path)?;
    let mut device = Device::open(path)?;
    if let Some(exposure) = config.exposure {
        fix_exposure(&mut device, exposure)?;
    }
    let wanted = PixFormat::new(config.width, config.height, PixelFormat::YUYV);
    let capture = device.video_capture(wanted)?;
    let layout = Layout::of(capture.format())?;
    // Not every camera lets one choose. Then it keeps its own.
    let _ = capture.set_frame_interval(Fract::new(1, config.rate.max(1)));
    Ok((capture.into_stream()?, layout))
}

fn fix_exposure(device: &mut Device, exposure: Time) -> Result<()> {
    let steps = exposure_steps(exposure)?;
    let refused = |error| Error::other(format!("the camera doesn't let its exposure be fixed: {error}"));
    device.write_control_raw(Cid::EXPOSURE_AUTO, MANUAL).map_err(refused)?;
    device
        .write_control_raw(Cid::EXPOSURE_ABSOLUTE, steps)
        .map_err(refused)?;
    // Otherwise some cameras send fewer pictures in the dark. Those that don't have it needn't be told.
    let _ = device.write_control_raw(Cid::EXPOSURE_AUTO_PRIORITY, 0);
    Ok(())
}

/// The exposure as cameras are told it.
fn exposure_steps(exposure: Time) -> Result<i32> {
    use num_traits::ToPrimitive;
    let steps = libm::round(exposure.get::<microsecond>() / EXPOSURE_STEP).to_i32();
    steps
        .filter(|steps| *steps > 0)
        .ok_or_else(|| Error::new(ErrorKind::InvalidInput, "exposure: it has to be at least 0.1 ms"))
}

/// Where the brightness of each pixel is in what the camera sends.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Layout {
    width: usize,
    height: usize,
    /// From one row to the next, in bytes.
    row: usize,
    /// From one pixel to the next, and before the first.
    step: usize,
    before: usize,
}

impl Layout {
    fn of(format: &PixFormat) -> Result<Self> {
        let kind = format.pixel_format();
        let name = kind.to_string();
        let (step, before) = match name.trim() {
            "YUYV" | "YVYU" => (2, 0),
            "UYVY" | "VYUY" => (2, 1),
            "GREY" | "NV12" | "NV21" | "YU12" | "YV12" => (1, 0),
            _ => {
                let problem = format!(
                    "the camera sends its pictures as {name} at this size, which isn't known here. Try another size, such as 640 by 480"
                );
                return Err(Error::new(ErrorKind::Unsupported, problem));
            }
        };
        let whole = |number: u32| usize::try_from(number).map_err(Error::other);
        let width = whole(format.width())?;
        Ok(Self {
            width,
            height: whole(format.height())?,
            row: whole(format.bytes_per_line())?.max(width.saturating_mul(step)),
            step,
            before,
        })
    }

    /// The brightness of all pixels. `None` if the picture isn't whole.
    fn grey(&self, bytes: &[u8]) -> Option<Vec<u8>> {
        let count = self.width.checked_mul(self.height)?;
        let mut pixels = Vec::with_capacity(count);
        for row in bytes.chunks(self.row.max(1)).take(self.height) {
            let row = row.iter().skip(self.before).step_by(self.step.max(1));
            pixels.extend(row.take(self.width));
        }
        (pixels.len() == count && count > 0).then_some(pixels)
    }
}

#[cfg(test)]
mod tests {
    use super::{Camera, Clock, Config, Layout, Shared, Shot, exposure_steps};
    use std::time::Duration;
    use std::vec;
    use std::vec::Vec;
    use strapdown::Micros;
    use strapdown::uom::si::f64::Time;
    use strapdown::uom::si::time::millisecond;

    fn shot(time: u64) -> Shot {
        Shot {
            taken_at: Micros(time),
            pixels: vec![0],
            width: 1,
            height: 1,
        }
    }

    #[test]
    fn only_the_brightness_is_taken_and_rows_may_be_longer() {
        let mut layout = Layout {
            width: 2,
            height: 2,
            row: 6,
            step: 2,
            before: 0,
        };
        // Two pixels with their colours and two bytes that nobody uses, twice.
        let bytes = [1, 90, 2, 91, 99, 99, 3, 92, 4, 93, 99, 99];
        assert_eq!(layout.grey(&bytes), Some(vec![1, 2, 3, 4]));
        layout.before = 1;
        assert_eq!(layout.grey(&bytes), Some(vec![90, 91, 92, 93]));
        assert_eq!(layout.grey(&bytes[..9]), None, "a picture that broke off");
        assert_eq!(layout.grey(&[]), None);
    }

    #[test]
    fn a_slow_program_gets_the_newest_picture_and_each_only_once() {
        let camera = Camera {
            shared: Shared::default().into(),
            thread: None,
        };
        assert_eq!(camera.newest(), None);
        (1..=5).for_each(|time| camera.shared.put(shot(time)));
        assert_eq!(camera.newest(), Some(shot(5)));
        assert_eq!(camera.next_within(Duration::from_millis(1)), None);
    }

    #[test]
    fn a_program_that_waits_is_woken_by_a_picture() {
        let camera = Camera {
            shared: Shared::default().into(),
            thread: None,
        };
        let found = std::thread::scope(|scope| {
            let waiting = scope.spawn(|| camera.next_within(Duration::from_secs(20)));
            camera.shared.put(shot(1));
            waiting.join().unwrap()
        });
        assert_eq!(found, Some(shot(1)));
    }

    #[test]
    fn a_camera_that_is_not_there_says_so_and_ends() {
        let camera = Camera::new("/dev/no-such-camera", Config::default(), Clock::start());
        assert_eq!(camera.next_within(Duration::from_millis(200)), None);
        let problem = camera.problem().unwrap();
        assert!(problem.contains("No such file"), "{problem}");
    }

    #[test]
    fn an_exposure_is_told_in_tenths_of_a_millisecond() {
        let steps: Vec<_> = [2.0, 0.26, 0.0, f64::NAN]
            .map(|time| exposure_steps(Time::new::<millisecond>(time)).ok())
            .into();
        assert_eq!(steps, [Some(20), Some(3), None, None]);
    }
}

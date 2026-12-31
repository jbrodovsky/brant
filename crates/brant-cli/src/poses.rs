//! Brings the poses of another program to a vehicle: lines of text go in, and MAVLink's `ODOMETRY` comes out.
//!
//! Visual and lidar odometry come as programs of their own, and hardly any speaks MAVLink. But nearly all can write their poses
//! down as lines of `time x y z qx qy qz qw`, the format of the TUM RGB-D benchmark. [`send`] reads such lines while they
//! are written, or from a file, and sends each pose to a vehicle that has `[mavlink.odometry]` in its config. That is also where
//! the vehicle's start and the place of the sensor are.
//!
//! The times can be those of any clock. The vehicle's is asked for with `TIMESYNC`.

mod line;
mod sender;
#[cfg(test)]
mod tests;

use std::fmt;
use std::io::{self, BufRead};
use std::net::SocketAddr;
use std::sync::mpsc::{Receiver, RecvTimeoutError, sync_channel};
use std::thread;
use std::time::Duration;

use line::Line;
use sender::Sender;

/// How the poses of a program get to a vehicle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PosesConfig {
    /// Where the vehicle listens: `listen` in its `[mavlink]`.
    pub vehicle: SocketAddr,
    /// Which way the axes of the program's frame point.
    pub axes: PoseAxes,
    /// The number of the source, by which the vehicle tells it from others and ranks it. It is a component id of MAVLink.
    pub source: u8,
    /// The system id of the vehicle.
    pub system_id: u8,
    /// How the times of the poses fit the present.
    pub timing: PoseTiming,
}

/// Which way the axes of the frame point in which a program has its poses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PoseAxes {
    /// The z axis points up, and the program counts from where it was started. Most do this.
    ZUp,
    /// The z axis points down, and the program counts from where it was started.
    ZDown,
    /// The x axis points north, y east and z down, from the origin of the vehicle's `[mavlink.odometry]`.
    NorthEastDown,
}

/// How the times of the poses fit the present.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PoseTiming {
    /// The poses come as they are worked out, at least this many seconds after the sensor has measured.
    Live {
        /// How long the quickest pose takes.
        delay_s: f64,
    },
    /// The poses are from a recording that begins now. Each is held back until it is its time.
    Recording,
}

/// What became of the lines.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PosesSummary {
    /// How many poses the vehicle was sent.
    pub sent: u64,
    /// How many came before the vehicle's clock was known, or no later than the pose before.
    pub left_out: u64,
    /// How many lines were no poses.
    pub unreadable: u64,
    /// How often the program has begun anew.
    pub resets: u64,
}

impl fmt::Display for PosesSummary {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Self {
            sent,
            left_out,
            unreadable,
            resets,
        } = self;
        writeln!(f, "poses sent: {sent}")?;
        writeln!(f, "poses left out: {left_out}")?;
        writeln!(f, "lines that are no poses: {unreadable}")?;
        writeln!(f, "times that the program began anew: {resets}")
    }
}

/// Why poses can't be sent.
#[derive(Debug, thiserror::Error)]
pub enum PosesError {
    /// The delay is negative or not finite.
    #[error("the delay has to be a number of seconds that isn't negative")]
    Delay,
    /// There is no socket to send from.
    #[error("no socket could be opened: {0}")]
    Socket(#[source] io::Error),
    /// The poses can't be read.
    #[error("the poses can't be read: {0}")]
    Read(#[source] io::Error),
    /// Nobody has told the vehicle's clock until the poses were over.
    #[error("no vehicle has answered at {0}: is it running, and is that the `listen` of its `[mavlink]`?")]
    NoVehicle(SocketAddr),
}

/// How long to wait for a line before the vehicle's clock is looked after.
const PATIENCE: Duration = Duration::from_millis(5);
/// How many lines can wait. A recording is read much faster than it is sent.
const MOST_LINES: usize = 1_000;

/// Sends the poses in `lines` to the vehicle until they end.
///
/// Each line is `time x y z qx qy qz qw`, with spaces or commas between: the time in seconds, the place in metres, and the turn from
/// the sensor's axes to those of the frame as a quaternion. Empty lines and those that begin with `#` are passed over. The line
/// `reset` says that the program has begun anew, and so does a time that is more than a second before the last one.
///
/// `tell` gets a line of text now and then, such as one that can't be read.
///
/// # Errors
///
/// Returns a [`PosesError`] if the settings can't be used, if the lines can't be read, or if no vehicle has answered.
pub fn send(
    config: &PosesConfig,
    lines: impl BufRead + Send + 'static,
    mut tell: impl FnMut(&str),
) -> Result<PosesSummary, PosesError> {
    let mut sender = Sender::open(config)?;
    let lines = read_beside(lines);
    let mut number: u64 = 0;
    loop {
        sender.look_after_clock();
        let line = match lines.recv_timeout(PATIENCE) {
            Ok(line) => line.map_err(PosesError::Read)?,
            Err(RecvTimeoutError::Timeout) => continue,
            Err(RecvTimeoutError::Disconnected) => break,
        };
        number = number.saturating_add(1);
        match line::read(&line) {
            Ok(None) => {}
            Ok(Some(Line::Reset)) => sender.begin_anew(),
            Ok(Some(Line::Pose(pose))) => sender.send(&pose, &mut tell)?,
            Err(problem) => {
                if sender.summary.unreadable == 0 {
                    tell(&format!(
                        "line {number} is no pose: {problem}. Further ones are only counted"
                    ));
                }
                sender.summary.unreadable = sender.summary.unreadable.saturating_add(1);
            }
        }
    }
    sender.finish()
}

/// Reads the lines in a thread of its own, because nobody knows when the next one comes. The thread ends with the lines, or
/// with the first one that nobody wants any more.
fn read_beside(lines: impl BufRead + Send + 'static) -> Receiver<io::Result<String>> {
    let (to, from) = sync_channel(MOST_LINES);
    thread::spawn(move || {
        for line in lines.lines() {
            let is_last = line.is_err();
            if to.send(line).is_err() || is_last {
                break;
            }
        }
    });
    from
}

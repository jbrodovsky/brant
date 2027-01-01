//! Turns a log of another autopilot into one that `strapdown replay` runs on.

use std::fmt;
use std::path::{Path, PathBuf};

use strapdown::{SensorEvent, SensorSample, SensorSource as _, StartState};
use strapdown_cli::import::{self, ImportError, ImportSummary};
use strapdown_cli::log::{LogItem, LogReader};
use strapdown_physics::VehicleId;

use crate::logs::ReadError;
use crate::logs::recording::{Converted, Recording, Unusable};

/// The longest delay of a receiver that is believed, in seconds.
const LONGEST_DELAY: f64 = 2.0;
/// Below this rate, an IMU's samples say too little of how the vehicle moved between them, in Hz.
const SLOW: f64 = 80.0;

/// Why a log can't be converted.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum ConvertError {
    /// The log could not be read.
    #[error(transparent)]
    Read(#[from] ReadError),
    /// The new log could not be written, or it would replace the old one.
    #[error(transparent)]
    Write(#[from] ImportError),
    /// The log is one of Brant or strapdown.
    #[error("{}: `strapdown replay` can read this log as it is", .0.display())]
    IsConverted(PathBuf),
    /// The log is one of Brant or strapdown whose vehicle was nowhere on the Earth.
    #[error(
        "{}: this log is in a local frame, nowhere on the Earth, and the filters of `strapdown replay` need a place on it",
        .0.display()
    )]
    LocalLog(PathBuf),
    /// The log lacks the data of the IMU.
    #[error("{}: the log has no data of the IMU, or not both its rates and its forces", .0.display())]
    NoImu(PathBuf),
    /// More than one in a hundred samples of the IMU isn't later than the one before it.
    #[error("{}: too many samples of the IMU are out of order", .0.display())]
    OutOfOrder(PathBuf),
    /// No filter could start anywhere.
    #[error(
        "{}: a filter can start nowhere: that takes a fix of GNSS with a velocity, and an attitude and data of the IMU at \
         the same time",
        .0.display()
    )]
    NoStart(PathBuf),
    /// A delay was given for a log of Brant or strapdown.
    #[error("{}: this log says when each fix was measured, so it takes no delay", .0.display())]
    KnowsDelay(PathBuf),
    /// The delay isn't from 0 to 2 s.
    #[error("the delay of GNSS is {0} s, but it has to be from 0 to {LONGEST_DELAY} s")]
    Delay(f64),
}

/// How many samples of a sensor were written.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SampleCount {
    /// How many there are.
    pub samples: usize,
    /// How many there usually are in a second, or 0 if there are fewer than two.
    pub rate: f64,
}

impl fmt::Display for SampleCount {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.samples {
            0 | 1 => write!(f, "{}", self.samples),
            samples => write!(f, "{samples} at {:.0} Hz", self.rate),
        }
    }
}

/// What a conversion wrote, and what a user should know of it. It prints as one line each.
#[derive(Clone, Debug, PartialEq)]
pub struct Conversion {
    /// How many of what were written and left out. A segment is a stretch on which a filter runs without a new start.
    pub summary: ImportSummary,
    /// How many samples of the IMU there usually are in a second.
    pub imu_rate: f64,
    /// How much there is of the barometer.
    pub barometer: SampleCount,
    /// How much there is of the magnetometer.
    pub magnetometer: SampleCount,
    /// How much there is of the airspeed sensor.
    pub airspeed: SampleCount,
    /// By how much the fixes were put back in time, in seconds.
    pub gnss_delay: f64,
    /// Where that delay is from: a parameter in the log, or `None` if the caller gave it or nobody knows it.
    pub delay_parameter: Option<String>,
    /// Whether the heights are above the ellipsoid. If not, they are above the sea, because the log has no others.
    pub has_ellipsoidal_heights: bool,
}

impl fmt::Display for Conversion {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let summary = &self.summary;
        writeln!(f, "segments: {}", summary.segments)?;
        writeln!(f, "IMU samples: {} at {:.0} Hz", summary.imu_samples, self.imu_rate)?;
        writeln!(f, "gaps: {}", summary.gaps)?;
        writeln!(f, "GNSS fixes: {}", summary.fixes)?;
        writeln!(f, "dropped fixes: {}", summary.dropped_fixes)?;
        writeln!(f, "barometer samples: {}", self.barometer)?;
        writeln!(f, "magnetometer samples: {}", self.magnetometer)?;
        writeln!(f, "airspeed samples: {}", self.airspeed)?;
        writeln!(f, "skipped samples: {}", summary.skipped_samples)?;
        let source = self.delay_parameter.as_deref().unwrap_or("not from the log");
        writeln!(f, "GNSS delay: {:.0} ms ({source})", self.gnss_delay * 1e3)?;
        let heights = if self.has_ellipsoidal_heights {
            "the ellipsoid"
        } else {
            "the sea"
        };
        writeln!(f, "heights: above {heights}")?;
        if self.imu_rate < SLOW {
            writeln!(
                f,
                "\nThe IMU was logged at only {:.0} Hz, so a replay says little on how good a filter is.",
                self.imu_rate
            )?;
        }
        Ok(())
    }
}

/// Writes what the sensors measured in the `log` of PX4 or ArduPilot to `output`, in the format of `strapdown replay`,
/// and replaces any file there. The new log appears only once it is complete.
///
/// - It has the data of the IMU, the fixes of the first GNSS receiver, and what a barometer, a magnetometer and an airspeed
///   sensor measured.
/// - A filter starts 2 s before the first take-off, or at the first fix if nothing says when the vehicle flew. The
///   attitude is that of the autopilot's own estimator at that time, and the position and velocity are from the fix.
/// - A hole in the data of the IMU of up to 1 s is a gap. After a longer one, a filter starts anew.
/// - A fix is put at the time at which it was measured: `gnss_delay` seconds before the autopilot got it. If that is
///   `None`, the delay is the one that the autopilot was told, or 0 if the log doesn't say.
///
/// # Errors
///
/// Returns a [`ConvertError`] if the log can't be read or lacks what a filter needs, or if the new one can't be written.
///
/// # Examples
///
/// ```no_run
/// use std::path::Path;
///
/// let conversion = brant::logs::convert(Path::new("flight.ulg"), Path::new("flight.mcap"), None)?;
/// print!("{conversion}");
/// # Ok::<(), brant::logs::ConvertError>(())
/// ```
pub fn convert(log: &Path, output: &Path, gnss_delay: Option<f64>) -> Result<Conversion, ConvertError> {
    check(gnss_delay)?;
    let Some(recording) = crate::logs::read_recording(log)? else {
        let is_local = LogReader::open(log).map_err(ReadError::from)?.is_local();
        let why = if is_local {
            ConvertError::LocalLog
        } else {
            ConvertError::IsConverted
        };
        return Err(why(log.to_owned()));
    };
    let (converted, set) = converted(log, &recording, gnss_delay)?;
    let summary = import::to_file(log, output, |writer| {
        for item in &converted.items {
            writer.write(VehicleId(0), item)?;
        }
        Ok(converted.summary)
    })?;
    Ok(Conversion {
        summary,
        imu_rate: converted.imu_rate,
        barometer: converted.count(|sample| matches!(sample, SensorSample::Baro(_))),
        magnetometer: converted.count(|sample| matches!(sample, SensorSample::Mag(_))),
        airspeed: converted.count(|sample| matches!(sample, SensorSample::Airspeed(_))),
        gnss_delay: set.delay,
        delay_parameter: set.parameter,
        has_ellipsoidal_heights: converted.has_ellipsoidal_heights,
    })
}

/// A stretch of a log on which a filter runs without a new start.
#[derive(Clone, Debug, PartialEq)]
pub struct Run {
    /// Whether its positions are north, east and down of the origin of a local frame. If not, they are on the Earth.
    pub is_local: bool,
    /// Where a filter starts.
    pub start: StartState,
    /// What the sensors measured from there on.
    pub events: Vec<SensorEvent>,
}

/// Reads what a filter needs of the `log`, without writing it to a file. A log of PX4 or ArduPilot gives the same as with
/// [`convert`]. One of Brant or strapdown has it as it is.
///
/// Such a log may be nowhere on the Earth, and then [`Run::is_local`] says so.
///
/// # Errors
///
/// Returns a [`ConvertError`] if the log can't be read or lacks what a filter needs, or if a `gnss_delay` is given for a log
/// of Brant or strapdown.
pub fn read_runs(log: &Path, gnss_delay: Option<f64>) -> Result<Vec<Run>, ConvertError> {
    check(gnss_delay)?;
    let mut runs = Vec::new();
    if let Some(recording) = crate::logs::read_recording(log)? {
        for item in converted(log, &recording, gnss_delay)?.0.items {
            add(&mut runs, false, item);
        }
    } else if gnss_delay.is_some() {
        return Err(ConvertError::KnowsDelay(log.to_owned()));
    } else {
        let mut reader = LogReader::open(log).map_err(ReadError::from)?;
        let is_local = reader.is_local();
        while let Some((start, mut events)) = reader.next_segment().map_err(ReadError::from)? {
            add(&mut runs, is_local, LogItem::Start(start));
            while let Some(event) = events.next().map_err(ReadError::from)? {
                add(&mut runs, is_local, LogItem::Event(event));
            }
        }
    }
    if runs.is_empty() {
        return Err(ConvertError::NoStart(log.to_owned()));
    }
    Ok(runs)
}

fn add(runs: &mut Vec<Run>, is_local: bool, item: LogItem) {
    match (item, runs.last_mut()) {
        (LogItem::Start(start), _) => runs.push(Run {
            is_local,
            start,
            events: Vec::new(),
        }),
        (LogItem::Event(event), Some(run)) => run.events.push(event),
        _ => {}
    }
}

/// The delay of the receiver, in seconds, and the parameter that it is from.
struct Delay {
    delay: f64,
    parameter: Option<String>,
}

fn check(gnss_delay: Option<f64>) -> Result<(), ConvertError> {
    if let Some(delay) = gnss_delay.filter(|delay| !(0.0..=LONGEST_DELAY).contains(delay)) {
        return Err(ConvertError::Delay(delay));
    }
    Ok(())
}

/// What a filter needs of the `recording` in `log`, and the delay that its fixes were put back by.
fn converted(log: &Path, recording: &Recording, gnss_delay: Option<f64>) -> Result<(Converted, Delay), ConvertError> {
    let set = recording
        .flight
        .gnss_delay
        .as_ref()
        .filter(|set| gnss_delay.is_none() && (0.0..=LONGEST_DELAY).contains(&set.delay));
    let delay = gnss_delay.or_else(|| set.map(|set| set.delay)).unwrap_or(0.0);
    let converted = recording.convert(delay).map_err(|why| {
        let log = log.to_owned();
        match why {
            Unusable::NoImu => ConvertError::NoImu(log),
            Unusable::OutOfOrder => ConvertError::OutOfOrder(log),
            Unusable::NoStart => ConvertError::NoStart(log),
        }
    })?;
    let parameter = set.map(|set| set.parameter.clone());
    Ok((converted, Delay { delay, parameter }))
}

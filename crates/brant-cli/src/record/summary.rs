//! What a recording has.

use std::fmt;
use std::path::PathBuf;

use strapdown::{Micros, SensorEvent, SensorSample};

/// What is in the log of a recording.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RecordSummary {
    /// The log.
    pub path: PathBuf,
    /// How often an estimator started. With zero, a replay finds nothing in the log.
    pub runs: u32,
    /// How long they ran, together.
    pub recorded: Micros,
    /// The samples of the IMU.
    pub imu_samples: u64,
    /// The holes in the data of the IMU.
    pub imu_gaps: u64,
    /// The fixes of the GNSS receiver.
    pub gnss_fixes: u64,
    /// The measurements while no estimator was running. [`read_events`](brant::logs::read_events) gives them. If there are none and
    /// no estimator started, there is no log.
    pub raw_measurements: u64,
    /// The measurements that the estimator didn't use. Each fix is two of them, a position and a velocity.
    pub unused_measurements: u64,
}

impl RecordSummary {
    /// Counts an event that went into the log.
    pub(super) const fn count(&mut self, event: &SensorEvent) {
        match &event.sample {
            SensorSample::Imu(increment) => {
                self.imu_samples = self.imu_samples.saturating_add(1);
                self.recorded.0 = self.recorded.0.saturating_add(increment.interval.0);
            }
            SensorSample::ImuGap { .. } => self.imu_gaps = self.imu_gaps.saturating_add(1),
            SensorSample::Gnss(_) => self.gnss_fixes = self.gnss_fixes.saturating_add(1),
            _ => {}
        }
    }
}

impl fmt::Display for RecordSummary {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.runs == 0 && self.raw_measurements == 0 {
            return write!(f, "nothing was recorded: no sensor measured anything");
        }
        writeln!(f, "log: {}", self.path.display())?;
        if self.runs == 0 {
            writeln!(f, "The estimator never started, so there is nothing to replay.")?;
            return write!(f, "raw measurements: {}", self.raw_measurements);
        }
        writeln!(f, "runs: {}", self.runs)?;
        writeln!(f, "recorded: {:.1} s", self.recorded.as_seconds())?;
        writeln!(f, "IMU samples: {}", self.imu_samples)?;
        writeln!(f, "gaps: {}", self.imu_gaps)?;
        writeln!(f, "GNSS fixes: {}", self.gnss_fixes)?;
        writeln!(f, "raw measurements without the estimator: {}", self.raw_measurements)?;
        write!(f, "unused measurements: {}", self.unused_measurements)
    }
}

//! How often and how late each sensor of a vehicle measures, and what its filter does with that.
//!
//! The rates and the delays are part of choosing a sensor: a filter with a fix every second that is 120 ms old does another job than
//! one with ten new fixes in that time. [`read`] lets the vehicle of a config stand for [`DURATION`], with its simulated sensors and
//! its filter, and counts. So nothing here is a second set of rules, and what a flight would refuse is refused.

use std::fmt;
use std::path::Path;
use std::time::{Duration, Instant};

use serde::Serialize;
use strapdown::{MeasurementKind, MeasurementReport, Micros, Observer, Outcome, SensorEvent, SensorSample};
use strapdown_cli::states::GivenBy;
use strapdown_cli::table::table;

use crate::config::{ConfigError, DriveFile, FlightConfig, SailConfig, looks_like_drive, looks_like_sail, table_of};
use crate::drive::DriveError;
use crate::extension::Extension;
use crate::fly::FlightError;
use crate::{drive, fly};

/// How long the vehicle stands: 10 s.
pub const DURATION: Micros = Micros(10_000_000);

/// Why the timing of a config can't be told.
#[derive(Debug, thiserror::Error)]
pub enum TimingError {
    /// The file can't be read, or isn't a config.
    #[error(transparent)]
    Config(#[from] ConfigError),
    /// A flight or a trip would refuse this.
    #[error(transparent)]
    Flight(#[from] FlightError),
    /// A drive would refuse this.
    #[error(transparent)]
    Drive(#[from] DriveError),
}

/// When everything on board of a vehicle happens.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Timing {
    /// How long the vehicle stood for this, in seconds.
    pub duration_s: f64,
    /// How long this computer needed for the estimator meanwhile, in seconds, with a filter for each IMU. It is another number
    /// each time, and on each computer. Compare it with that of another config that was measured there, too.
    pub estimator_took_s: f64,
    /// What the autopilot repeats.
    pub loops: Vec<LoopTiming>,
    /// The sensors: the IMUs, and then the others in the order in which they first measured something.
    pub sensors: Vec<SensorTiming>,
    /// What reached the filter of the first IMU, or the only one.
    pub measurements: Vec<MeasurementTiming>,
}

/// Something that the autopilot repeats.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct LoopTiming {
    /// What it is: the control of the attitude, the guidance or the filter.
    pub name: &'static str,
    /// The time from one to the next, in seconds.
    pub interval_s: f64,
}

impl LoopTiming {
    pub(crate) const fn new(name: &'static str, interval: Micros) -> Self {
        Self {
            name,
            interval_s: interval.as_seconds(),
        }
    }
}

/// When a sensor measures.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct SensorTiming {
    /// Which kind of sensor it is, such as `GNSS receiver`.
    pub sensor: &'static str,
    /// The section of a config that describes such a sensor, such as `sensors.gnss`.
    pub section: &'static str,
    /// Which one of this kind, from 0 as in the config.
    pub number: usize,
    /// The time from one measurement to the next, in seconds. `None` if there were fewer than two.
    pub interval_s: Option<f64>,
    /// How long after it was made a measurement can be used, in seconds.
    pub delay_s: f64,
}

/// How often the filter gets one kind of measurement.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct MeasurementTiming {
    /// Its name in the reports of a log, as in [`states`](crate::states).
    pub name: &'static str,
    /// What gives it.
    pub given_by: GivenBy,
    /// How many come in a second.
    pub per_second: f64,
    /// How many of those the filter never looks at. Most often, that is because they are too late for it.
    pub left_out_per_second: f64,
}

/// The timing of the vehicle in the config at `path`: a flight, a drive or a trip. The table of the
/// `extension` is passed over, and its blocks can be in the filter.
///
/// # Errors
///
/// Returns a [`TimingError`] if the file can't be read, isn't such a config, or has a setting of its sensors, its start or its
/// estimator that can't be used. A vehicle that isn't simulated has no timing before its log.
pub fn read(path: &Path, extension: Option<&dyn Extension>) -> Result<Timing, TimingError> {
    let file = table_of(path)?;
    if looks_like_sail(&file) {
        let config = match extension {
            Some(extension) => SailConfig::read_extended(path, None, extension)?.config,
            None => SailConfig::read(path)?,
        };
        return Ok(fly::timing::of_a_trip(&config)?);
    }
    if looks_like_drive(&file) {
        let config = match extension {
            Some(extension) => DriveFile::read_extended(path, None, extension)?.config,
            None => DriveFile::read(path)?,
        };
        return Ok(drive::timing::of_a_drive(&config)?);
    }
    let config = match extension {
        Some(extension) => FlightConfig::read_extended(path, None, extension)?.config,
        None => FlightConfig::read(path)?,
    };
    Ok(fly::timing::of_a_flight(&config)?)
}

/// A kind of sensor: what people call it, and its section in a config.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct SensorKind(&'static str, &'static str);

impl SensorKind {
    pub(crate) const LIDAR: Self = Self("lidar", "sensors.lidar");
    pub(crate) const CAMERA: Self = Self("camera", "sensors.camera");
    const IMU: Self = Self("IMU", "sensors.imu");
    const GNSS: Self = Self("GNSS receiver", "sensors.gnss");
    const BARO: Self = Self("barometer", "sensors.baro");
    const MAG: Self = Self("magnetometer", "sensors.mag");
    const AIRSPEED: Self = Self("airspeed sensor", "sensors.airspeed");
    const RANGE: Self = Self("range finder", "sensors.range");
    const ODOMETRY: Self = Self("odometry", "sensors.odometry");
    const POSE: Self = Self("pose", "navigation.pose");
}

/// Counts what the sensors measure and what the filter reports.
#[derive(Debug, Default)]
pub(crate) struct Tally {
    sensors: Vec<((SensorKind, usize), Times)>,
    measurements: Vec<(Observer, Times)>,
    /// How long the estimator took.
    estimating: Duration,
}

/// When something was measured.
#[derive(Clone, Copy, Debug)]
struct Times {
    first: Micros,
    last: Micros,
    count: u32,
    /// How many of them the filter never looked at.
    left_out: u32,
    /// How long all of them together took until they could be used.
    delays_s: f64,
}

impl Times {
    const fn from(first: Micros) -> Self {
        Self {
            first,
            last: first,
            count: 0,
            left_out: 0,
            delays_s: 0.0,
        }
    }

    const fn add(&mut self, measured_at: Micros) {
        self.last = measured_at;
        self.count = self.count.saturating_add(1);
    }

    fn interval_s(&self) -> Option<f64> {
        let gaps = self.count.checked_sub(1).filter(|gaps| *gaps > 0)?;
        Some(self.last.since(self.first)?.as_seconds() / f64::from(gaps))
    }

    /// How many there are in a second. One alone counts for the whole time.
    fn per_second(&self) -> f64 {
        self.interval_s().map_or_else(
            || f64::from(self.count) / DURATION.as_seconds(),
            |interval| 1.0 / interval,
        )
    }
}

/// The value for this `key`, which is put at the end if there is none.
fn of_key<K: PartialEq>(all: &mut Vec<(K, Times)>, key: K, now: Micros) -> Option<&mut Times> {
    let place = all.iter().position(|(other, _)| *other == key).unwrap_or(all.len());
    if place == all.len() {
        all.push((key, Times::from(now)));
    }
    all.get_mut(place).map(|(_, times)| times)
}

impl Tally {
    /// Lets the estimator do its `work`, and adds how long that takes.
    pub(crate) fn estimate<R>(&mut self, work: impl FnOnce(&mut Self) -> R) -> R {
        let begun_at = Instant::now();
        let result = work(self);
        self.estimating = self.estimating.saturating_add(begun_at.elapsed());
        result
    }

    /// Adds what a sensor measured.
    pub(crate) fn add_event(&mut self, event: &SensorEvent) {
        let before = |number: u8| usize::from(number.saturating_sub(1));
        let (sensor, number) = match &event.sample {
            SensorSample::Imu(_) => (SensorKind::IMU, 0),
            SensorSample::SpareImu(spare) => (SensorKind::IMU, usize::from(spare.imu.0)),
            SensorSample::Gnss(_) => (SensorKind::GNSS, 0),
            SensorSample::Baro(_) => (SensorKind::BARO, 0),
            SensorSample::Mag(_) => (SensorKind::MAG, 0),
            SensorSample::Airspeed(_) => (SensorKind::AIRSPEED, 0),
            SensorSample::Range(_) => (SensorKind::RANGE, 0),
            SensorSample::Odometry(odometry) => (SensorKind::ODOMETRY, before(odometry.source.0)),
            SensorSample::Position(_) => (SensorKind::POSE, 0),
            // The heading of the pose comes with its position, and nothing simulated gives the others.
            _ => return,
        };
        self.add(sensor, number, event.measured_at, event.available_at);
    }

    /// Adds a measurement of a sensor that isn't an event for a filter.
    pub(crate) fn add(&mut self, sensor: SensorKind, number: usize, measured_at: Micros, available_at: Micros) {
        if let Some(times) = of_key(&mut self.sensors, (sensor, number), measured_at) {
            times.add(measured_at);
            times.delays_s += available_at.since(measured_at).map_or(0.0, Micros::as_seconds);
        }
    }

    /// Adds what the filter did with a measurement.
    pub(crate) fn add_report(&mut self, report: &MeasurementReport) {
        let observer = Observer::Measurement(report.kind);
        if let Some(times) = of_key(&mut self.measurements, observer, report.measured_at) {
            times.add(report.measured_at);
            // The vehicle stands, and no filter takes an airspeed that low. In flight, it is never late.
            if report.outcome == Outcome::Unused && report.kind != MeasurementKind::Airspeed {
                times.left_out = times.left_out.saturating_add(1);
            }
        }
    }

    /// The result, for an autopilot with these `loops`.
    pub(crate) fn timing(mut self, loops: Vec<LoopTiming>) -> Timing {
        let sensor = |((sensor, number), times): &((SensorKind, usize), Times)| SensorTiming {
            sensor: sensor.0,
            section: sensor.1,
            number: *number,
            interval_s: times.interval_s(),
            delay_s: times.delays_s / f64::from(times.count.max(1)),
        };
        let measurement = |(observer, times): &(Observer, Times)| MeasurementTiming {
            name: observer.name(),
            given_by: GivenBy(observer.given_by()),
            per_second: times.per_second(),
            left_out_per_second: times.per_second() * f64::from(times.left_out) / f64::from(times.count.max(1)),
        };
        // The IMU moves the filter on, and the others correct it.
        self.sensors.sort_by_key(|((sensor, number), _)| {
            if *sensor == SensorKind::IMU {
                (false, *number)
            } else {
                (true, 0)
            }
        });
        Timing {
            duration_s: DURATION.as_seconds(),
            estimator_took_s: self.estimating.as_secs_f64(),
            loops,
            sensors: self.sensors.iter().map(sensor).collect(),
            measurements: self.measurements.iter().map(measurement).collect(),
        }
    }
}

impl fmt::Display for Timing {
    /// Prints a table of the loops and the sensors, and one of what the filter gets.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let rate = |interval_s: Option<f64>| {
            interval_s.map_or_else(
                || format!("less than {:.1}", 2.0 / self.duration_s),
                |interval_s| format!("{:.1}", 1.0 / interval_s),
            )
        };
        let loops = self.loops.iter().map(|one| {
            let name = format!("{} (computed)", one.name);
            [name, rate(Some(one.interval_s)), "-".to_owned()]
        });
        let sensors = self.sensors.iter().map(|one| {
            let has_others = self
                .sensors
                .iter()
                .any(|other| other.sensor == one.sensor && other != one);
            let name = if has_others {
                format!("{} {}", one.sensor, one.number)
            } else {
                one.sensor.to_owned()
            };
            [name, rate(one.interval_s), format!("{:.0}", one.delay_s * 1e3)]
        });
        let all: Vec<_> = loops.chain(sensors).collect();
        writeln!(f, "{}", table(["what", "per second", "late by, ms"], &all))?;
        let measurements = self.measurements.iter().map(|one| {
            [
                one.name.to_owned(),
                format!("{:.1}", one.per_second),
                format!("{:.1}", one.left_out_per_second),
            ]
        });
        let measurements: Vec<_> = measurements.collect();
        let table = table(["the filter gets", "per second", "of them left out"], &measurements);
        writeln!(f, "{table}")?;
        write!(
            f,
            "The estimator needs {:.2} ms of this computer for each second.",
            1e3 * self.estimator_took_s / self.duration_s
        )
    }
}

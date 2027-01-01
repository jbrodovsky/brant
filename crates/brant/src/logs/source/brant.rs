//! What a log of Brant or of a strapdown replay says. The truth of a simulated flight isn't read.

use std::path::Path;

use strapdown::nalgebra::UnitQuaternion;
use strapdown::uom::si::f64::Velocity;
use strapdown::uom::si::{length, magnetic_flux_density, velocity};
use strapdown::{
    Ecef, FixVelocity, Geodetic, LinearVelocity, MeasurementKind, MeasurementReport, Micros, NavSolution, Ned, Outcome,
    Position, Rot, SensorEvent, SensorSample, Vec3,
};
use strapdown_cli::log::{LogError, LogItem, LogReader};

use crate::logs::flight::{Autopilot, Bias, BiasOf, Flight, GnssFix, Innovations, Measurement, Refusals, Stream};
use crate::logs::raw::event_of;
use crate::logs::series::{Series, Span};

/// How fast a vehicle moves that is on its way, in m/s.
const MOVING: f64 = 1.0;
/// Gauss in a tesla.
const GAUSS: f64 = 1e4;

/// The points of a series while the log is read.
type Points = Vec<(f64, f64)>;

/// What is collected of the reports on one kind of measurement.
#[derive(Debug)]
struct Reports {
    measurement: Measurement,
    /// The size of the innovations over their standard deviation.
    sizes: Points,
    refused: Points,
}

/// What is collected while the log is read.
#[derive(Debug, Default)]
struct Collected {
    /// Whether the log is in a local frame, so that it has no place on the Earth.
    is_local: bool,
    /// The estimator whose solutions are used, which is the first one in the log.
    estimator: Option<String>,
    span: Option<Span>,
    reports: Vec<Reports>,
    /// The biases of the gyroscope and then those of the accelerometer.
    biases: [Points; 6],
    velocity: [Points; 3],
    /// The height above the ellipsoid, or above the origin of the local frame.
    height: Points,
    magnetic_strength: Points,
    throttle: Points,
    fixes: Vec<GnssFix>,
    imu_times: Vec<f64>,
}

/// What the log at `path` says about the navigation, or `None` if it holds nothing.
pub(in crate::logs) fn flight(path: &Path) -> Result<Option<Flight>, LogError> {
    let log = LogReader::open(path)?;
    let mut collected = Collected {
        is_local: log.is_local(),
        ..Collected::default()
    };
    for record in log {
        collected.add(record?.item);
    }
    Ok(collected.finish())
}

/// `time` in seconds.
const fn seconds(time: Micros) -> f64 {
    time.0 as f64 / 1e6
}

/// The place of `position`, and the turn from the Earth-fixed axes to north, east and down there.
fn place(position: &Vec3<Ecef, Position>) -> Option<(Geodetic, Rot<Ecef, Ned>)> {
    let place = Geodetic::from_ecef(position).ok()?;
    let turn = place.ned_to_ecef().inverse();
    Some((place, turn))
}

/// `velocity` along north, east and down, in m/s.
fn along_ned(turn: &Rot<Ecef, Ned>, velocity: Vec3<Ecef, LinearVelocity>) -> [f64; 3] {
    (*turn * velocity).get::<velocity::meter_per_second>().into()
}

impl Collected {
    /// Takes in one item of the log.
    fn add(&mut self, item: LogItem) {
        match item {
            LogItem::Solution { name, solution } if self.is_used(&name) => self.add_solution(&solution),
            LogItem::Report { name, report } if self.is_used(&name) => self.add_report(&report),
            LogItem::Extra { name, time, fields } if name == "actuators" => {
                let throttle = fields.get("throttle").and_then(serde_json::Value::as_f64);
                self.throttle.extend(throttle.map(|throttle| (seconds(time), throttle)));
            }
            item => {
                if let Some(event) = event_of(item) {
                    self.add_event(&event);
                }
            }
        }
    }

    /// Whether the estimator called `name` is the one that is looked at.
    fn is_used(&mut self, name: &str) -> bool {
        self.estimator.get_or_insert_with(|| name.to_owned()) == name
    }

    /// Makes the log reach to `time`.
    fn reach(&mut self, time: f64) {
        let span = self.span.get_or_insert(Span { start: time, end: time });
        span.start = span.start.min(time);
        span.end = span.end.max(time);
    }

    fn add_event(&mut self, event: &SensorEvent) {
        let time = seconds(event.measured_at);
        self.reach(time);
        match &event.sample {
            SensorSample::Imu(_) => self.imu_times.push(time),
            SensorSample::Mag(sample) => {
                let field = sample.field.get::<magnetic_flux_density::tesla>();
                self.magnetic_strength.push((time, field.norm() * GAUSS));
            }
            // Nobody has a fix in a local frame. One that is there all the same has no place on the Earth.
            SensorSample::Gnss(fix) if !self.is_local => {
                if let Some(fix) = gnss_fix(time, fix) {
                    self.fixes.push(fix);
                }
            }
            _ => {}
        }
    }

    fn add_solution(&mut self, solution: &NavSolution) {
        let time = seconds(solution.time);
        self.reach(time);
        let gyro: [f64; 3] = (*solution.gyro_bias.si()).into();
        let accelerometer: [f64; 3] = (*solution.accel_bias.si()).into();
        for (points, bias) in self.biases.iter_mut().zip(gyro.into_iter().chain(accelerometer)) {
            points.push((time, bias));
        }
        let Some((height, turn)) = self.height_and_axes(&solution.position) else {
            return;
        };
        self.height.push((time, height));
        for (points, speed) in self.velocity.iter_mut().zip(along_ned(&turn, solution.velocity)) {
            points.push((time, speed));
        }
    }

    /// The height of `position` in metres, and the turn from the axes of the log to north, east and down there.
    fn height_and_axes(&self, position: &Vec3<Ecef, Position>) -> Option<(f64, Rot<Ecef, Ned>)> {
        if self.is_local {
            let ned = position.get::<length::meter>();
            if !ned.iter().all(|component| component.is_finite()) {
                return None;
            }
            // The axes of the log are north, east and down.
            return Some((0.0 - ned.z, Rot::from_raw(UnitQuaternion::identity())));
        }
        let (place, turn) = place(position)?;
        Some((place.height().get::<length::meter>(), turn))
    }

    fn add_report(&mut self, report: &MeasurementReport) {
        let measurement = measurement(report.kind);
        let place = self
            .reports
            .iter()
            .position(|reports| reports.measurement == measurement)
            .unwrap_or_else(|| {
                self.reports.push(Reports {
                    measurement,
                    sizes: Vec::new(),
                    refused: Vec::new(),
                });
                self.reports.len().saturating_sub(1)
            });
        let Some(reports) = self.reports.get_mut(place) else {
            return;
        };
        let time = seconds(report.measured_at);
        if let Some(nis) = report.nis.filter(|_| report.degrees_of_freedom > 0) {
            let size = libm::sqrt(nis / f64::from(report.degrees_of_freedom));
            reports.sizes.push((time, size));
        }
        if report.outcome != Outcome::Unused {
            let refused = matches!(report.outcome, Outcome::Rejected | Outcome::Forced);
            reports.refused.push((time, f64::from(u8::from(refused))));
        }
    }

    /// What was collected as a flight.
    fn finish(self) -> Option<Flight> {
        let mut flight = Flight::unknown(Autopilot::Brant, self.span?);
        flight.is_local = self.is_local;
        let [north, east, down] = self.velocity;
        flight.airborne = on_its_way(&north, &east);
        flight.velocity = [north, east, down].map(|points| points.into_iter().collect());
        let start = self.height.first().map_or(0.0, |(_, height)| *height);
        flight.height = self
            .height
            .into_iter()
            .map(|(time, height)| (time, height - start))
            .collect();
        for reports in self.reports {
            flight.innovations.push(Innovations {
                measurement: reports.measurement,
                axis: "",
                raw: Series::new(),
                normalized: reports.sizes.into_iter().collect(),
                has_sign: false,
            });
            flight.refusals.push(Refusals {
                measurement: reports.measurement,
                refused: reports.refused.into_iter().collect(),
            });
        }
        let axes = [BiasOf::Gyro, BiasOf::Accelerometer]
            .into_iter()
            .flat_map(|of| ["x", "y", "z"].map(|axis| (of, axis)));
        flight.biases = axes
            .zip(self.biases)
            .filter(|(_, points)| !points.is_empty())
            .map(|((of, axis), points)| Bias {
                of,
                axis,
                bias: points.into_iter().collect(),
                limit: None,
            })
            .collect();
        if !self.magnetic_strength.is_empty() {
            flight.magnetic_strengths = vec![self.magnetic_strength.into_iter().collect()];
        }
        flight.throttle = self.throttle.into_iter().collect();
        flight.streams = streams(self.imu_times, &self.fixes);
        if !self.fixes.is_empty() {
            flight.gnss = vec![self.fixes];
        }
        Some(flight)
    }
}

/// From when to when the vehicle moved, or `None` if the log has no velocity.
fn on_its_way(north: &Points, east: &Points) -> Option<Vec<Span>> {
    if north.is_empty() {
        return None;
    }
    let speeds = north.iter().zip(east);
    let mut moving = speeds.filter(|((_, north), (_, east))| libm::hypot(*north, *east) > MOVING);
    let Some(((start, _), _)) = moving.next() else {
        return Some(Vec::new());
    };
    let end = moving.next_back().map_or(*start, |((end, _), _)| *end);
    Some(vec![Span { start: *start, end }])
}

/// The times of the IMU's data and of the fixes. The log has all of them.
fn streams(imu_times: Vec<f64>, fixes: &[GnssFix]) -> Vec<Stream> {
    let stream = |name: &str, times: Vec<f64>, is_imu: bool| Stream {
        name: name.to_owned(),
        times,
        is_complete: true,
        is_imu,
    };
    [
        stream("imu", imu_times, true),
        stream("gnss", fixes.iter().map(|fix| fix.time).collect(), false),
    ]
    .into_iter()
    .filter(|stream| !stream.times.is_empty())
    .collect()
}

/// A fix of the log.
fn gnss_fix(time: f64, fix: &strapdown::GnssFix) -> Option<GnssFix> {
    let (geodetic, turn) = place(&fix.position)?;
    let metres_per_second = |speed: Velocity| speed.get::<velocity::meter_per_second>();
    let (velocity, speed_variance) = match &fix.velocity {
        FixVelocity::Full { velocity, covariance } => {
            (Some(along_ned(&turn, *velocity)), covariance.si().trace() / 3.0)
        }
        FixVelocity::Ground {
            north,
            east,
            covariance,
        } => (
            Some([metres_per_second(*north), metres_per_second(*east), 0.0]),
            covariance.si().trace() / 2.0,
        ),
        FixVelocity::None => (None, f64::NAN),
    };
    let covariance = fix.position_covariance.si();
    let [north, east, up]: [f64; 3] = covariance.diagonal().into();
    Some(GnssFix {
        time,
        is_3d: true,
        place_deg: Some([geodetic.latitude(), geodetic.longitude()].map(|angle| angle.value.to_degrees())),
        height: Some(geodetic.height().get::<length::meter>()),
        ellipsoidal_height: Some(geodetic.height().get::<length::meter>()),
        velocity,
        horizontal_accuracy: Some(libm::sqrt(f64::midpoint(north, east))),
        vertical_accuracy: Some(libm::sqrt(up)),
        speed_accuracy: Some(libm::sqrt(speed_variance)).filter(|sigma| sigma.is_finite()),
        ..GnssFix::default()
    })
}

/// The words of this crate for a `kind` of measurement.
const fn measurement(kind: MeasurementKind) -> Measurement {
    match kind {
        MeasurementKind::GnssPosition => Measurement::GnssPosition,
        MeasurementKind::GnssVelocity => Measurement::GnssVelocity,
        MeasurementKind::BaroHeight => Measurement::BaroHeight,
        MeasurementKind::MagHeading => Measurement::MagneticHeading,
        MeasurementKind::Airspeed => Measurement::Airspeed,
        MeasurementKind::Position(_) => Measurement::OutsidePosition,
        MeasurementKind::Velocity(_) => Measurement::OutsideVelocity,
        MeasurementKind::Odometry(_) => Measurement::Odometry,
        MeasurementKind::Heading(_) => Measurement::OutsideHeading,
        _ => Measurement::Other,
    }
}

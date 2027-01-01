//! What the sensors measured, as events for a filter.

use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, MagneticFluxDensity, Velocity};
use strapdown::uom::si::{acceleration, angle, angular_velocity, length, magnetic_flux_density, velocity};
use strapdown::{
    Body, Covariance, FixVelocity, Geodetic, ImuIncrement, LatitudeLongitude, Micros, Ned, Rot, SensorEvent,
    SensorSample, StartBiases, StartSigmas, StartState, Vec3,
    nalgebra::{Quaternion, UnitQuaternion},
};
use strapdown_cli::import::ImportSummary;
use strapdown_cli::log::LogItem;

use crate::logs::aiding::AidingSample;
use crate::logs::convert::SampleCount;
use crate::logs::flight::{Flight, GnssFix};

/// How long before the first take-off a recording starts, in seconds. The estimator's heading is at its best then.
const LEAD: f64 = 2.0;
/// The longest hole in the data of the IMU that a filter can cross, in microseconds. After a longer one, it starts anew.
const LONGEST_HOLE: u64 = 1_000_000;
/// How many times as long as usual the time between two samples has to be to count as a hole.
const HOLE: f64 = 2.5;
/// How far from a start its attitude may have been logged, in microseconds.
const ATTITUDE_REACH: u64 = 500_000;
/// The largest difference between heights above the sea and above the ellipsoid, in m, with some room. A receiver that
/// doesn't know the second one often sends 0.
const LARGEST_UNDULATION: f64 = 120.0;
/// The standard deviation of a barometer's bias at a start, in m. It is that of strapdown's importers: the weather makes the
/// height of the standard atmosphere wrong by up to a hundred metres or more.
const BARO_BIAS: f64 = 100.0;
/// The standard deviation of a magnetometer's bias at a start, in microteslas along each axis. An autopilot has been
/// calibrated in its vehicle, but the currents on board add to the field.
const MAG_BIAS: f64 = 10.0;
/// The share of the samples that may be out of order.
const OUT_OF_ORDER: f64 = 0.01;

/// The standard deviations of a fix whose receiver doesn't state them: horizontal and vertical in m, and of the velocity
/// in m/s.
///
/// They are those of an ordinary receiver with a free view of the sky, since only fixes in three dimensions get here. Far
/// larger ones would throw the height and the velocity away, and some filters, such as PX4's EKF2, refuse such fixes.
const UNSTATED: [f64; 3] = [2.5, 5.0, 0.5];
/// The smallest standard deviations that are believed, in the same order.
const SMALLEST: [f64; 3] = [1e-3, 1e-3, 0.1];

/// What an IMU measured between the sample before and this one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct ImuSample {
    /// The time since the autopilot started, in microseconds.
    pub time_us: u64,
    /// The angular rate about the axes forward, right and down, in rad/s.
    pub rate: [f64; 3],
    /// The specific force along the same axes, in m/s².
    pub force: [f64; 3],
}

/// The attitude that the autopilot's own estimator had.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Attitude {
    /// The time since the autopilot started, in microseconds.
    pub time_us: u64,
    /// The rotation from the vehicle's axes to north, east and down, as w, x, y and z.
    pub quaternion: [f64; 4],
}

/// What a log has for a filter.
#[derive(Clone, Debug)]
pub(super) struct Recording {
    pub flight: Flight,
    /// In the order of the file.
    pub imu: Vec<ImuSample>,
    /// In the order of time.
    pub attitudes: Vec<Attitude>,
    /// In the order of time.
    pub aiding: Vec<AidingSample>,
}

/// Why no filter can run on a log.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Unusable {
    /// There are fewer than two samples of an IMU.
    NoImu,
    /// Too many samples of the IMU aren't later than the one before them.
    OutOfOrder,
    /// There is no fix with a velocity that has data of the IMU and an attitude around it.
    NoStart,
}

/// The items of a log for `strapdown replay`, and how many of what.
#[derive(Debug)]
pub(super) struct Converted {
    pub items: Vec<LogItem>,
    pub summary: ImportSummary,
    /// How many samples of the IMU there are in a second, usually.
    pub imu_rate: f64,
    /// Whether the heights are above the ellipsoid, and not above the sea.
    pub has_ellipsoidal_heights: bool,
}

/// The time between two samples.
#[derive(Clone, Copy, Debug)]
struct Piece {
    start: u64,
    end: u64,
    /// What the IMU measured, or `None` if this is a hole.
    increment: Option<ImuIncrement>,
}

impl Piece {
    const fn ends_the_run(&self) -> bool {
        self.increment.is_none() && self.end.saturating_sub(self.start) > LONGEST_HOLE
    }

    const fn event(&self) -> SensorEvent {
        let (start, end) = (Micros(self.start), Micros(self.end));
        let (measured_at, sample) = match self.increment {
            Some(increment) => (end, SensorSample::Imu(increment)),
            None => (start, SensorSample::ImuGap { until: end }),
        };
        SensorEvent {
            measured_at,
            available_at: end,
            sample,
        }
    }
}

/// A fix at the time at which it was measured.
#[derive(Clone, Copy, Debug)]
struct Fix {
    time_us: u64,
    /// To the north, to the east and down, in m/s.
    velocity: Option<[f64; 3]>,
    fix: strapdown::GnssFix,
}

impl Fix {
    const fn event(&self) -> SensorEvent {
        let time = Micros(self.time_us);
        SensorEvent {
            measured_at: time,
            available_at: time,
            sample: SensorSample::Gnss(self.fix),
        }
    }
}

impl Recording {
    /// What a filter needs of this recording. The fixes were measured `gnss_delay` seconds before the autopilot got them.
    pub(super) fn convert(&self, gnss_delay: f64) -> Result<Converted, Unusable> {
        let interval = usual_interval(self.imu.iter().map(|sample| sample.time_us)).ok_or(Unusable::NoImu)?;
        let (pieces, skipped) = pieces(&self.imu, interval);
        if skipped as f64 > OUT_OF_ORDER * self.imu.len() as f64 {
            return Err(Unusable::OutOfOrder);
        }
        let (fixes, has_ellipsoidal_heights) = self.fixes(gnss_delay);
        let mut converted = Converted {
            items: Vec::new(),
            summary: ImportSummary {
                skipped_samples: skipped,
                ..ImportSummary::default()
            },
            imu_rate: 1e6 / interval,
            has_ellipsoidal_heights,
        };
        for run in pieces.split(Piece::ends_the_run) {
            converted.add_run(run, &fixes, &self.aiding, |fix| self.start(run, fix));
        }
        let summary = &mut converted.summary;
        let used = summary.fixes.saturating_add(summary.segments);
        summary.dropped_fixes = self.flight.gnss.first().map_or(0, Vec::len).saturating_sub(used);
        if summary.segments == 0 {
            return Err(Unusable::NoStart);
        }
        Ok(converted)
    }

    /// The fixes of the first receiver in the order of time, and whether their heights are above the ellipsoid.
    fn fixes(&self, gnss_delay: f64) -> (Vec<Fix>, bool) {
        let usable = || self.flight.gnss.iter().take(1).flatten().filter(|fix| fix.is_3d);
        let is_ellipsoidal = |fix: &GnssFix| {
            fix.ellipsoidal_height
                .zip(fix.height)
                .is_some_and(|(ellipsoidal, height)| {
                    let is_absent = ellipsoidal == 0.0;
                    !is_absent && (ellipsoidal - height).abs() < LARGEST_UNDULATION
                })
        };
        let has_ellipsoidal_heights = usable().all(is_ellipsoidal);
        let mut fixes: Vec<Fix> = usable()
            .filter_map(|fix| {
                let height = if has_ellipsoidal_heights {
                    fix.ellipsoidal_height
                } else {
                    fix.height
                };
                converted_fix(fix, height?, gnss_delay)
            })
            .collect();
        fixes.sort_by_key(|fix| fix.time_us);
        (fixes, has_ellipsoidal_heights)
    }

    /// The state from which a filter can start on the data of `run`, if it starts from `fix`: at the first sample that
    /// isn't before it.
    fn start(&self, run: &[Piece], fix: &Fix) -> Option<StartState> {
        let earliest = self
            .flight
            .airborne
            .as_ref()
            .and_then(|spans| spans.first())
            .map_or(0.0, |first| first.start - LEAD);
        let place = run.partition_point(|piece| piece.start < fix.time_us);
        let time = run.get(place)?.start;
        // A fix before the run, or in a hole, says nothing on the moment at which the data go on.
        let has_data = time == fix.time_us
            || place
                .checked_sub(1)
                .and_then(|before| run.get(before)?.increment)
                .is_some();
        if !has_data || (fix.time_us as f64) < earliest * 1e6 {
            return None;
        }
        start_state(time, fix, self.attitude_at(time)?)
    }

    /// The attitude at `time`, or shortly before or after it.
    fn attitude_at(&self, time: u64) -> Option<Rot<Body, Ned>> {
        let after = self.attitudes.partition_point(|attitude| attitude.time_us < time);
        let nearest = [after.checked_sub(1), Some(after)]
            .into_iter()
            .flatten()
            .filter_map(|place| self.attitudes.get(place))
            .min_by_key(|attitude| attitude.time_us.abs_diff(time))
            .filter(|attitude| attitude.time_us.abs_diff(time) <= ATTITUDE_REACH)?;
        let [w, x, y, z] = nearest.quaternion;
        UnitQuaternion::try_new(Quaternion::new(w, x, y, z), 0.5).map(Rot::from_raw)
    }
}

impl Converted {
    /// How many samples there are for which `is_sensor` holds.
    pub(super) fn count(&self, is_sensor: fn(&SensorSample) -> bool) -> SampleCount {
        let times = self.items.iter().filter_map(|item| match item {
            LogItem::Event(event) if is_sensor(&event.sample) => Some(event.measured_at.0),
            _ => None,
        });
        SampleCount {
            samples: times.clone().count(),
            rate: usual_interval(times).map_or(0.0, |interval| 1e6 / interval),
        }
    }

    /// Adds the data of `run`, and what of the `fixes` and the `aiding` is in it, from the first fix on for which there is a
    /// `start`.
    fn add_run(
        &mut self,
        run: &[Piece],
        fixes: &[Fix],
        aiding: &[AidingSample],
        start: impl Fn(&Fix) -> Option<StartState>,
    ) {
        let first = fixes
            .iter()
            .enumerate()
            .find_map(|(place, fix)| Some((place, start(fix)?)));
        let Some((place, state)) = first else {
            return;
        };
        self.items.push(LogItem::Start(state));
        self.summary.segments = self.summary.segments.saturating_add(1);
        let begin = state.time.0;
        let later_fixes = fixes.iter().skip(place.saturating_add(1)).map(Fix::event);
        let mut later: Vec<SensorEvent> = later_fixes
            .chain(aiding.iter().map(AidingSample::event))
            .filter(|event| event.measured_at.0 >= begin)
            .collect();
        later.sort_by_key(|event| event.measured_at);
        let mut later = later.into_iter().peekable();
        for piece in run.iter().skip_while(|piece| piece.start < begin) {
            while let Some(event) = later.next_if(|event| event.measured_at.0 < piece.end) {
                self.add_measurement(event);
            }
            self.items.push(LogItem::Event(piece.event()));
            let count = if piece.increment.is_some() {
                &mut self.summary.imu_samples
            } else {
                &mut self.summary.gaps
            };
            *count = count.saturating_add(1);
        }
    }

    /// Adds a fix or a sample of another sensor than the IMU.
    fn add_measurement(&mut self, event: SensorEvent) {
        if matches!(event.sample, SensorSample::Gnss(_)) {
            self.summary.fixes = self.summary.fixes.saturating_add(1);
        }
        self.items.push(LogItem::Event(event));
    }
}

/// The usual time between two samples at these `times`, in microseconds.
fn usual_interval(times: impl Iterator<Item = u64> + Clone) -> Option<f64> {
    let mut intervals: Vec<u64> = times
        .clone()
        .zip(times.skip(1))
        .filter_map(|(one, next)| next.checked_sub(one))
        .filter(|interval| *interval > 0)
        .collect();
    intervals.sort_unstable();
    intervals.get(intervals.len() / 2).map(|interval| *interval as f64)
}

/// The time between each two samples of `imu`, whose usual length is `interval`, and how many samples were passed over
/// because they aren't later than the one before.
fn pieces(imu: &[ImuSample], interval: f64) -> (Vec<Piece>, usize) {
    let mut pieces = Vec::new();
    let mut skipped = 0_usize;
    let mut samples = imu.iter();
    let Some(mut start) = samples.next().map(|sample| sample.time_us) else {
        return (pieces, skipped);
    };
    for sample in samples {
        let end = sample.time_us;
        let Some(length) = end.checked_sub(start).filter(|length| *length > 0) else {
            skipped = skipped.saturating_add(1);
            continue;
        };
        let is_hole = length as f64 > HOLE * interval;
        pieces.push(Piece {
            start,
            end,
            increment: (!is_hole).then(|| increment(sample, length)),
        });
        start = end;
    }
    (pieces, skipped)
}

/// What `sample` stands for over the `length` before it, in microseconds.
fn increment(sample: &ImuSample, length: u64) -> ImuIncrement {
    let seconds = length as f64 / 1e6;
    let [roll, pitch, yaw] = sample.rate.map(|rate| rate * seconds);
    let [forward, right, down] = sample.force.map(|force| force * seconds);
    ImuIncrement {
        angle: Vec3::forward_right_down::<angle::radian>(roll, pitch, yaw),
        velocity: Vec3::forward_right_down::<velocity::meter_per_second>(forward, right, down),
        interval: Micros(length),
    }
}

/// `fix` with this `height`, measured `delay` seconds before the autopilot got it. `None` if its place can't be right, or if
/// it was measured before the autopilot's time began.
fn converted_fix(fix: &GnssFix, height: f64, delay: f64) -> Option<Fix> {
    let [latitude, longitude] = fix.place_deg.filter(|[_, longitude]| longitude.abs() <= 180.0)?;
    let place = LatitudeLongitude {
        latitude: Angle::new::<angle::degree>(latitude),
        longitude: Angle::new::<angle::degree>(longitude),
    };
    let geodetic = Geodetic::new(place, Length::new::<length::meter>(height)).ok()?;
    let stated = [fix.horizontal_accuracy, fix.vertical_accuracy, fix.speed_accuracy];
    let [horizontal, vertical, speed] = deviations(stated);
    let measured_velocity = fix.velocity.map_or(FixVelocity::None, |[north, east, down]| {
        let velocity = Vec3::north_east_down::<velocity::meter_per_second>(north, east, down);
        FixVelocity::Full {
            velocity: geodetic.ned_to_ecef() * velocity,
            covariance: Covariance::from_standard_deviations::<velocity::meter_per_second>([speed; 3]),
        }
    });
    Some(Fix {
        time_us: Micros::from_seconds(fix.time - delay)?.0,
        velocity: fix.velocity,
        fix: strapdown::GnssFix {
            position: geodetic.to_ecef(),
            position_covariance: Covariance::from_standard_deviations::<length::meter>([
                horizontal, horizontal, vertical,
            ]),
            // The others are left out above.
            has_height: true,
            velocity: measured_velocity,
        },
    })
}

/// The standard deviations to use for those that a receiver `stated`: horizontal, vertical and of the velocity.
fn deviations(stated: [Option<f64>; 3]) -> [f64; 3] {
    let [horizontal, vertical, speed] = stated;
    let [no_horizontal, no_vertical, no_speed] = UNSTATED;
    let [least_horizontal, least_vertical, least_speed] = SMALLEST;
    let believed = |stated: Option<f64>, unstated: f64, least: f64| {
        stated
            .filter(|deviation| deviation.is_finite() && *deviation > 0.0)
            .unwrap_or(unstated)
            .max(least)
    };
    [
        believed(horizontal, no_horizontal, least_horizontal),
        believed(vertical, no_vertical, least_vertical),
        believed(speed, no_speed, least_speed),
    ]
}

/// The state at `time` of a filter that starts from `fix` with this `attitude`. `None` if the fix has no velocity.
fn start_state(time: u64, fix: &Fix, attitude: Rot<Body, Ned>) -> Option<StartState> {
    let [north, east, down] = fix.velocity?;
    let position = fix.fix.position;
    let to_ecef = Geodetic::from_ecef(&position).ok()?.ned_to_ecef();
    // One number holds for every direction, so it is the worst one.
    let variance = fix.fix.position_covariance.si().diagonal().max();
    Some(StartState {
        time: Micros(time),
        position,
        velocity: to_ecef * Vec3::north_east_down::<velocity::meter_per_second>(north, east, down),
        attitude: to_ecef * attitude,
        biases: StartBiases::default(),
        sigmas: StartSigmas {
            position: Length::new::<length::meter>(libm::sqrt(variance)),
            velocity: Velocity::new::<velocity::meter_per_second>(1.0),
            // The autopilot's estimator has been running, but its compass can be wrong.
            tilt: Angle::new::<angle::radian>(0.05),
            heading: Angle::new::<angle::radian>(0.3),
            accel_bias: Acceleration::new::<acceleration::meter_per_second_squared>(0.3),
            gyro_bias: AngularVelocity::new::<angular_velocity::radian_per_second>(0.01),
            baro_bias: Length::new::<length::meter>(BARO_BIAS),
            mag_bias: MagneticFluxDensity::new::<magnetic_flux_density::microtesla>(MAG_BIAS),
        },
    })
}

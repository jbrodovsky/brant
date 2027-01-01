//! Poses that a real program made of a real recording, on their way through Brant's MAVLink adapter into its navigation.
//!
//! The examples `visual_odometry` and `lidar_odometry` give the IMU of the same recording to that navigation, and compare it with
//! what somebody measured much better.

use std::error::Error;
use std::fs;
use std::path::Path;

use brant::NavigationFrame;
use brant::mavlink::mavlink::dialects::common::{MavFrame, MavMessage, ODOMETRY_DATA};
use brant::mavlink::mavlink::{MAVLinkV2MessageRaw, MavHeader};
use brant::mavlink::{Adapter, OdometrySettings, Output, Reader, Settings, VehicleKind};
use brant_msgs::message::{CommanderStatus, Disarmed, NotReady, Status};
use brant_msgs::{FromVehicle, ToVehicle};
use num_traits::AsPrimitive;
use strapdown::nalgebra::{Matrix3, Rotation3, SVD, UnitQuaternion, Vector3};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::uom::si::{angle, velocity};
use strapdown::{
    Estimator, ImuIncrement, InsNoise, LocalConfig, LocalNavigator, Micros, NavError, Outcome, Rot, SensorEvent,
    SensorSample, StartBiases, StartSigmas, StartState, TangentPlane, Vec3,
};

use brant_examples::setup::meters;

/// A time in seconds and the numbers that belong to it.
pub(crate) type Row<const COUNT: usize> = (f64, [f64; COUNT]);

/// Where something was over the time, in metres.
pub(crate) type Track = Vec<(f64, Vector3<f64>)>;

/// A track that is fitted to the reference: the time, the place, and where it truly was.
pub(crate) type Fitted = Vec<(f64, Vector3<f64>, Vector3<f64>)>;

/// Reads rows of numbers that are separated by spaces or commas, and passes over lines that begin with a letter or `#`. The times
/// are multiplied by `unit`, and count from `begin`.
///
/// # Errors
///
/// Returns an error if the file can't be read, or if a row hasn't `COUNT` numbers after its time.
pub(crate) fn rows<const COUNT: usize>(path: &Path, unit: f64, begin: f64) -> Result<Vec<Row<COUNT>>, Box<dyn Error>> {
    let text = fs::read_to_string(path).map_err(|error| format!("{}: {error}", path.display()))?;
    let is_row = |line: &&str| line.starts_with(|first: char| first.is_ascii_digit());
    text.lines()
        .filter(is_row)
        .map(|line| {
            let mut parts = line.split([',', ' ']).map(str::parse::<f64>);
            let time = parts.next().ok_or("an empty line")??;
            let numbers: Vec<f64> = parts.take(COUNT).collect::<Result<_, _>>()?;
            let numbers = numbers.try_into().map_err(|_| format!("not {COUNT} numbers: {line}"))?;
            Ok((time * unit - begin, numbers))
        })
        .collect()
}

/// One sample of an IMU, along the axes of the vehicle: x ahead, y to the right and z down.
#[derive(Clone, Copy, Debug)]
pub(crate) struct ImuRow {
    /// When it was measured.
    pub(crate) time_s: f64,
    /// The angular rate, in rad/s.
    pub(crate) rate: Vector3<f64>,
    /// The specific force, in m/s^2.
    pub(crate) force: Vector3<f64>,
}

/// What was recorded, with all times on the vehicle's clock.
#[derive(Clone, Debug)]
pub(crate) struct Recording {
    /// The IMU.
    pub(crate) imu: Vec<ImuRow>,
    /// The place as x, y and z, and the turn as x, y, z and w.
    pub(crate) poses: Vec<Row<7>>,
    /// Where the vehicle truly was. Down counts positive.
    pub(crate) truth: Track,
}

impl Recording {
    /// Where the vehicle truly was at this time. `None` if nobody knows.
    fn truth_at(&self, time_s: f64) -> Option<Vector3<f64>> {
        let next = self.truth.partition_point(|(time, _)| *time < time_s);
        let (before, place) = self.truth.get(next.checked_sub(1)?)?;
        let (after, next_place) = self.truth.get(next)?;
        let share = (time_s - before) / (after - before);
        (after - before < 0.15).then(|| place.lerp(next_place, share))
    }

    /// The places of the poses, `later_s` after their times.
    #[must_use]
    pub(crate) fn track_of_poses(&self, later_s: f64) -> Track {
        let poses = self.poses.iter();
        poses
            .map(|(time, [x, y, z, ..])| (time + later_s, z_down(Vector3::new(*x, *y, *z))))
            .collect()
    }

    /// Moves the IMU through a navigation that also gets the poses, each when it would have come.
    ///
    /// # Errors
    ///
    /// Returns an error if the recording has no IMU, or if the navigation refuses it.
    pub(crate) fn navigate(&self, trial: &Trial) -> Result<Navigation, Box<dyn Error>> {
        let mut link = Link::new(trial.odometry)?;
        let mut poses = self.poses.iter().peekable();
        let first = self.imu.first().ok_or("there is no IMU")?;
        let start = trial.start(first.time_s, &self.imu)?;
        let mut navigator = LocalNavigator::new(LocalConfig::new(trial.noise), start)?;
        let room = TangentPlane::local();
        let mut result = Navigation::default();
        for (before, sample) in self.imu.iter().zip(self.imu.iter().skip(1)) {
            let now = micros(sample.time_s)?;
            while let Some(pose) = poses.next_if(|(time, _)| time + trial.latency_s <= sample.time_s) {
                link.tell(now, &navigator)?;
                link.hear(now, pose)?;
            }
            let imu = SensorEvent {
                measured_at: now,
                available_at: now,
                sample: SensorSample::Imu(increment(before, sample)?),
            };
            for event in std::iter::once(imu).chain(link.fixes.drain(..)) {
                navigator.handle(&event, &mut |report| {
                    result.fixes = result.fixes.saturating_add(1);
                    let is_rejected = report.outcome != Outcome::Accepted;
                    result.rejected = result.rejected.saturating_add(usize::from(is_rejected));
                })?;
            }
            let place = room.to_local(&navigator.solution().position).get::<meter>();
            result.track.push((sample.time_s, place));
        }
        Ok(result)
    }

    /// The track, turned and moved so that it fits best to the truth, beside that truth. One that `is_level` knows which way is
    /// down, and is turned about the vertical only.
    #[must_use]
    pub(crate) fn fit(&self, track: &Track, is_level: bool) -> Fitted {
        let pairs: Vec<_> = track
            .iter()
            .filter_map(|(time, place)| Some((*time, *place, self.truth_at(*time)?)))
            .collect();
        let count: f64 = pairs.len().as_();
        let middle = pairs.iter().map(|(_, place, _)| place).sum::<Vector3<f64>>() / count;
        let true_middle = pairs.iter().map(|(_, _, truth)| truth).sum::<Vector3<f64>>() / count;
        let together: Matrix3<f64> = pairs
            .iter()
            .map(|(_, place, truth)| (truth - true_middle) * (place - middle).transpose())
            .sum();
        let turn = best_turn(together, is_level);
        pairs
            .into_iter()
            .map(|(time, place, truth)| (time, turn * (place - middle) + true_middle, truth))
            .collect()
    }
}

/// The turn that fits best, by Kabsch and Umeyama. `together` is the sum of each true place times the one of the track.
fn best_turn(mut together: Matrix3<f64>, is_level: bool) -> Rotation3<f64> {
    if is_level {
        let along = together.m11 + together.m22;
        let across = together.m21 - together.m12;
        return Rotation3::from_axis_angle(&Vector3::z_axis(), across.atan2(along));
    }
    together /= together.norm();
    let SVD {
        u: Some(left),
        v_t: Some(right),
        ..
    } = together.svd(true, true)
    else {
        return Rotation3::identity();
    };
    // Without this, a flat track could be turned over.
    let mirror = Matrix3::from_diagonal(&Vector3::new(1.0, 1.0, (left * right).determinant().signum()));
    Rotation3::from_matrix_unchecked(left * mirror * right)
}

/// What the navigation has to know.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Trial {
    /// What `[mavlink.odometry]` says in a config.
    pub(crate) odometry: OdometrySettings,
    /// A pose comes so long after its time.
    pub(crate) latency_s: f64,
    /// The noise of the IMU.
    pub(crate) noise: InsNoise,
    /// How uncertain the start is.
    pub(crate) sigmas: StartSigmas,
    /// The vehicle stands still for so long at first, which shows how it leans.
    pub(crate) at_rest_s: f64,
}

impl Trial {
    /// At the origin, with its nose to the north, and leaning as gravity says.
    fn start(&self, begin_s: f64, imu: &[ImuRow]) -> Result<StartState, NavError> {
        let at_rest = imu.iter().take_while(|row| row.time_s <= begin_s + self.at_rest_s);
        let up: Vector3<f64> = at_rest.map(|row| -row.force).sum();
        let roll = up.y.atan2(up.z);
        let pitch = (-up.x).atan2(up.y.hypot(up.z));
        let room = TangentPlane::local();
        Ok(StartState {
            time: micros(begin_s)?,
            position: room.to_ecef(&Vec3::zeros()),
            velocity: Vec3::zeros(),
            attitude: room.axes() * Rot::from_raw(UnitQuaternion::from_euler_angles(roll, pitch, 0.0)),
            biases: StartBiases::default(),
            sigmas: self.sigmas,
        })
    }
}

/// How the navigation went.
#[derive(Clone, Debug, Default)]
pub(crate) struct Navigation {
    /// Where it was, from its start.
    pub(crate) track: Track,
    /// How many positions and headings came of the poses.
    pub(crate) fixes: usize,
    /// How many of them it didn't believe.
    pub(crate) rejected: usize,
}

/// The MAVLink side of a vehicle that isn't armed.
struct Link {
    adapter: Adapter,
    fixes: Vec<SensorEvent>,
}

impl Link {
    fn new(odometry: OdometrySettings) -> Result<Self, Box<dyn Error>> {
        let settings = Settings {
            odometry: Some(odometry),
            ..Settings::new(VehicleKind::Multirotor)
        };
        Ok(Self {
            adapter: Adapter::new(settings)?,
            fixes: Vec::new(),
        })
    }

    /// The vehicle tells its clock and how it leans.
    fn tell(&mut self, now: Micros, navigator: &LocalNavigator) -> Result<(), NavError> {
        let status = Status {
            time_us: now.0,
            commander: CommanderStatus::Disarmed(Disarmed {
                ready: Err(NotReady([None; 5])),
                starts_from: None,
                noisy_imu: None,
                gave_up: None,
                failed: None,
            }),
        };
        let solution = brant::msgs::solution(&navigator.solution(), NavigationFrame::Local)?;
        for message in [FromVehicle::Status(status), FromVehicle::Solution(solution)] {
            self.adapter.hear_vehicle(now, &message, &mut |_| {});
        }
        Ok(())
    }

    /// A pose comes as the same bytes that `brant poses` sends.
    fn hear(&mut self, now: Micros, (time_s, pose): &Row<7>) -> Result<(), NavError> {
        let [x, y, z, i, j, k, w] = pose.map(AsPrimitive::as_);
        let nothing = [f32::NAN; 21];
        let message = ODOMETRY_DATA {
            time_usec: micros(*time_s)?.0,
            x,
            y,
            z,
            q: [w, i, j, k],
            vx: f32::NAN,
            vy: f32::NAN,
            vz: f32::NAN,
            pose_covariance: nothing,
            velocity_covariance: nothing,
            frame_id: MavFrame::MAV_FRAME_LOCAL_FLU,
            child_frame_id: MavFrame::MAV_FRAME_BODY_FRD,
            ..ODOMETRY_DATA::default()
        };
        let mut frame = MAVLinkV2MessageRaw::new();
        let sender = MavHeader {
            system_id: 1,
            component_id: 197,
            sequence: 0,
        };
        frame.serialize_message(sender, &MavMessage::ODOMETRY(message));
        let mut reader = Reader::new();
        for heard in frame.raw_bytes().iter().filter_map(|byte| reader.push(*byte)) {
            let fixes = &mut self.fixes;
            self.adapter.hear_ground(now, &heard, &mut |output| {
                if let Output::Vehicle(ToVehicle::Outside(fix)) = output {
                    fixes.push(brant::msgs::event(&fix, now, NavigationFrame::Local));
                }
            });
        }
        Ok(())
    }
}

/// The same with z down, for a place with x ahead, y to the left and z up.
#[must_use]
pub(crate) fn z_down(vector: Vector3<f64>) -> Vector3<f64> {
    Vector3::new(vector.x, -vector.y, -vector.z)
}

fn micros(time_s: f64) -> Result<Micros, NavError> {
    Micros::from_seconds(time_s).ok_or(NavError::Invalid { what: "time" })
}

/// What the IMU measured between the two samples.
fn increment(before: &ImuRow, now: &ImuRow) -> Result<ImuIncrement, NavError> {
    let interval = micros(now.time_s)?.since(micros(before.time_s)?);
    let interval = interval.ok_or(NavError::Invalid { what: "time" })?;
    let half = interval.as_seconds() / 2.0;
    let [roll, pitch, yaw] = ((before.rate + now.rate) * half).into();
    let [forward, right, down] = ((before.force + now.force) * half).into();
    Ok(ImuIncrement {
        angle: Vec3::forward_right_down::<angle::radian>(roll, pitch, yaw),
        velocity: Vec3::forward_right_down::<velocity::meter_per_second>(forward, right, down),
        interval,
    })
}

/// The distance to the truth over the time, in centimetres.
pub(crate) fn errors(fitted: &Fitted) -> impl Iterator<Item = (f64, f64)> {
    fitted
        .iter()
        .map(|(time, place, truth)| (*time, meters((place - truth).norm()).get::<centimeter>()))
}

/// The root of the mean square and the largest distance, in centimetres.
#[must_use]
pub(crate) fn sizes(fitted: &Fitted) -> (f64, f64) {
    let count: f64 = fitted.len().as_();
    let square: f64 = errors(fitted).map(|(_, error)| error * error).sum::<f64>() / count;
    (
        square.sqrt(),
        errors(fitted).map(|(_, error)| error).fold(0.0, f64::max),
    )
}

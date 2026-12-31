//! Brant's navigation by the poses of a real visual-inertial odometry program and the IMU of the same recording, against motion
//! capture.
//!
//! The recording is `room1` of the TUM VI benchmark, and the program is Basalt. The guide says how to get both. This takes the folder
//! of the recording and the file with Basalt's poses:
//!
//! ```bash
//! cargo run --release -p brant-examples --example visual_odometry -- dataset-room1_512_16 trajectory.txt
//! ```

use std::error::Error;
use std::fs;
use std::io::{Write, stdout};
use std::path::Path;

use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::setup::{degrees, meters, meters_per_second, start_sigmas};
use brant_examples::{ExampleResult, wants_figure};
use brant_flight::NavigationFrame;
use brant_mavlink::mavlink::dialects::common::{MavFrame, MavMessage, ODOMETRY_DATA};
use brant_mavlink::mavlink::{MAVLinkV2MessageRaw, MavHeader};
use brant_mavlink::{
    Adapter, Direction, OdometryErrors, OdometryOrigin, OdometrySensor, OdometrySettings, OdometryStart, Output,
    Reader, Settings, VehicleKind,
};
use brant_msgs::message::{CommanderStatus, Disarmed, NotReady, Status};
use brant_msgs::{FromVehicle, ToVehicle};
use num_traits::AsPrimitive;
use strapdown::nalgebra::{UnitQuaternion, Vector3};
use strapdown::uom::si::f64::{Acceleration, AngularVelocity};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::uom::si::{acceleration, angle, angular_velocity, length, magnetic_flux_density, velocity};
use strapdown::{
    AccelBiasWalk, AccelNoise, BaroBiasWalk, BlockNoise, Estimator, GyroBiasWalk, GyroNoise, ImuIncrement, InsNoise,
    LocalConfig, LocalNavigator, MagBiasWalk, Micros, NavError, Outcome, Rot, SensorEvent, SensorSample, StartBiases,
    StartSigmas, StartState, TangentPlane, Vec3, WindWalk,
};

/// Basalt has a pose so long after the picture was taken. This is a guess, because its file doesn't say.
const LATENCY: Micros = Micros(50_000);
/// The recording and the poses count from a day in 2018, and the vehicle's clock from this many seconds before the first pose.
const BEFORE: f64 = 1.0;

/// A time in seconds and the numbers that belong to it.
type Row<const COUNT: usize> = (f64, [f64; COUNT]);

/// What was recorded, with all times on the vehicle's clock.
struct Recording {
    /// The angular rate in rad/s and the specific force in m/s^2, along x ahead, y left and z up.
    imu: Vec<Row<6>>,
    /// The place and the turn as x, y, z, w, as Basalt has them.
    poses: Vec<Row<7>>,
    /// Where motion capture saw the IMU, with z up.
    truth: Vec<Row<7>>,
}

/// Reads rows of numbers that are separated by spaces or commas. The times are multiplied by `unit`, and count from `begin`.
fn rows<const COUNT: usize>(path: &Path, unit: f64, begin: f64) -> Result<Vec<Row<COUNT>>, Box<dyn Error>> {
    let text = fs::read_to_string(path).map_err(|error| format!("{}: {error}", path.display()))?;
    let lines = text.lines().filter(|line| !line.starts_with('#') && !line.is_empty());
    lines
        .map(|line| {
            let mut parts = line.split([',', ' ']).map(str::parse::<f64>);
            let time = parts.next().ok_or("an empty line")??;
            let numbers: Vec<f64> = parts.collect::<Result<_, _>>()?;
            let numbers = numbers.try_into().map_err(|_| format!("not {COUNT} numbers: {line}"))?;
            Ok((time * unit - begin, numbers))
        })
        .collect()
}

impl Recording {
    fn read(folder: &Path, poses: &Path) -> Result<Self, Box<dyn Error>> {
        let first: Vec<Row<7>> = rows(poses, 1.0, 0.0)?;
        let begin = first.first().ok_or("there are no poses")?.0 - BEFORE;
        let folder = folder.join("mav0");
        Ok(Self {
            imu: rows(&folder.join("imu0/data.csv"), 1e-9, begin)?,
            poses: rows(poses, 1.0, begin)?,
            truth: rows(&folder.join("mocap0/data.csv"), 1e-9, begin)?,
        })
    }

    /// Where motion capture saw the IMU at this time, with z down. `None` if it didn't.
    fn truth_at(&self, time_s: f64) -> Option<Vector3<f64>> {
        let next = self.truth.partition_point(|(time, _)| *time < time_s);
        let (before, [x, y, z, ..]) = self.truth.get(next.checked_sub(1)?)?;
        let (after, [next_x, next_y, next_z, ..]) = self.truth.get(next)?;
        let share = (time_s - before) / (after - before);
        let place = Vector3::new(*x, *y, *z).lerp(&Vector3::new(*next_x, *next_y, *next_z), share);
        (after - before < 0.05).then(|| z_down(place))
    }
}

fn z_down(vector: Vector3<f64>) -> Vector3<f64> {
    Vector3::new(vector.x, -vector.y, -vector.z)
}

fn micros(time_s: f64) -> Result<Micros, NavError> {
    Micros::from_seconds(time_s).ok_or(NavError::Invalid { what: "time" })
}

/// What `[mavlink.odometry]` says in a config.
const fn settings(drift: f64) -> Settings {
    Settings {
        odometry: Some(OdometrySettings {
            start: Some(OdometryStart {
                position_ned_m: [0.0; 3],
                heading_deg: 0.0,
            }),
            // Basalt sends the pose of the IMU, whose z axis points up.
            sensor: OdometrySensor {
                x_axis: Direction::Ahead,
                z_axis: Direction::Up,
                ..OdometrySensor::AT_THE_VEHICLE
            },
            errors: OdometryErrors {
                position_m: Some(0.05),
                attitude_deg: Some(2.0),
                drift,
                ..OdometryErrors::STATED
            },
            ..OdometrySettings::new(OdometryOrigin::Local)
        }),
        ..Settings::new(VehicleKind::Multirotor)
    }
}

/// The MAVLink side of a vehicle that isn't armed.
struct Link {
    adapter: Adapter,
    fixes: Vec<SensorEvent>,
}

impl Link {
    fn new(drift: f64) -> Result<Self, Box<dyn Error>> {
        Ok(Self {
            adapter: Adapter::new(settings(drift))?,
            fixes: Vec::new(),
        })
    }

    /// The vehicle tells its clock.
    fn tell_time(&mut self, now: Micros) {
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
        self.adapter
            .hear_vehicle(now, &FromVehicle::Status(status), &mut |_| {});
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
                    fixes.push(fix.to_event(now, NavigationFrame::Local));
                }
            });
        }
        Ok(())
    }
}

/// The noise that TU Munich gives for this IMU.
fn noise() -> InsNoise {
    InsNoise {
        accel: AccelNoise::per_root_hertz::<acceleration::meter_per_second_squared>(0.0028),
        gyro: GyroNoise::per_root_hertz::<angular_velocity::radian_per_second>(1.6e-4),
        accel_bias: AccelBiasWalk::per_root_second::<acceleration::meter_per_second_squared>(8.6e-4),
        gyro_bias: GyroBiasWalk::per_root_second::<angular_velocity::radian_per_second>(2.2e-5),
        baro_bias: BaroBiasWalk::per_root_hour::<length::meter>(0.0),
        mag_bias: MagBiasWalk::per_root_hour::<magnetic_flux_density::microtesla>(0.0),
        wind: WindWalk::LIGHT_TURBULENCE,
        blocks: BlockNoise::DEFAULT,
    }
}

/// At the origin, with x to the north, and leaning as gravity says.
fn start(time: Micros, force_frd: &Vector3<f64>) -> StartState {
    let up = -force_frd;
    let roll = up.y.atan2(up.z);
    let pitch = (-up.x).atan2(up.y.hypot(up.z));
    let room = TangentPlane::local();
    StartState {
        time,
        position: room.to_ecef(&Vec3::zeros()),
        velocity: Vec3::zeros(),
        attitude: room.axes() * Rot::from_raw(UnitQuaternion::from_euler_angles(roll, pitch, 0.0)),
        biases: StartBiases::default(),
        sigmas: StartSigmas {
            position: meters(0.1),
            velocity: meters_per_second(0.3),
            tilt: degrees(5.0),
            heading: degrees(5.0),
            // Nobody has calibrated it.
            accel_bias: Acceleration::new::<acceleration::meter_per_second_squared>(0.3),
            gyro_bias: AngularVelocity::new::<angular_velocity::radian_per_second>(0.02),
            ..start_sigmas()
        },
    }
}

fn increment(before: &Row<6>, now: &Row<6>) -> Result<ImuIncrement, NavError> {
    let interval = micros(now.0)?
        .since(micros(before.0)?)
        .ok_or(NavError::Invalid { what: "time" })?;
    // What the IMU measured on average between the two samples, along the vehicle's axes.
    let over = |[x, y, z]: [f64; 3], [next_x, next_y, next_z]: [f64; 3]| {
        let [x, y, z] = [
            f64::midpoint(x, next_x),
            f64::midpoint(y, next_y),
            f64::midpoint(z, next_z),
        ];
        [x, -y, -z].map(|mean| mean * interval.as_seconds())
    };
    let ([turn_x, turn_y, turn_z, x, y, z], [next_turn_x, next_turn_y, next_turn_z, next_x, next_y, next_z]) =
        (before.1, now.1);
    let [roll, pitch, yaw] = over([turn_x, turn_y, turn_z], [next_turn_x, next_turn_y, next_turn_z]);
    let [forward, right, down] = over([x, y, z], [next_x, next_y, next_z]);
    Ok(ImuIncrement {
        angle: Vec3::forward_right_down::<angle::radian>(roll, pitch, yaw),
        velocity: Vec3::forward_right_down::<velocity::meter_per_second>(forward, right, down),
        interval,
    })
}

/// Where a vehicle was, in metres north, east and down.
type Track = Vec<(f64, Vector3<f64>)>;

/// A track that is fitted to motion capture: the time, the place, and where it truly was.
type Fitted = Vec<(f64, Vector3<f64>, Vector3<f64>)>;

struct Navigation {
    track: Track,
    /// How many positions and headings came of the poses, and how many of them the navigation didn't believe.
    fixes: usize,
    rejected: usize,
}

/// Moves the recorded IMU through the navigation, and the poses too, each when it would have come.
fn navigate(recording: &Recording, drift: f64) -> Result<Navigation, Box<dyn Error>> {
    let mut link = Link::new(drift)?;
    let mut poses = recording.poses.iter().peekable();
    let [first, ..] = &recording.imu[..] else {
        return Err("there is no IMU".into());
    };
    let [_, _, _, x, y, z] = first.1;
    let start = start(micros(first.0)?, &z_down(Vector3::new(x, y, z)));
    let mut navigator = LocalNavigator::new(LocalConfig::new(noise()), start)?;
    let room = TangentPlane::local();
    let (mut track, mut fixes, mut rejected) = (Vec::new(), 0_usize, 0_usize);
    for (before, sample) in recording.imu.iter().zip(recording.imu.iter().skip(1)) {
        let now = micros(sample.0)?;
        link.tell_time(now);
        while let Some(pose) = poses.next_if(|(time, _)| time + LATENCY.as_seconds() <= sample.0) {
            link.hear(now, pose)?;
        }
        let imu = SensorEvent {
            measured_at: now,
            available_at: now,
            sample: SensorSample::Imu(increment(before, sample)?),
        };
        for event in std::iter::once(imu).chain(link.fixes.drain(..)) {
            navigator.handle(&event, &mut |report| {
                fixes = fixes.saturating_add(1);
                rejected = rejected.saturating_add(usize::from(report.outcome != Outcome::Accepted));
            })?;
        }
        let place = room.to_local(&navigator.solution().position).get::<meter>();
        track.push((sample.0, place));
    }
    Ok(Navigation { track, fixes, rejected })
}

/// The track, turned about the vertical and moved so that it fits best to motion capture, beside what motion capture saw.
fn fit(track: &Track, recording: &Recording) -> Fitted {
    let pairs: Vec<_> = track
        .iter()
        .filter_map(|(time, place)| Some((*time, *place, recording.truth_at(*time)?)))
        .collect();
    let count: f64 = pairs.len().as_();
    let middle = pairs.iter().map(|(_, place, _)| place).sum::<Vector3<f64>>() / count;
    let true_middle = pairs.iter().map(|(_, _, truth)| truth).sum::<Vector3<f64>>() / count;
    let (mut along, mut across) = (0.0, 0.0);
    for (_, place, truth) in &pairs {
        let (place, truth) = (place - middle, truth - true_middle);
        along += place.x * truth.x + place.y * truth.y;
        across += place.x * truth.y - place.y * truth.x;
    }
    let turn = UnitQuaternion::from_euler_angles(0.0, 0.0, across.atan2(along));
    pairs
        .into_iter()
        .map(|(time, place, truth)| (time, turn * (place - middle) + true_middle, truth))
        .collect()
}

/// The root of the mean square and the largest distance, in centimetres.
fn sizes(fitted: &Fitted) -> (f64, f64) {
    let off = |(_, place, truth): &(f64, Vector3<f64>, Vector3<f64>)| (place - truth).norm();
    let count: f64 = fitted.len().as_();
    let square: f64 = fitted.iter().map(|row| off(row).powi(2)).sum::<f64>() / count;
    let worst = fitted.iter().map(off).fold(0.0, f64::max);
    let centimetres = |length| meters(length).get::<centimeter>();
    (centimetres(square.sqrt()), centimetres(worst))
}

/// The distance to motion capture over the time.
fn draw(basalt: &Fitted, brant: &Fitted) -> std::io::Result<std::path::PathBuf> {
    let off = |(time, place, truth): &(f64, Vector3<f64>, Vector3<f64>)| {
        (time - BEFORE, meters((place - truth).norm()).get::<centimeter>())
    };
    Figure::new("time (s)", "distance to motion capture (cm)")
        .legend(Corner::UpperLeft)
        .line("Basalt", Color::Orange, basalt.iter().map(off))
        // The IMU has 200 samples a second.
        .line("Brant", Color::Blue, brant.iter().step_by(10).map(off))
        .save("visual_odometry")
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let mut paths = std::env::args().skip(1).filter(|argument| argument != "--figure");
    let (Some(folder), Some(poses)) = (paths.next(), paths.next()) else {
        writeln!(
            out,
            "say where the recording and Basalt's poses are, such as dataset-room1_512_16 trajectory.txt"
        )?;
        return Ok(());
    };
    let recording = Recording::read(folder.as_ref(), poses.as_ref())?;
    let poses = recording.poses.iter();
    let basalt: Track = poses
        .map(|(time, [x, y, z, ..])| (*time, z_down(Vector3::new(*x, *y, *z))))
        .collect();
    let basalt = fit(&basalt, &recording);
    let brant = navigate(&recording, 0.0)?;
    let cautious = navigate(&recording, 0.01)?;
    let (brant_fitted, cautious_fitted) = (fit(&brant.track, &recording), fit(&cautious.track, &recording));

    let Navigation { fixes, rejected, .. } = brant;
    writeln!(out, "{fixes} positions and headings, {rejected} of them rejected")?;
    writeln!(out, "how far off, in centimetres:     RMS  worst")?;
    for (name, fitted) in [
        ("Basalt", &basalt),
        ("Brant", &brant_fitted),
        ("Brant, told of 1 % drift", &cautious_fitted),
    ] {
        let (typical, worst) = sizes(fitted);
        writeln!(out, "  {name:28}{typical:6.1}{worst:7.1}")?;
    }
    if wants_figure() {
        writeln!(out, "wrote {}", draw(&basalt, &brant_fitted)?.display())?;
    }
    Ok(())
}

//! Brant's navigation by the poses of a real lidar odometry program and the IMU of the same recording, against GNSS that was worked out
//! afterwards.
//!
//! The recording is a minute of the Boreas data set, and the program is KISS-ICP, which has no IMU. The guide says how to get both.
//! This takes the folder of the recording and the file with the poses:
//!
//! ```bash
//! cargo run --release -p brant-examples --example lidar_odometry -- boreas trajectory.txt
//! ```

use std::error::Error;
use std::io::{Write, stdout};
use std::path::Path;

use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::recorded::{ImuRow, Recording, Row, Trial, Turn, errors, rows, sizes};
use brant_examples::setup::{degrees, meters, meters_per_second, start_sigmas};
use brant_examples::{ExampleResult, wants_figure};
use brant_mavlink::{Direction, OdometryErrors, OdometryOrigin, OdometrySensor, OdometrySettings, OdometryStart};
use strapdown::nalgebra::Vector3;
use strapdown::uom::si::f64::{Acceleration, AngularVelocity};
use strapdown::uom::si::{acceleration, angular_velocity, length, magnetic_flux_density};
use strapdown::{
    AccelBiasWalk, AccelNoise, BaroBiasWalk, BlockNoise, GyroBiasWalk, GyroNoise, InsNoise, MagBiasWalk, StartSigmas,
    WindWalk,
};

/// The recording counts from a day long ago, and the vehicle's clock from this many seconds before the first pose.
const BEFORE: f64 = 5.0;
/// KISS-ICP gives the pose at the end of a scan. The time of a scan in this recording is its middle.
const HALF_A_SCAN: f64 = 0.05;

/// Reads the recording of the University of Toronto. The x axis of its IMU points back, y to the left and z down.
fn read(folder: &Path, poses: &Path) -> Result<Recording, Box<dyn Error>> {
    let poses: Vec<Row<7>> = rows(poses, 1.0, 0.0)?;
    let (Some(first), Some(last)) = (poses.first(), poses.last()) else {
        return Err("there are no poses".into());
    };
    let (begin, end) = (first.0 - BEFORE, last.0);
    let folder = folder.join("applanix");
    let imu: Vec<Row<6>> = rows(&folder.join("imu_raw.csv"), 1.0, begin)?;
    let truth: Vec<Row<3>> = rows(&folder.join("lidar_poses.csv"), 1e-6, begin)?;
    let is_wanted = |time: f64| (0.0..=end - begin).contains(&time);
    let imu = imu.into_iter().filter(|(time, _)| is_wanted(*time));
    let imu = imu.map(|(time_s, [turn_z, turn_y, turn_x, z, y, x])| ImuRow {
        time_s,
        rate: Vector3::new(-turn_x, -turn_y, turn_z),
        force: Vector3::new(-x, -y, z),
    });
    // East, north and up.
    let truth = truth
        .into_iter()
        .map(|(time, [east, north, up])| (time, Vector3::new(north, east, -up)));
    Ok(Recording {
        imu: imu.collect(),
        poses: poses.into_iter().map(|(time, pose)| (time - begin, pose)).collect(),
        truth: truth.collect(),
    })
}

/// What `[mavlink.odometry]` says in a config.
const fn odometry(later_s: f64) -> OdometrySettings {
    OdometrySettings {
        start: Some(OdometryStart {
            position_ned_m: [0.0; 3],
            heading_deg: 0.0,
        }),
        // By the calibration of the recording, the x axis of the lidar points 47.4 degrees to the right of the nose of the car.
        sensor: OdometrySensor {
            position_frd_m: [0.0, 0.0, -0.13],
            x_axis: Direction::Ahead,
            z_axis: Direction::Up,
            turned_deg: [0.0, 0.0, 47.4],
        },
        errors: OdometryErrors {
            position_m: Some(0.05),
            attitude_deg: Some(1.0),
            ..OdometryErrors::STATED
        },
        is_level: false,
        later_s,
        ..OdometrySettings::new(OdometryOrigin::Local)
    }
}

/// The noise with the engine running, as a guess from the first seconds.
fn noise() -> InsNoise {
    InsNoise {
        accel: AccelNoise::per_root_hertz::<acceleration::meter_per_second_squared>(0.02),
        gyro: GyroNoise::per_root_hertz::<angular_velocity::radian_per_second>(4e-4),
        accel_bias: AccelBiasWalk::per_root_second::<acceleration::meter_per_second_squared>(1e-3),
        gyro_bias: GyroBiasWalk::per_root_second::<angular_velocity::radian_per_second>(1e-5),
        baro_bias: BaroBiasWalk::per_root_hour::<length::meter>(0.0),
        mag_bias: MagBiasWalk::per_root_hour::<magnetic_flux_density::microtesla>(0.0),
        wind: WindWalk::LIGHT_TURBULENCE,
        blocks: BlockNoise::DEFAULT,
    }
}

fn trial(odometry: OdometrySettings) -> Trial {
    Trial {
        odometry,
        // This is a guess, because the file with the poses doesn't say.
        latency_s: 0.15,
        noise: noise(),
        sigmas: StartSigmas {
            position: meters(0.1),
            velocity: meters_per_second(0.05),
            tilt: degrees(1.0),
            heading: degrees(1.0),
            accel_bias: Acceleration::new::<acceleration::meter_per_second_squared>(0.1),
            gyro_bias: AngularVelocity::new::<angular_velocity::radian_per_second>(2e-3),
            ..start_sigmas()
        },
        at_rest_s: 4.0,
    }
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let mut paths = std::env::args().skip(1).filter(|argument| argument != "--figure");
    let (Some(folder), Some(poses)) = (paths.next(), paths.next()) else {
        writeln!(
            out,
            "say where the recording and KISS-ICP's poses are, such as boreas trajectory.txt"
        )?;
        return Ok(());
    };
    let recording = read(folder.as_ref(), poses.as_ref())?;
    let kiss = recording.fit(&recording.track_of_poses(HALF_A_SCAN), Turn::Any);
    let brant = recording.navigate(&trial(odometry(HALF_A_SCAN)))?;
    let unshifted = recording.navigate(&trial(odometry(0.0)))?;
    let (fitted, unshifted) = (
        recording.fit(&brant.track, Turn::Heading),
        recording.fit(&unshifted.track, Turn::Heading),
    );
    writeln!(
        out,
        "{} positions and headings, {} of them rejected",
        brant.fixes, brant.rejected
    )?;
    writeln!(out, "how far off, in centimetres:         RMS  worst")?;
    for (name, fitted) in [
        ("KISS-ICP", &kiss),
        ("Brant", &fitted),
        ("Brant, with the times as they are", &unshifted),
    ] {
        let (typical, worst) = sizes(fitted);
        writeln!(out, "  {name:33}{typical:6.1}{worst:7.1}")?;
    }
    if wants_figure() {
        let since_first = |(time, error)| (time - BEFORE, error);
        let figure = Figure::new("time (s)", "distance to the reference (cm)")
            .legend(Corner::UpperLeft)
            .line("KISS-ICP", Color::Orange, errors(&kiss).map(since_first))
            .line("Brant", Color::Blue, errors(&fitted).step_by(10).map(since_first));
        writeln!(out, "wrote {}", figure.save("lidar_odometry")?.display())?;
    }
    Ok(())
}

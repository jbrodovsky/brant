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
use std::io::{Write, stdout};
use std::path::Path;

use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::recorded::{ImuRow, Recording, Row, Trial, Turn, errors, rows, sizes, z_down};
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
const BEFORE: f64 = 1.0;

/// Reads the recording of TU Munich. Its axes are x ahead, y to the left and z up.
fn read(folder: &Path, poses: &Path) -> Result<Recording, Box<dyn Error>> {
    let first: Vec<Row<7>> = rows(poses, 1.0, 0.0)?;
    let begin = first.first().ok_or("there are no poses")?.0 - BEFORE;
    let folder = folder.join("mav0");
    let imu: Vec<Row<6>> = rows(&folder.join("imu0/data.csv"), 1e-9, begin)?;
    let truth: Vec<Row<3>> = rows(&folder.join("mocap0/data.csv"), 1e-9, begin)?;
    let imu = imu
        .into_iter()
        .map(|(time_s, [turn_x, turn_y, turn_z, x, y, z])| ImuRow {
            time_s,
            rate: z_down(Vector3::new(turn_x, turn_y, turn_z)),
            force: z_down(Vector3::new(x, y, z)),
        });
    let truth = truth
        .into_iter()
        .map(|(time, place)| (time, z_down(Vector3::from(place))));
    Ok(Recording {
        imu: imu.collect(),
        poses: rows(poses, 1.0, begin)?,
        truth: truth.collect(),
    })
}

/// What `[mavlink.odometry]` says in a config.
const fn odometry(drift: f64) -> OdometrySettings {
    OdometrySettings {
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

fn trial(odometry: OdometrySettings) -> Trial {
    Trial {
        odometry,
        // This is a guess, because the file with the poses doesn't say.
        latency_s: 0.05,
        noise: noise(),
        sigmas: StartSigmas {
            position: meters(0.1),
            velocity: meters_per_second(0.3),
            tilt: degrees(5.0),
            heading: degrees(5.0),
            accel_bias: Acceleration::new::<acceleration::meter_per_second_squared>(0.3),
            gyro_bias: AngularVelocity::new::<angular_velocity::radian_per_second>(0.02),
            ..start_sigmas()
        },
        at_rest_s: 0.0,
    }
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
    let recording = read(folder.as_ref(), poses.as_ref())?;
    let basalt = recording.fit(&recording.track_of_poses(0.0), Turn::Heading);
    let brant = recording.navigate(&trial(odometry(0.0)))?;
    let cautious = recording.navigate(&trial(odometry(0.01)))?;
    let (fitted, cautious) = (
        recording.fit(&brant.track, Turn::Heading),
        recording.fit(&cautious.track, Turn::Heading),
    );
    writeln!(
        out,
        "{} positions and headings, {} of them rejected",
        brant.fixes, brant.rejected
    )?;
    writeln!(out, "how far off, in centimetres:     RMS  worst")?;
    for (name, fitted) in [
        ("Basalt", &basalt),
        ("Brant", &fitted),
        ("Brant, told of 1 % drift", &cautious),
    ] {
        let (typical, worst) = sizes(fitted);
        writeln!(out, "  {name:28}{typical:6.1}{worst:7.1}")?;
    }
    if wants_figure() {
        let since_first = |(time, error)| (time - BEFORE, error);
        let figure = Figure::new("time (s)", "distance to motion capture (cm)")
            .legend(Corner::UpperLeft)
            .line("Basalt", Color::Orange, errors(&basalt).map(since_first))
            // The IMU has 200 samples a second.
            .line("Brant", Color::Blue, errors(&fitted).step_by(10).map(since_first));
        writeln!(out, "wrote {}", figure.save("visual_odometry")?.display())?;
    }
    Ok(())
}

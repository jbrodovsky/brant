//! Reads a log of Brant whose vehicle was nowhere on the Earth, and the same flight on it.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::fs::{self, File};
use std::path::{Path, PathBuf};

use brant::logs::{ConvertError, Flight, convert, read_flight, read_runs};
use strapdown::uom::si::angle::{degree, radian};
use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, MagneticFluxDensity, Velocity};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::{
    Covariance, Geodetic, LatitudeLongitude, Micros, NavSolution, RollPitchHeading, Rot, StartBiases, StartSigmas,
    StartState, TangentPlane, Vec3,
};
use strapdown_cli::log::{LogItem, LogWriter};
use strapdown_physics::VehicleId;

/// How the vehicle moves, in m/s: to the north, a little to the east, and up.
const VELOCITY: [f64; 3] = [2.0, 0.5, -1.0];

/// Where it is after so many seconds. It begins 3 m north, 4 m west and 1 m up of the origin.
fn solution(plane: &TangentPlane, seconds: u32) -> NavSolution {
    let [north, east, down] = VELOCITY;
    let time = f64::from(seconds);
    let place = Vec3::north_east_down::<meter>(
        north.mul_add(time, 3.0),
        east.mul_add(time, -4.0),
        down.mul_add(time, -1.0),
    );
    NavSolution {
        time: Micros(u64::from(seconds) * 1_000_000),
        position: plane.to_ecef(&place),
        velocity: plane.axes() * Vec3::north_east_down::<meter_per_second>(north, east, down),
        attitude: plane.axes() * Rot::from_roll_pitch_heading(RollPitchHeading::default()),
        accel_bias: Vec3::zeros(),
        gyro_bias: Vec3::zeros(),
        position_covariance: Covariance::from_standard_deviations::<meter>([0.1; 3]),
        velocity_covariance: Covariance::from_standard_deviations::<meter_per_second>([0.1; 3]),
        attitude_covariance: Covariance::from_standard_deviations::<radian>([0.01; 3]),
    }
}

/// The log of 20 s on this plane.
fn log(name: &str, plane: &TangentPlane) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("local");
    fs::create_dir_all(&folder).unwrap();
    let path = folder.join(name);
    let file = File::create(&path).unwrap();
    let mut log = if plane.is_local() {
        LogWriter::start_local(&path, file).unwrap()
    } else {
        LogWriter::start(&path, file).unwrap()
    };
    let begin = solution(plane, 0);
    let start = StartState {
        time: begin.time,
        position: begin.position,
        velocity: begin.velocity,
        attitude: begin.attitude,
        biases: StartBiases::default(),
        sigmas: StartSigmas {
            position: Length::new::<meter>(0.1),
            velocity: Velocity::new::<meter_per_second>(0.1),
            tilt: Angle::new::<degree>(1.0),
            heading: Angle::new::<degree>(1.0),
            accel_bias: Acceleration::default(),
            gyro_bias: AngularVelocity::default(),
            baro_bias: Length::default(),
            mag_bias: MagneticFluxDensity::default(),
        },
    };
    log.write(VehicleId(0), &LogItem::Start(start)).unwrap();
    for seconds in 0..=20 {
        let name = "ekf".to_owned();
        let solution = solution(plane, seconds);
        log.write(VehicleId(0), &LogItem::Solution { name, solution }).unwrap();
    }
    log.finish().unwrap();
    path
}

fn check(flight: &Flight) {
    for (series, expected) in flight.velocity.iter().zip(VELOCITY) {
        assert_eq!(series.numbers().len(), 21);
        assert!(
            series.numbers().iter().all(|speed| (speed - expected).abs() < 1e-4),
            "{series:?}"
        );
    }
    for (time, height) in flight.height.points() {
        assert!((height - time).abs() < 1e-3, "{height} m after {time} s");
    }
    assert!((flight.airborne.as_ref().unwrap()[0].duration() - 20.0).abs() < 1e-9);
}

#[test]
fn heights_and_velocities_are_those_of_the_frame_of_the_log() {
    let place = LatitudeLongitude {
        latitude: Angle::new::<degree>(45.0),
        longitude: Angle::new::<degree>(10.0),
    };
    let on_the_earth = TangentPlane::new(Geodetic::new(place, Length::new::<meter>(250.0)).unwrap());
    for (name, plane) in [("geodetic.mcap", on_the_earth), ("local.mcap", TangentPlane::local())] {
        let path = log(name, &plane);
        let flight = read_flight(&path).unwrap();
        assert_eq!(flight.is_local, plane.is_local(), "{name}");
        check(&flight);
        let runs = read_runs(&path, None).unwrap();
        assert_eq!(
            runs.iter().map(|run| run.is_local).collect::<Vec<_>>(),
            [plane.is_local()],
            "{name}"
        );
    }
}

#[test]
fn a_local_log_is_not_called_one_for_a_replay() {
    let path = log("converted.mcap", &TangentPlane::local());
    let refused = convert(&path, &path.with_extension("again.mcap"), None).unwrap_err();
    assert!(matches!(refused, ConvertError::LocalLog(_)), "{refused}");
    assert!(refused.to_string().contains("nowhere on the Earth"), "{refused}");
}

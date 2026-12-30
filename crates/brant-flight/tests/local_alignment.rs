//! How a vehicle starts in a frame that is nowhere on the Earth.
//!
//! The sensors are made up here: an IMU without noise but with a bias, and sources that say what the test wants. **No test
//! needs a place on the Earth** but the one that compares with an [`Alignment`].

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use brant_flight::orientate::vehicle::path::LineOfSight;
use brant_flight::{
    Commander, CommanderConfig, CommanderStatus, DifferentialRobot, DifferentialRobotManoeuvres,
    DifferentialRobotPilot, DifferentialRobotProperties, Disarmed, LocalAlignment, LocalAlignmentConfig, LocalPose,
    NavigationFrame, OutsideLimits, PathFollower, PositionSource, SourceRanking, TurnToHeading, lost_limits,
};
use rand_chacha::ChaCha8Rng;
use rand_core::SeedableRng;
use rand_distr::{Distribution, StandardNormal};
use strapdown::nalgebra::{Matrix3, Vector3};
use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, MagneticFluxDensity, Time, Velocity};
use strapdown::uom::si::{acceleration, angle, angular_velocity, length, magnetic_flux_density, time, velocity};
use strapdown::{
    AccelBiasWalk, AccelNoise, Aligner, Alignment, AlignmentConfig, BaroBiasWalk, BiasSigmas, Body, Covariance,
    DifferentialDrive, Estimator, FixVelocity, Geodetic, GnssFix, GyroBiasWalk, GyroNoise, HeadingFix, HeadingOrigin,
    HiddenMovement, ImuIncrement, InsConfig, InsNoise, LatitudeLongitude, Ltp, MagBiasWalk, Micros, Missing, NavError,
    NavSolution, PlanarConfig, PlanarNavigator, PlanarPose, PlanarStart, PositionFix, PositionOrigin, RollPitchHeading,
    Rot, SensorEvent, SensorProblem, SensorSample, SourceId, StartState, StatedHeading, TangentPlane, Vec3, WheelRates,
    WindWalk, earth_rate, gravity,
};

const G: f64 = 9.806_65;
const SAMPLE: Micros = Micros(10_000);
const CAPTURE: SourceId = SourceId(3);
const TAGS: SourceId = SourceId(4);

fn meters(number: f64) -> Length {
    Length::new::<length::meter>(number)
}

fn degrees(number: f64) -> Angle {
    Angle::new::<angle::degree>(number)
}

fn at(seconds: f64) -> Micros {
    Micros::from_seconds(seconds).unwrap()
}

fn noise() -> InsNoise {
    InsNoise {
        accel: AccelNoise::from_si(1e-2),
        gyro: GyroNoise::from_si(1e-3),
        accel_bias: AccelBiasWalk::from_si(1e-4),
        gyro_bias: GyroBiasWalk::from_si(1e-6),
        baro_bias: BaroBiasWalk::from_si(0.1),
        mag_bias: MagBiasWalk::from_si(0.0),
        wind: WindWalk::LIGHT_TURBULENCE,
        blocks: strapdown::BlockNoise::DEFAULT,
    }
}

fn biases() -> BiasSigmas {
    BiasSigmas {
        accel: Acceleration::new::<acceleration::meter_per_second_squared>(0.03),
        gyro: AngularVelocity::new::<angular_velocity::radian_per_second>(1e-3),
        baro: meters(100.0),
        mag: MagneticFluxDensity::new::<magnetic_flux_density::microtesla>(1.0),
    }
}

/// Somewhere in a room, pointing to the south-east.
fn assigned() -> LocalPose {
    LocalPose {
        position: Vec3::north_east_down::<length::meter>(3.0, -4.0, -1.5),
        heading: degrees(130.0),
        position_sigma: meters(0.05),
        heading_sigma: degrees(2.0),
    }
}

fn planar(pose: LocalPose) -> LocalAlignment {
    LocalAlignment::new(LocalAlignmentConfig::planar(pose)).unwrap()
}

fn spatial(pose: LocalPose) -> LocalAlignment {
    LocalAlignment::new(LocalAlignmentConfig::spatial(pose, &noise(), biases())).unwrap()
}

/// What an IMU reads, in SI units.
#[derive(Clone, Copy)]
struct Reading {
    force: Vector3<f64>,
    rate: Vector3<f64>,
}

const GYRO_BIAS: Vector3<f64> = Vector3::new(1e-3, -2e-3, 1.5e-3);

/// At rest, leaning by `roll` and `pitch` in degrees.
fn leaning(roll: f64, pitch: f64) -> Reading {
    let attitude = Rot::<Body, Ltp>::from_roll_pitch_heading(RollPitchHeading {
        roll: degrees(roll),
        pitch: degrees(pitch),
        ..RollPitchHeading::default()
    });
    Reading {
        force: attitude.inverse().raw() * Vector3::new(0.0, 0.0, -G),
        rate: GYRO_BIAS,
    }
}

fn event(measured_at: Micros, sample: SensorSample) -> SensorEvent {
    SensorEvent {
        measured_at,
        available_at: measured_at,
        sample,
    }
}

fn increment(reading: Reading) -> SensorSample {
    let seconds = SAMPLE.as_seconds();
    SensorSample::Imu(ImuIncrement {
        angle: Vec3::from_si(reading.rate * seconds),
        velocity: Vec3::from_si(reading.force * seconds),
        interval: SAMPLE,
    })
}

/// A position that is good to `sigma`, both in metres.
fn position(source: SourceId, place: [f64; 3], sigma: f64) -> SensorSample {
    SensorSample::Position(PositionFix {
        source,
        position: Vec3::from_si(Vector3::from(place)),
        covariance: Covariance::from_standard_deviations::<length::meter>([sigma; 3]),
        lever_arm: Vec3::zeros(),
        is_reference: false,
    })
}

/// A heading that is good to `sigma`, both in degrees.
fn heading(source: SourceId, heading: f64, sigma: f64) -> SensorSample {
    SensorSample::Heading(HeadingFix {
        source,
        heading: degrees(heading),
        sigma: degrees(sigma),
    })
}

/// A vehicle whose alignment is given an IMU, and other samples ten times a second.
struct Bench<A> {
    alignment: A,
    now: Micros,
}

impl<A: Aligner> Bench<A> {
    const fn new(alignment: A) -> Self {
        Self {
            alignment,
            now: Micros(0),
        }
    }

    /// The IMU reads `reading` for so many `seconds`, and `others` come beside it.
    fn hold(&mut self, reading: Reading, seconds: f64, others: &[SensorSample]) {
        let end = Micros(self.now.0.saturating_add(at(seconds).0));
        while self.now < end {
            self.now = Micros(self.now.0.saturating_add(SAMPLE.0));
            self.alignment.handle(&event(self.now, increment(reading))).unwrap();
            self.hear(others);
        }
    }

    /// The same without an IMU.
    fn wait(&mut self, seconds: f64, others: &[SensorSample]) {
        let end = Micros(self.now.0.saturating_add(at(seconds).0));
        while self.now < end {
            self.now = Micros(self.now.0.saturating_add(SAMPLE.0));
            self.hear(others);
        }
    }

    fn hear(&mut self, others: &[SensorSample]) {
        if self.now.0.is_multiple_of(100_000) {
            for sample in others {
                self.alignment.handle(&event(self.now, *sample)).unwrap();
            }
        }
    }

    fn start(&self) -> StartState {
        *self
            .alignment
            .start(self.now)
            .unwrap_or_else(|missing| panic!("{missing}"))
            .as_ref()
    }

    fn missing(&self) -> Vec<Missing> {
        self.alignment.start(self.now).err().unwrap().reasons().collect()
    }

    fn says(&self) -> String {
        self.alignment.start(self.now).err().unwrap().to_string()
    }
}

/// The angles of a start in a local frame, in degrees.
fn angles(start: &StartState) -> [f64; 3] {
    let to_plane = TangentPlane::local().axes().inverse();
    let angles = (to_plane * start.attitude).roll_pitch_heading();
    [angles.roll, angles.pitch, angles.heading].map(|angle| angle.get::<angle::degree>())
}

#[track_caller]
fn assert_near(found: impl IntoIterator<Item = f64>, expected: impl IntoIterator<Item = f64>, tolerance: f64) {
    for (found, expected) in found.into_iter().zip(expected) {
        assert!((found - expected).abs() <= tolerance, "{found} is not {expected}");
    }
}

#[test]
fn on_a_plane_it_is_ready_at_once_at_zero() {
    let start = planar(LocalPose::default()).start(at(7.0)).unwrap();
    assert_eq!(start.time, at(7.0));
    assert_eq!(start.position, Vec3::zeros());
    assert_eq!(start.velocity, Vec3::zeros());
    assert_near(angles(&start), [0.0; 3], 1e-12);
    // An unscented filter can't start from a deviation of zero.
    assert!(start.sigmas.position > Length::default() && start.sigmas.heading > Angle::default());
}

#[test]
fn on_a_plane_it_starts_at_the_assigned_pose() {
    let start = planar(assigned()).start(Micros(0)).unwrap();
    assert_near(start.position.si().iter().copied(), [3.0, -4.0, -1.5], 0.0);
    assert_near(angles(&start), [0.0, 0.0, 130.0], 1e-9);
    assert_eq!(start.sigmas.position, assigned().position_sigma);
    assert_eq!(start.sigmas.heading, assigned().heading_sigma);
}

/// It has no use for one, whatever that says.
#[test]
fn on_a_plane_the_imu_does_not_matter() {
    let mut bench = Bench::new(planar(assigned()));
    let turning = Reading {
        rate: Vector3::new(0.0, 0.0, 1.0),
        ..leaning(10.0, 0.0)
    };
    bench.hold(turning, 1.0, &[]);
    let gap = SensorSample::ImuGap { until: at(2.0) };
    bench.alignment.handle(&event(at(2.0), gap)).unwrap();
    let start = bench.alignment.start(at(60.0)).unwrap();
    assert_eq!(start.time, at(60.0));
    assert_near(angles(&start), [0.0, 0.0, 130.0], 1e-9);
}

#[test]
fn on_a_slope_it_finds_the_tilt_and_the_bias_of_the_gyroscope() {
    let mut bench = Bench::new(spatial(assigned()));
    bench.hold(leaning(5.0, -12.0), 12.5, &[]);
    let start = bench.start();
    assert_eq!(start.time, bench.now);
    assert_near(angles(&start), [5.0, -12.0, 130.0], 1e-9);
    assert_near(start.position.si().iter().copied(), [3.0, -4.0, -1.5], 0.0);
    // The Earth's rate is no matter of a local frame, so all of what the gyroscope reads is its bias.
    assert_near(start.biases.gyro.si().iter().copied(), GYRO_BIAS.iter().copied(), 1e-12);
    // The accelerometer's bias over gravity. The noise adds 3.2e-3 m/s^2.
    let tilt = 0.03_f64.hypot(1e-2 / 10.0_f64.sqrt()) / G;
    assert_near([start.sigmas.tilt.get::<angle::radian>()], [tilt], 0.02 * tilt);
    let bias = 1e-3 / 10.0_f64.sqrt();
    assert_near([start.sigmas.gyro_bias.value], [bias], 0.05 * bias);
    assert_eq!(start.sigmas.accel_bias, biases().accel);
    assert_eq!(start.sigmas.baro_bias, biases().baro);
}

#[test]
fn at_rest_in_three_dimensions_it_takes_twelve_seconds_and_says_so() {
    let mut bench = Bench::new(spatial(LocalPose::default()));
    assert_eq!(bench.says(), "there aren't 2 s of IMU data yet");
    bench.hold(leaning(0.0, 0.0), 1.0, &[]);
    assert_eq!(bench.missing(), [Missing::ImuData]);
    bench.hold(leaning(0.0, 0.0), 6.0, &[]);
    assert_eq!(bench.says(), "the vehicle has stood for only 5 s, and has to for 10 s");
    bench.hold(leaning(0.0, 0.0), 5.1, &[]);
    assert_eq!(bench.start().position, Vec3::zeros());
}

#[test]
fn it_does_not_start_while_it_moves() {
    let mut bench = Bench::new(spatial(assigned()));
    bench.hold(leaning(0.0, 0.0), 13.0, &[]);
    bench.start();
    let turning = Reading {
        rate: Vector3::new(0.0, 0.0, 0.2),
        ..leaning(0.0, 0.0)
    };
    bench.hold(turning, 0.5, &[]);
    assert!(matches!(bench.missing()[..], [Missing::Moving(_)]), "{}", bench.says());
    bench.hold(turning, 20.0, &[]);
    assert!(bench.says().starts_with("the vehicle moves: "), "{}", bench.says());

    // Then it stands, but leans the other way.
    bench.hold(leaning(-3.0, 0.0), 11.0, &[]);
    assert!(
        matches!(bench.missing()[..], [Missing::Time { .. }]),
        "{}",
        bench.says()
    );
    bench.hold(leaning(-3.0, 0.0), 2.0, &[]);
    assert_near(angles(&bench.start()), [-3.0, 0.0, 130.0], 1e-9);
}

/// The IMU alone doesn't show it from one moment to the next: 0.1 degrees per second.
#[test]
fn a_slow_tilt_is_found() {
    let mut bench = Bench::new(spatial(assigned()));
    bench.hold(leaning(0.0, 0.0), 13.0, &[]);
    let mut found = None;
    for tenth in 1..=150 {
        bench.hold(leaning(0.01 * f64::from(tenth), 0.0), 0.1, &[]);
        found = found.or_else(|| bench.alignment.start(bench.now).err());
    }
    let reason = found.unwrap().reasons().next().unwrap();
    assert!(
        matches!(reason, Missing::HiddenMovement(HiddenMovement::Tilt(_))),
        "{reason}"
    );
}

#[test]
fn a_gap_a_silence_and_a_bad_sample_hold_it_back() {
    let ready = || {
        let mut bench = Bench::new(spatial(assigned()));
        bench.hold(leaning(0.0, 0.0), 13.0, &[]);
        bench
    };
    let bench = ready();
    assert!(bench.alignment.start(at(13.5)).is_ok());
    let silent = bench.alignment.start(at(13.6)).unwrap_err().to_string();
    assert_eq!(silent, "no IMU data since 13.0 s");

    let mut bench = ready();
    let gap = SensorSample::ImuGap { until: at(13.01) };
    bench.alignment.handle(&event(at(13.01), gap)).unwrap();
    assert_eq!(bench.missing(), [Missing::ImuData]);

    // One sample is missing.
    let mut bench = ready();
    let late = event(at(13.02), increment(leaning(0.0, 0.0)));
    let error = NavError::TimeMismatch {
        expected: at(13.01),
        found: at(13.02),
    };
    assert_eq!(bench.alignment.handle(&late), Err(error));
    assert_eq!(bench.missing(), [Missing::ImuData]);

    let mut bench = ready();
    let not_a_number = Reading {
        force: Vector3::repeat(f64::NAN),
        ..leaning(0.0, 0.0)
    };
    let error = NavError::NonFinite { what: "imu" };
    let bad = event(at(13.01), increment(not_a_number));
    assert_eq!(bench.alignment.handle(&bad), Err(error));
    assert_eq!(bench.missing(), [Missing::ImuData]);
    bench.now = at(20.0);
    bench.hold(leaning(0.0, 0.0), 13.0, &[]);
    bench.start();
}

#[test]
fn it_starts_over_and_forgets_all() {
    let config = LocalAlignmentConfig {
        position_from: Some(CAPTURE),
        heading_from: Some(CAPTURE),
        ..LocalAlignmentConfig::spatial(LocalPose::default(), &noise(), biases())
    };
    let mut bench = Bench::new(LocalAlignment::new(config).unwrap());
    let there = [position(CAPTURE, [1.0, 2.0, -0.5], 0.01), heading(CAPTURE, 20.0, 1.0)];
    bench.hold(leaning(5.0, 0.0), 13.0, &there);
    bench.start();
    bench.alignment.start_over();
    assert_eq!(bench.missing(), [Missing::ImuData]);

    // It has flown meanwhile. Its clock has gone on, and it stands elsewhere.
    bench.now = at(300.0);
    let elsewhere = [position(CAPTURE, [7.0, 0.0, -0.5], 0.01), heading(CAPTURE, -90.0, 1.0)];
    bench.hold(leaning(0.0, 2.0), 13.0, &elsewhere);
    let start = bench.start();
    assert_near(start.position.si().iter().copied(), [7.0, 0.0, -0.5], 1e-9);
    assert_near(angles(&start), [0.0, 2.0, -90.0], 1e-9);

    // On a plane, the pose is that of the settings again.
    let mut alignment = planar(assigned());
    alignment.start_over();
    assert_near(
        alignment.start(at(1.0)).unwrap().position.si().iter().copied(),
        [3.0, -4.0, -1.5],
        0.0,
    );
}

fn with_capture(config: LocalAlignmentConfig) -> Bench<LocalAlignment> {
    let config = LocalAlignmentConfig {
        position_from: Some(CAPTURE),
        heading_from: Some(CAPTURE),
        ..config
    };
    Bench::new(LocalAlignment::new(config).unwrap())
}

/// On a plane, a source isn't asked for the height: it stays that of the settings.
#[test]
fn on_a_plane_it_takes_the_pose_from_a_source() {
    let mut bench = with_capture(LocalAlignmentConfig::planar(assigned()));
    assert_eq!(
        bench.says(),
        "nothing from position source 3 in the last 5 s; no heading: nothing from heading source 3 in the last 5 s"
    );
    let there = [position(CAPTURE, [1.0, 2.0, 900.0], 0.02), heading(CAPTURE, 40.0, 1.0)];
    bench.wait(3.0, &there);
    let problem = SensorProblem::HeardFor(at(2.9));
    let source = CAPTURE;
    assert_eq!(
        bench.missing(),
        [
            Missing::Positions { source, problem },
            Missing::Headings { source, problem }
        ]
    );
    bench.wait(2.5, &there);
    let start = bench.start();
    assert_near(start.position.si().iter().copied(), [1.0, 2.0, -1.5], 1e-9);
    assert_near(angles(&start), [0.0, 0.0, 40.0], 1e-9);
    assert_near([start.sigmas.position.value], [0.02], 1e-9);
    assert_near([start.sigmas.heading.get::<angle::degree>()], [1.0], 1e-9);

    // The cameras are switched off.
    bench.wait(5.2, &[]);
    assert!(
        bench.says().starts_with("nothing from position source 3"),
        "{}",
        bench.says()
    );
}

/// The source sees a marker that is 0.5 m ahead of the point that is navigated, and 0.2 m above it.
#[test]
fn it_goes_back_from_the_marker_to_the_vehicle() {
    let marker = |place: [f64; 3]| {
        let SensorSample::Position(fix) = position(CAPTURE, place, 0.02) else {
            panic!("it isn't a position")
        };
        SensorSample::Position(PositionFix {
            lever_arm: Vec3::forward_right_down::<length::meter>(0.5, 0.0, -0.2),
            ..fix
        })
    };
    let samples = [marker([1.0, 2.0, -1.0]), heading(CAPTURE, 90.0, 1.0)];
    let mut bench = with_capture(LocalAlignmentConfig::spatial(LocalPose::default(), &noise(), biases()));
    bench.hold(leaning(0.0, 0.0), 13.0, &samples);
    assert_near(bench.start().position.si().iter().copied(), [1.0, 1.5, -0.8], 1e-9);
    // Standing on its tail, the vehicle has the marker above it, and the roof to the west of it.
    let mut bench = with_capture(LocalAlignmentConfig::spatial(LocalPose::default(), &noise(), biases()));
    bench.hold(leaning(0.0, 80.0), 13.0, &samples);
    let (sin, cos) = 80.0_f64.to_radians().sin_cos();
    let expected = [1.0, 2.0 - 0.5 * cos + 0.2 * sin, -1.0 + 0.5 * sin + 0.2 * cos];
    assert_near(bench.start().position.si().iter().copied(), expected, 1e-9);

    let mut bench = with_capture(LocalAlignmentConfig::planar(LocalPose::default()));
    bench.wait(6.0, &samples);
    assert_near(bench.start().position.si().iter().copied(), [1.0, 1.5, 0.0], 1e-9);
}

#[test]
fn a_source_that_jumps_holds_it_back_for_five_seconds() {
    let mut bench = with_capture(LocalAlignmentConfig::planar(LocalPose::default()));
    let facing = heading(CAPTURE, 0.0, 1.0);
    bench.wait(8.0, &[position(CAPTURE, [0.0; 3], 0.01), facing]);
    bench.start();
    // Somebody carries the robot 0.3 m to the side.
    let aside = [position(CAPTURE, [0.0, 0.3, 0.0], 0.01), facing];
    bench.wait(1.0, &aside);
    assert_eq!(
        bench.says(),
        "position source 3 disagrees with itself: for a moment it was 0.30 m off the rest of the last 10 s"
    );
    bench.wait(4.5, &aside);
    assert_near(bench.start().position.si().iter().copied(), [0.0, 0.3, 0.0], 1e-9);
}

/// By 1 cm a second, which no two positions in a row show.
#[test]
fn a_source_that_creeps_away_is_found() {
    let mut bench = with_capture(LocalAlignmentConfig::planar(LocalPose::default()));
    let mut furthest: f64 = 0.0;
    let mut times_found = 0;
    let mut had_a_start = false;
    for tenth in 0..600 {
        let north = 0.001 * f64::from(tenth);
        let samples = [position(CAPTURE, [north, 0.0, 0.0], 0.01), heading(CAPTURE, 0.0, 1.0)];
        bench.wait(0.1, &samples);
        if let Ok(start) = bench.alignment.start(bench.now) {
            furthest = furthest.max((start.position.si().x - north).abs());
            had_a_start = true;
        } else if had_a_start {
            assert!(bench.says().starts_with("position source 3 disagrees with itself"));
            times_found += 1;
            had_a_start = false;
        }
    }
    // 0.05 m are what 5 s make of it. It takes 0.08 m to be sure, and then 5 s more.
    assert!(furthest < 0.06, "{furthest} m off");
    assert!(times_found >= 3, "{times_found}");
}

#[test]
fn headings_around_south_and_headings_that_turn() {
    let mut bench = with_capture(LocalAlignmentConfig::planar(LocalPose::default()));
    let here = position(CAPTURE, [0.0; 3], 0.01);
    for _ in 0..30 {
        bench.wait(0.1, &[here, heading(CAPTURE, 179.0, 1.0)]);
        bench.wait(0.1, &[here, heading(CAPTURE, -179.0, 1.0)]);
    }
    let [_, _, found] = angles(&bench.start());
    assert!(180.0 - found.abs() < 0.5, "{found}");

    // A tag that is taken for its mirror image now and then.
    bench.wait(0.1, &[here, heading(CAPTURE, 90.0, 1.0)]);
    bench.wait(0.5, &[here, heading(CAPTURE, 180.0, 1.0)]);
    assert!(
        bench
            .says()
            .starts_with("no heading: heading source 3 disagrees with itself"),
        "{}",
        bench.says()
    );
}

#[test]
fn a_heading_that_is_too_uncertain_is_none() {
    let mut bench = with_capture(LocalAlignmentConfig::planar(LocalPose::default()));
    bench.wait(6.0, &[position(CAPTURE, [0.0; 3], 0.01), heading(CAPTURE, 0.0, 40.0)]);
    assert_eq!(
        bench.says(),
        "no heading: heading source 3 says that it is uncertain by 40 deg"
    );
}

/// A place from a source that finds no height, such as a lidar that scans level. Its third number means nothing.
fn flat_position(place: [f64; 3], sigma: f64) -> SensorSample {
    let SensorSample::Position(fix) = position(CAPTURE, place, sigma) else {
        panic!("it isn't a position")
    };
    let covariance = Covariance::from_standard_deviations::<length::meter>([sigma, sigma, f64::INFINITY]);
    SensorSample::Position(PositionFix { covariance, ..fix })
}

/// The height is then that of the assigned pose, and no worse known than that.
#[test]
fn in_three_dimensions_a_source_without_a_height_leaves_that_to_the_pose() {
    let mut bench = with_capture(LocalAlignmentConfig::spatial(assigned(), &noise(), biases()));
    let mut samples = [flat_position([1.0, 2.0, 700.0], 0.02), heading(CAPTURE, 40.0, 1.0)];
    bench.hold(leaning(0.0, 0.0), 13.0, &samples);
    let start = bench.start();
    assert_near(start.position.si().iter().copied(), [1.0, 2.0, -1.5], 1e-9);
    // One deviation is for all three axes, so it is the larger one of the source and the pose.
    assert_near([start.sigmas.position.value], [0.05], 1e-9);

    // As soon as the source knows the height, it is asked for it, and all begins again.
    samples[0] = position(CAPTURE, [1.0, 2.0, -0.7], 0.02);
    bench.hold(leaning(0.0, 0.0), 1.0, &samples);
    assert!(bench.says().contains("position source 3"), "{}", bench.says());
    bench.hold(leaning(0.0, 0.0), 5.0, &samples);
    assert_near(bench.start().position.si().iter().copied(), [1.0, 2.0, -0.7], 1e-9);
}

/// What a source says while the vehicle is carried is of no use.
#[test]
fn in_three_dimensions_a_source_counts_only_at_rest() {
    let mut bench = with_capture(LocalAlignmentConfig::spatial(LocalPose::default(), &noise(), biases()));
    let samples = [position(CAPTURE, [1.0, 0.0, 0.0], 0.05), heading(CAPTURE, 0.0, 1.0)];
    bench.hold(leaning(0.0, 0.0), 13.0, &samples);
    bench.start();
    let pushed = Reading {
        force: Vector3::new(1.0, 0.0, -G),
        ..leaning(0.0, 0.0)
    };
    bench.hold(pushed, 1.0, &samples);
    // It is found to stand 2 s after the push. Then the source is heard again, but not yet for long enough. What it said
    // before the push was 4 s ago, which would be no silence.
    bench.hold(leaning(0.0, 0.0), 3.2, &[]);
    bench.hold(leaning(0.0, 0.0), 4.6, &samples);
    let missing = bench.missing();
    assert!(
        matches!(
            missing[..],
            [
                Missing::Time { .. },
                Missing::Positions {
                    problem: SensorProblem::HeardFor(_),
                    ..
                },
                Missing::Headings {
                    problem: SensorProblem::HeardFor(_),
                    ..
                }
            ]
        ),
        "{}",
        bench.says()
    );
    bench.hold(leaning(0.0, 0.0), 5.0, &samples);
    bench.start();
}

fn gnss() -> SensorSample {
    SensorSample::Gnss(GnssFix {
        position: place().to_ecef(),
        position_covariance: Covariance::from_standard_deviations::<length::meter>([1.5; 3]),
        has_height: true,
        velocity: FixVelocity::None,
    })
}

#[test]
fn it_never_asks_for_gnss() {
    let mut bench = with_capture(LocalAlignmentConfig::planar(LocalPose::default()));
    bench.alignment.take_positions_from(PositionOrigin::Gnss);
    assert_eq!(bench.alignment.position_from(), PositionOrigin::Other(CAPTURE));
    let facing = heading(CAPTURE, 0.0, 1.0);
    bench.wait(6.0, &[gnss(), facing]);
    let problem = SensorProblem::Silent;
    assert_eq!(
        bench.missing(),
        [Missing::Positions {
            source: CAPTURE,
            problem
        }]
    );
    // It isn't taken for a position either, and doesn't disturb one.
    bench.wait(6.0, &[gnss(), facing, position(CAPTURE, [1.0, 0.0, 0.0], 0.01)]);
    assert_near(bench.start().position.si().iter().copied(), [1.0, 0.0, 0.0], 1e-9);
}

#[test]
fn it_changes_to_another_source_of_positions() {
    let mut bench = with_capture(LocalAlignmentConfig::planar(LocalPose::default()));
    let samples = [
        position(CAPTURE, [1.0, 0.0, 0.0], 0.01),
        position(TAGS, [2.0, 0.0, 0.0], 0.1),
        heading(CAPTURE, 0.0, 1.0),
    ];
    bench.wait(6.0, &samples);
    bench.alignment.take_positions_from(PositionOrigin::Other(CAPTURE));
    assert_near([bench.start().position.si().x], [1.0], 1e-9);
    bench.alignment.take_positions_from(PositionOrigin::Other(TAGS));
    assert_eq!(bench.alignment.position_from(), PositionOrigin::Other(TAGS));
    let problem = SensorProblem::Silent;
    assert_eq!(bench.missing(), [Missing::Positions { source: TAGS, problem }]);
    bench.wait(6.0, &samples);
    assert_near([bench.start().position.si().x], [2.0], 1e-9);

    // A pose that was assigned is one, whoever else is heard.
    let mut bench = Bench::new(planar(assigned()));
    bench.alignment.take_positions_from(PositionOrigin::Other(TAGS));
    bench.wait(6.0, &samples);
    assert_near([bench.start().position.si().x], [3.0], 0.0);
}

/// The same sample again, as a commander gives it that has just changed the source, counts once. So does an old one.
#[test]
fn an_event_that_comes_twice_or_out_of_order_changes_nothing() {
    let mut bench = with_capture(LocalAlignmentConfig::planar(LocalPose::default()));
    let samples = [position(CAPTURE, [1.0, 0.0, 0.0], 0.01), heading(CAPTURE, 0.0, 1.0)];
    bench.wait(6.0, &samples);
    let before = bench.start();
    let far = position(CAPTURE, [50.0, 0.0, 0.0], 0.01);
    for measured_at in [bench.now, at(3.0)] {
        let late = SensorEvent {
            available_at: bench.now,
            ..event(measured_at, far)
        };
        bench.alignment.handle(&late).unwrap();
    }
    assert_eq!(bench.start(), before);
}

#[test]
fn an_old_horizontal_fix_does_not_clear_a_ready_spatial_alignment() {
    let mut bench = with_capture(LocalAlignmentConfig::spatial(LocalPose::default(), &noise(), biases()));
    let samples = [position(CAPTURE, [1.0, 2.0, -3.0], 0.01), heading(CAPTURE, 0.0, 1.0)];
    bench.hold(leaning(0.0, 0.0), 13.0, &samples);
    let before = bench.start();
    let SensorSample::Position(mut horizontal) = position(CAPTURE, [1.0, 2.0, 0.0], 0.01) else {
        panic!("expected a position");
    };
    horizontal.covariance = Covariance::from_standard_deviations::<length::meter>([0.01, 0.01, f64::INFINITY]);
    let old = SensorEvent {
        available_at: bench.now,
        ..event(Micros(bench.now.0 - 200_000), SensorSample::Position(horizontal))
    };
    bench.alignment.handle(&old).unwrap();
    assert_eq!(bench.start(), before);
}

/// Otherwise, all that comes after it would look old.
#[test]
fn a_stamp_from_the_future_does_not_shut_a_source_out() {
    let mut bench = with_capture(LocalAlignmentConfig::planar(LocalPose::default()));
    let samples = [position(CAPTURE, [1.0, 0.0, 0.0], 0.01), heading(CAPTURE, 0.0, 1.0)];
    for sample in samples {
        let ahead = SensorEvent {
            available_at: Micros(0),
            ..event(at(3_600.0), sample)
        };
        bench.alignment.handle(&ahead).unwrap();
    }
    bench.wait(6.0, &samples);
    bench.start();
}

#[test]
fn a_bad_measurement_is_refused_and_the_next_one_counts() {
    let mut bench = with_capture(LocalAlignmentConfig::planar(LocalPose::default()));
    let samples = [position(CAPTURE, [1.0, 0.0, 0.0], 0.01), heading(CAPTURE, 0.0, 1.0)];
    bench.wait(6.0, &samples);
    let what = "position fix";
    let covariance = "position fix covariance";
    let sigma = "heading fix sigma";
    let SensorSample::Position(good) = position(CAPTURE, [1.0, 0.0, 0.0], 0.01) else {
        panic!("it isn't a position")
    };
    let no_arm = SensorSample::Position(PositionFix {
        lever_arm: Vec3::from_si(Vector3::new(0.0, f64::NAN, 0.0)),
        ..good
    });
    let lever_arm = "position fix lever arm";
    for (bad, error) in [
        (no_arm, NavError::NonFinite { what: lever_arm }),
        (
            position(CAPTURE, [f64::NAN, 0.0, 0.0], 0.01),
            NavError::NonFinite { what },
        ),
        (
            position(CAPTURE, [0.0; 3], f64::INFINITY),
            NavError::NonFinite { what: covariance },
        ),
        (position(CAPTURE, [0.0; 3], 0.0), NavError::Invalid { what: covariance }),
        (flat_position([0.0; 3], 0.0), NavError::Invalid { what: covariance }),
        (
            heading(CAPTURE, f64::NAN, 1.0),
            NavError::NonFinite { what: "heading fix" },
        ),
        (heading(CAPTURE, 0.0, 0.0), NavError::Invalid { what: sigma }),
    ] {
        assert_eq!(bench.alignment.handle(&event(at(6.05), bad)), Err(error));
    }
    bench.start();
}

#[test]
fn settings_that_cannot_be_are_refused_by_name() {
    let refused = |config| LocalAlignment::new(config).err().unwrap();
    let pose = assigned();
    let nowhere = LocalPose {
        position: Vec3::from_si(Vector3::repeat(f64::NAN)),
        ..pose
    };
    let less_than_sure = LocalPose {
        position_sigma: meters(-1.0),
        ..pose
    };
    let backwards = LocalPose {
        heading: degrees(f64::INFINITY),
        ..pose
    };
    let what = "start position";
    assert_eq!(
        refused(LocalAlignmentConfig::planar(nowhere)),
        NavError::NonFinite { what }
    );
    let what = "start position sigma";
    assert_eq!(
        refused(LocalAlignmentConfig::planar(less_than_sure)),
        NavError::Invalid { what }
    );
    let too_sure = LocalPose {
        heading_sigma: Angle::default(),
        ..pose
    };
    let what = "start heading sigma";
    assert_eq!(
        refused(LocalAlignmentConfig::planar(too_sure)),
        NavError::Invalid { what }
    );
    let what = "start heading";
    assert_eq!(
        refused(LocalAlignmentConfig::planar(backwards)),
        NavError::NonFinite { what }
    );
    let biased = BiasSigmas {
        accel: Acceleration::new::<acceleration::meter_per_second_squared>(-0.1),
        ..biases()
    };
    let what = "accelerometer bias sigma";
    let config = LocalAlignmentConfig::spatial(pose, &noise(), biased);
    assert_eq!(refused(config), NavError::Invalid { what });
    let noisy = InsNoise {
        gyro: GyroNoise::from_si(f64::NAN),
        ..noise()
    };
    let what = "gyroscope noise";
    let config = LocalAlignmentConfig::spatial(pose, &noisy, biases());
    assert_eq!(refused(config), NavError::NonFinite { what });
    let ideal = InsNoise {
        accel: AccelNoise::from_si(0.0),
        ..noise()
    };
    let what = "accelerometer noise";
    let config = LocalAlignmentConfig::spatial(pose, &ideal, biases());
    assert_eq!(refused(config), NavError::Invalid { what });
}

/// Sensors with noise, for 10 minutes each: the vehicle has a start for nearly all the time, and none is further off than
/// it says.
#[test]
fn with_noise_the_start_is_there_and_as_good_as_it_says() {
    let mut without = 0_u32;
    let mut asked = 0_u32;
    for seed in 0..5 {
        let mut random = ChaCha8Rng::seed_from_u64(seed);
        let mut normal = move || -> f64 { StandardNormal.sample(&mut random) };
        let mut bench = with_capture(LocalAlignmentConfig::spatial(LocalPose::default(), &noise(), biases()));
        for tenth in 0..6_000 {
            let place = [1.0, 2.0, -3.0].map(|number| number + 0.05 * normal());
            let samples = [
                position(CAPTURE, place, 0.05),
                heading(CAPTURE, 175.0 + 3.0 * normal(), 3.0),
            ];
            for _ in 0..10 {
                // White noise with a density of 1 has a deviation of 10 over 10 ms.
                let mut noisy = leaning(4.0, 0.0);
                noisy.force += Vector3::from_fn(|_, _| 0.1 * normal());
                noisy.rate += Vector3::from_fn(|_, _| 0.01 * normal());
                bench.hold(noisy, 0.01, &samples);
            }
            if tenth < 130 {
                continue;
            }
            asked += 1;
            let Ok(start) = bench.alignment.start(bench.now) else {
                without += 1;
                continue;
            };
            assert_near(start.position.si().iter().copied(), [1.0, 2.0, -3.0], 4.0 * 0.05);
            let [roll, pitch, heading] = angles(&start);
            assert_near(
                [roll, pitch],
                [4.0, 0.0],
                4.0 * start.sigmas.tilt.get::<angle::degree>(),
            );
            assert_near([heading], [175.0], 4.0 * 3.0);
            let bias = 5.0 * start.sigmas.gyro_bias.value;
            assert_near(start.biases.gyro.si().iter().copied(), GYRO_BIAS.iter().copied(), bias);
        }
    }
    assert!(
        f64::from(without) < 0.01 * f64::from(asked),
        "{without} of {asked} without a start"
    );
}

/// What five minutes of a steady turn give, with an IMU with noise and ten headings a second that are good to `sigma`.
struct Turned {
    /// For how much of the time there was a start.
    share: f64,
    /// The largest error of the gyroscope's bias in it, over its stated deviation.
    worst: f64,
    found_a_turn: bool,
}

/// A vehicle that turns at `rate`. Both in degrees.
fn turn_steadily(rate: f64, sigma: f64, seed: u64) -> Turned {
    let mut random = ChaCha8Rng::seed_from_u64(seed);
    let mut normal = move || -> f64 { StandardNormal.sample(&mut random) };
    let mut bench = with_capture(LocalAlignmentConfig::spatial(LocalPose::default(), &noise(), biases()));
    let mut starts = 0.0;
    let mut worst: f64 = 0.0;
    let mut found_a_turn = false;
    for tenth in 1..=3_000 {
        let facing = heading(CAPTURE, 0.1 * rate * f64::from(tenth) + sigma * normal(), sigma);
        for _ in 0..10 {
            let turning = Reading {
                force: Vector3::new(0.0, 0.0, -G) + Vector3::from_fn(|_, _| 0.1 * normal()),
                rate: Vector3::new(0.0, 0.0, rate.to_radians()) + Vector3::from_fn(|_, _| 0.01 * normal()),
            };
            bench.hold(turning, 0.01, &[position(CAPTURE, [0.0; 3], 0.01), facing]);
        }
        match bench.alignment.start(bench.now) {
            Ok(start) => {
                starts += 1.0;
                worst = worst.max(start.biases.gyro.si().z.abs() / start.sigmas.gyro_bias.value);
            }
            Err(missing) => {
                let is_turn = |reason| matches!(reason, Missing::HiddenMovement(HiddenMovement::Turn(_)));
                found_a_turn |= missing.reasons().any(is_turn);
            }
        }
    }
    Turned {
        share: starts / 3_000.0,
        worst,
        found_a_turn,
    }
}

/// The IMU takes it for the bias of its gyroscope, so what the headings show has to end the rest of the IMU, too.
#[test]
fn a_steady_turn_is_found_by_the_headings() {
    for (rate, sigma, most) in [
        (0.1, 0.5, 0.2),
        (0.2, 0.5, 0.05),
        (0.1, 1.0, 0.45),
        (0.2, 1.0, 0.15),
        (0.3, 1.0, 0.05),
    ] {
        for seed in 0..5 {
            let turned = turn_steadily(rate, sigma, seed);
            let Turned { share, worst, .. } = turned;
            println!("{rate} deg/s, good to {sigma}: a start for {share:.3} of the time, {worst:.1} deviations off");
            assert!(turned.found_a_turn, "{rate} deg/s, good to {sigma}");
            assert!(share < most, "{rate} deg/s, good to {sigma}: {share}");
        }
    }
    // One that doesn't turn has a start for all but the first 12 s.
    let still = turn_steadily(0.0, 1.0, 9);
    assert!(still.share > 0.95 && !still.found_a_turn, "{}", still.share);
}

/// Neither does the IMU show a drift at a constant speed, here of 1 cm a second.
#[test]
fn a_steady_drift_is_found_by_the_positions() {
    let mut bench = with_capture(LocalAlignmentConfig::spatial(LocalPose::default(), &noise(), biases()));
    let mut times_found = 0;
    let mut stood = true;
    for tenth in 0..600 {
        let north = 0.001 * f64::from(tenth);
        let samples = [position(CAPTURE, [north, 0.0, 0.0], 0.01), heading(CAPTURE, 0.0, 1.0)];
        bench.hold(leaning(0.0, 0.0), 0.1, &samples);
        let missing = bench.alignment.start(bench.now).err();
        let reason = missing.and_then(|missing| missing.reasons().next());
        let moves = matches!(reason, Some(Missing::HiddenMovement(HiddenMovement::Distance(_))));
        if moves && stood {
            times_found += 1;
        }
        stood = !moves;
    }
    assert!(times_found >= 2, "{times_found}");
}

/// Its measurements are 4.9 s apart, so that most seconds have none.
#[test]
fn a_source_that_is_seldom_heard_is_enough() {
    let mut alignment = with_capture(LocalAlignmentConfig::planar(LocalPose::default())).alignment;
    for number in 0..50 {
        let now = at(0.7 + 4.9 * f64::from(number));
        for sample in [position(CAPTURE, [1.0, 0.0, 0.0], 0.01), heading(CAPTURE, 0.0, 1.0)] {
            alignment.handle(&event(now, sample)).unwrap();
        }
        assert_eq!(alignment.start(now).is_ok(), number >= 2, "{number}");
    }
}

/// The clock of the vehicle is set anew, and begins at zero.
#[test]
fn if_the_clock_goes_back_the_old_pose_is_gone() {
    let there = [position(CAPTURE, [1.0, 0.0, 0.0], 0.01), heading(CAPTURE, 0.0, 1.0)];
    let mut bench = with_capture(LocalAlignmentConfig::planar(LocalPose::default()));
    bench.wait(8.0, &there);
    bench.start();
    bench.now = Micros(0);
    assert!(bench.says().starts_with("nothing from position source 3"));
    let elsewhere = [position(CAPTURE, [2.0, 0.0, 0.0], 0.01), heading(CAPTURE, 90.0, 1.0)];
    bench.wait(4.0, &elsewhere);
    assert!(bench.says().contains("has been heard for only 3 s"), "{}", bench.says());
    bench.wait(2.0, &elsewhere);
    assert_near([bench.start().position.si().x], [2.0], 1e-9);

    let mut bench = Bench::new(spatial(assigned()));
    bench.hold(leaning(0.0, 0.0), 13.0, &[]);
    bench.start();
    bench.now = Micros(0);
    assert!(bench.says().starts_with("no IMU data since"), "{}", bench.says());
}

/// A number so large that its square is none.
#[test]
fn an_absurd_position_contradicts_the_others() {
    let mut bench = with_capture(LocalAlignmentConfig::planar(LocalPose::default()));
    let facing = heading(CAPTURE, 0.0, 1.0);
    let here = position(CAPTURE, [1.0, 0.0, 0.0], 0.01);
    bench.wait(8.0, &[here, facing]);
    bench.start();
    bench.wait(0.1, &[position(CAPTURE, [1e200, 0.0, 0.0], 0.01), facing]);
    assert!(
        bench.says().starts_with("position source 3 disagrees"),
        "{}",
        bench.says()
    );
    bench.wait(0.1, &[here, facing]);
    assert!(
        bench.says().starts_with("position source 3 disagrees"),
        "{}",
        bench.says()
    );
    bench.wait(6.0, &[here, facing]);
    assert_near([bench.start().position.si().x], [1.0], 1e-9);
}

/// The end of a run in a local frame.
fn end_at(place: [f64; 3], heading: f64) -> NavSolution {
    let attitude = Rot::<Body, Ltp>::from_roll_pitch_heading(RollPitchHeading {
        roll: degrees(2.0),
        pitch: degrees(-3.0),
        heading: degrees(heading),
    });
    NavSolution {
        time: at(100.0),
        position: Vec3::from_si(Vector3::from(place)),
        velocity: Vec3::zeros(),
        attitude: TangentPlane::local().axes() * attitude,
        accel_bias: Vec3::zeros(),
        gyro_bias: Vec3::zeros(),
        position_covariance: Covariance::from_standard_deviations::<length::meter>([0.2, 0.3, 0.7]),
        velocity_covariance: Covariance::from_standard_deviations::<velocity::meter_per_second>([0.1; 3]),
        attitude_covariance: Covariance::from_standard_deviations::<angle::degree>([0.1, 0.1, 4.0]),
    }
}

#[test]
fn an_assigned_pose_goes_on_from_where_the_last_run_ended() {
    let end = end_at([7.0, 8.0, -0.5], -60.0);
    let mut alignment = planar(assigned());
    alignment.start_over_after(&end);
    let start = alignment.start(at(101.0)).unwrap();
    // The height of the floor stays as it was assigned.
    assert_near(start.position.si().iter().copied(), [7.0, 8.0, -1.5], 1e-12);
    assert_near(angles(&start), [0.0, 0.0, -60.0], 1e-9);
    assert_near([start.sigmas.position.value], [0.3], 1e-9);
    assert_near([start.sigmas.heading.get::<angle::degree>()], [4.0], 1e-9);
    // Starting over once more, without a run, doesn't take it back.
    alignment.start_over();
    assert_near([alignment.start(at(102.0)).unwrap().position.si().x], [7.0], 1e-12);

    let mut bench = Bench::new(spatial(assigned()));
    bench.hold(leaning(0.0, 0.0), 13.0, &[]);
    bench.alignment.start_over_after(&end);
    assert_eq!(bench.missing(), [Missing::ImuData]);
    bench.now = at(100.0);
    bench.hold(leaning(1.0, 0.0), 13.0, &[]);
    let start = bench.start();
    assert_near(start.position.si().iter().copied(), [7.0, 8.0, -0.5], 1e-12);
    assert_near(angles(&start), [1.0, 0.0, -60.0], 1e-9);
    assert_near([start.sigmas.position.value], [0.7], 1e-9);
}

/// Each part by itself: what a source says doesn't come from the last run.
#[test]
fn what_a_source_says_is_measured_anew_after_a_run() {
    let config = LocalAlignmentConfig {
        position_from: Some(CAPTURE),
        ..LocalAlignmentConfig::planar(assigned())
    };
    let mut bench = Bench::new(LocalAlignment::new(config).unwrap());
    let there = [position(CAPTURE, [1.0, 2.0, 0.0], 0.01)];
    bench.wait(6.0, &there);
    bench.alignment.start_over_after(&end_at([7.0, 8.0, 0.0], -60.0));
    let problem = SensorProblem::Silent;
    assert_eq!(
        bench.missing(),
        [Missing::Positions {
            source: CAPTURE,
            problem
        }]
    );
    bench.wait(6.0, &there);
    let start = bench.start();
    assert_near(start.position.si().iter().copied(), [1.0, 2.0, -1.5], 1e-9);
    assert_near(angles(&start), [0.0, 0.0, -60.0], 1e-9);
}

/// Nobody knows where the vehicle is then, so no navigator can be made from it, and the old pose isn't used as if it were good.
#[test]
fn after_a_run_that_ended_nowhere_no_navigator_starts() {
    let negative_position = NavSolution {
        position_covariance: Covariance::from_si(Matrix3::from_diagonal(&Vector3::new(-1e-12, -1e-12, 0.1))),
        ..end_at([0.0; 3], 0.0)
    };
    let negative_heading = NavSolution {
        attitude_covariance: Covariance::from_si(Matrix3::from_diagonal(&Vector3::new(0.01, 0.01, -1e-12))),
        ..end_at([0.0; 3], 0.0)
    };
    for end in [
        end_at([f64::NAN, 0.0, 0.0], 0.0),
        end_at([0.0; 3], f64::NAN),
        negative_position,
        negative_heading,
    ] {
        let mut alignment = planar(assigned());
        alignment.start_over_after(&end);
        let start = alignment.start(at(101.0)).unwrap();
        assert!(start.position.si().iter().all(|number| number.is_finite()));
        assert!(matches!(navigator(&start), Err(NavError::NonFinite { .. })));
    }
}

/// An uncertain heading swings an offset marker sideways, so the vehicle's position is less certain than the marker's.
#[test]
fn attitude_uncertainty_widens_the_position_of_an_offset_marker() {
    let pose = LocalPose {
        heading_sigma: degrees(10.0),
        ..LocalPose::default()
    };
    let config = LocalAlignmentConfig {
        position_from: Some(CAPTURE),
        ..LocalAlignmentConfig::planar(pose)
    };
    let mut bench = Bench::new(LocalAlignment::new(config).unwrap());
    let SensorSample::Position(mut fix) = position(CAPTURE, [2.0, 0.0, 0.0], 0.01) else {
        panic!("expected a position");
    };
    fix.lever_arm = Vec3::from_si(Vector3::new(2.0, 0.0, 0.0));
    bench.wait(6.0, &[SensorSample::Position(fix)]);
    let start = bench.start();
    let expected = 0.01_f64.hypot(2.0 * degrees(10.0).value);
    assert_near([start.sigmas.position.value], [expected], 1e-12);
}

fn place() -> Geodetic {
    let place = LatitudeLongitude {
        latitude: degrees(45.0),
        longitude: degrees(10.0),
    };
    Geodetic::new(place, meters(100.0)).unwrap()
}

/// On the same slope, both find the same tilt. What they make of the gyroscope differs by the Earth's rate.
#[test]
fn it_levels_the_vehicle_as_an_alignment_on_the_earth_does() {
    let ins = InsConfig::new(noise());
    let config = AlignmentConfig {
        heading_from: HeadingOrigin::Stated(StatedHeading {
            heading: degrees(130.0),
            sigma: degrees(2.0),
        }),
        needs_barometer: false,
        ..AlignmentConfig::new(&ins.noise, biases())
    };
    let mut on_the_earth = Bench::new(Alignment::new(ins, config).unwrap());
    on_the_earth.hold(leaning(7.0, 3.0), 13.0, &[gnss()]);
    let geodetic = on_the_earth.start();
    let mut in_a_room = Bench::new(spatial(assigned()));
    in_a_room.hold(leaning(7.0, 3.0), 13.0, &[]);
    let local = in_a_room.start();

    let there = (place().ned_to_ecef().inverse() * geodetic.attitude).roll_pitch_heading();
    let there = [there.roll, there.pitch, there.heading].map(|angle| angle.get::<angle::degree>());
    assert_near(angles(&local), there, 1e-9);
    assert_near([local.sigmas.tilt.value], [geodetic.sigmas.tilt.value], 1e-9);
    let earth = geodetic.attitude.inverse() * earth_rate();
    let expected = geodetic.biases.gyro + earth;
    assert_near(
        local.biases.gyro.si().iter().copied(),
        expected.si().iter().copied(),
        1e-12,
    );
    assert!(gravity(&geodetic.position).norm().value > 9.7);
}

type RobotCommander = Commander<
    PlanarNavigator,
    LineOfSight<f64>,
    TurnToHeading,
    DifferentialRobotPilot,
    fn(&StartState) -> Result<PlanarNavigator, NavError>,
    LocalAlignment,
>;

fn navigator(start: &StartState) -> Result<PlanarNavigator, NavError> {
    let plane = TangentPlane::local();
    let place = plane.to_local(&start.position);
    let pose = PlanarPose {
        north: meters(place.si().x),
        east: meters(place.si().y),
        heading: (plane.axes().inverse() * start.attitude).roll_pitch_heading().heading,
    };
    let start = PlanarStart {
        time: start.time,
        pose,
        position_sigma: start.sigmas.position,
        heading_sigma: start.sigmas.heading,
    };
    PlanarNavigator::new(PlanarConfig::new(plane), start)
}

fn commander(alignment: LocalAlignment) -> RobotCommander {
    let max_turn_rate = AngularVelocity::new::<angular_velocity::radian_per_second>(2.0);
    let robot = DifferentialRobot::new(&DifferentialRobotProperties {
        drive: DifferentialDrive::new(meters(0.033), meters(0.16)).unwrap(),
        max_wheel_rate: AngularVelocity::new::<angular_velocity::radian_per_second>(20.0),
        max_turn_rate,
    });
    let seconds = Time::new::<time::second>;
    let numbers = DifferentialRobotManoeuvres {
        line_speed: Velocity::new::<velocity::meter_per_second>(0.3),
        slowing_time: seconds(1.0),
        arrival_distance: meters(0.1),
        still_speed: Velocity::new::<velocity::meter_per_second>(0.05),
        still_time: seconds(1.0),
        waiting_time: seconds(10.0),
    };
    Commander::new(
        alignment,
        navigator as fn(&StartState) -> _,
        PathFollower::new(LineOfSight::new(0.25).unwrap()),
        TurnToHeading::new(seconds(0.4), max_turn_rate).unwrap(),
        DifferentialRobotPilot::new(robot.unwrap(), numbers).unwrap(),
        CommanderConfig {
            frame: NavigationFrame::Local,
            actuators_off: WheelRates::default(),
            samples_per_command: 1,
            health_limits: lost_limits().uncertainty,
            lost_limits: lost_limits(),
            return_height: Length::default(),
            outside: OutsideLimits::default(),
        },
    )
    .unwrap()
}

fn disarmed(commander: &mut RobotCommander, now: f64, samples: &[SensorSample]) -> Disarmed {
    let events: Vec<_> = samples.iter().map(|sample| event(at(now), *sample)).collect();
    match commander.step(at(now), &events, &mut |_| {}).status {
        CommanderStatus::Disarmed(disarmed) => disarmed,
        CommanderStatus::Armed(_) => panic!("nobody armed it"),
    }
}

/// A commander takes it in the place of an [`Alignment`]. That its missions run is for another test.
#[test]
fn a_commander_takes_it_and_says_what_is_missing() {
    let mut at_once = commander(planar(assigned()));
    let ready = disarmed(&mut at_once, 0.1, &[]).ready;
    assert_eq!(ready.unwrap_err().to_string(), "there is no mission");
    let start = at_once.start_state().unwrap();
    assert_near([start.position.si().x], [3.0], 0.0);
    let solution = navigator(&start).unwrap().solution();
    assert_near(solution.position.si().iter().copied().take(2), [3.0, -4.0], 1e-12);

    // The ranking of the commander has GNSS first, which is no reason to wait for it.
    let mut from_capture = commander(with_capture(LocalAlignmentConfig::planar(LocalPose::default())).alignment);
    let ready = disarmed(&mut from_capture, 0.1, &[]).ready;
    assert_eq!(
        ready.unwrap_err().to_string(),
        "nothing from position source 3 in the last 5 s; no heading: nothing from heading source 3 in the last 5 s; \
         there is no mission"
    );
    from_capture.rank_sources(SourceRanking::only(&[PositionSource::Outside(CAPTURE)]).unwrap());
    let samples = [position(CAPTURE, [1.0, 2.0, 0.0], 0.01), heading(CAPTURE, 40.0, 1.0)];
    for tenth in 2..=60 {
        let status = disarmed(&mut from_capture, 0.1 * f64::from(tenth), &samples);
        assert_eq!(status.event, None);
        assert_eq!(status.starts_from, Some(PositionSource::Outside(CAPTURE)));
    }
    let start = from_capture.start_state().unwrap();
    assert_near(start.position.si().iter().copied(), [1.0, 2.0, 0.0], 1e-9);
}

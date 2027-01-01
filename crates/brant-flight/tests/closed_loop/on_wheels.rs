//! A small robot with two driven wheels on flat ground. **It drives the same track with several sets of sensors, and
//! nothing but the sensors is different.** No set needs GNSS, and most have no IMU.
//!
//! The robot is that of `strapdown-physics`. The autopilot goes by what a [`PlanarNavigator`] makes of its sensors, and
//! how well it drives is measured on the true state.

use brant_flight::orientate::vehicle::path::LineOfSight;
use brant_flight::{
    Aid, Autopilot, AutopilotConfig, ControlFault, CourseLaw, DifferentialRobot, DifferentialRobotProperties,
    HeadingSpeed, Leg, Output, OutsideLimits, PathFollower, PathLaws, Turn, TurnToHeading, aerosonde,
};
use strapdown::nalgebra::Vector3;
use strapdown::uom::si::f64::{Acceleration, Angle, AngularVelocity, Length, Time, Velocity};
use strapdown::uom::si::{acceleration, angle, angular_velocity, length, time, velocity};
use strapdown::{
    DifferentialDrive, Micros, NavError, PlanarConfig, PlanarNavigator, PlanarPose, PlanarStart, Plant, SensorEvent,
    SensorSample, SensorSource, SourceId, Vec3, WheelRates,
};
use strapdown_physics::{
    DifferentialRover, ImuErrors, OdometryErrors, PoseErrors, RoverConfig, Seed, SensorErrors, SensorSuite,
};

use crate::flight::{assert_healthy, cross_track, point, rms};
use crate::sensing::{meters, meters_per_second, plane};

/// The time from one step to the next.
const TICK: Micros = Micros(10_000);
/// In m/s.
const SPEED: f64 = 0.3;
const WHEELS: SourceId = SourceId(1);
const VISUAL: SourceId = SourceId(2);
const FIXES: SourceId = SourceId(3);

fn turning(radians_per_second: f64) -> AngularVelocity {
    AngularVelocity::new::<angular_velocity::radian_per_second>(radians_per_second)
}

fn degrees(number: f64) -> Angle {
    Angle::new::<angle::degree>(number)
}

/// Encoders at 50 Hz, on wheels whose size and distance are known to 0.5 %.
fn wheels() -> OdometryErrors {
    OdometryErrors {
        source: WHEELS,
        forward: Some(meters_per_second(0.01)),
        right: Some(meters_per_second(0.01)),
        turn_rate: Some(turning(0.05)),
        speed_scale: 0.005,
        turn_scale: 0.005,
        interval: Micros(20_000),
        first_at: Micros(0),
        delay: Micros(0),
    }
}

/// Visual odometry at 20 Hz, 40 ms late. Only its result is simulated, and no images.
fn visual_odometry() -> OdometryErrors {
    OdometryErrors {
        source: VISUAL,
        forward: Some(meters_per_second(0.02)),
        right: Some(meters_per_second(0.02)),
        turn_rate: Some(turning(0.02)),
        interval: Micros(50_000),
        delay: Micros(40_000),
        ..wheels()
    }
}

fn imu() -> ImuErrors {
    ImuErrors {
        accel_turn_on: Acceleration::new::<acceleration::meter_per_second_squared>(0.2),
        gyro_turn_on: AngularVelocity::new::<angular_velocity::degree_per_second>(0.7),
        ..ImuErrors::bmi088()
    }
}

/// At 50 Hz, 30 ms late.
fn motion_capture() -> PoseErrors {
    PoseErrors {
        source: FIXES,
        position: meters(0.002),
        heading: Some(degrees(0.5)),
        lever_arm: Vec3::zeros(),
        interval: Micros(20_000),
        first_at: Micros(0),
        delay: Micros(30_000),
    }
}

/// A tag on the wall every two seconds, 200 ms late.
fn tags() -> PoseErrors {
    PoseErrors {
        position: meters(0.03),
        heading: Some(degrees(2.0)),
        interval: Micros(2_000_000),
        delay: Micros(200_000),
        ..motion_capture()
    }
}

/// What a robot has on board.
#[derive(Clone, Copy)]
struct Sensors {
    odometry: [Option<OdometryErrors>; 2],
    fixes: Option<PoseErrors>,
    has_imu: bool,
}

const NOTHING: Sensors = Sensors {
    odometry: [None; 2],
    fixes: None,
    has_imu: false,
};

fn wheels_only() -> Sensors {
    Sensors {
        odometry: [Some(wheels()), None],
        ..NOTHING
    }
}

fn motion_capture_only() -> Sensors {
    Sensors {
        fixes: Some(motion_capture()),
        ..NOTHING
    }
}

/// The robot on its way, with its autopilot.
struct Drive<L> {
    rover: DifferentialRover,
    autopilot: Autopilot<PlanarNavigator, L, TurnToHeading, DifferentialRobot>,
    time: Micros,
    /// Says which events never come.
    is_lost: fn(&SensorEvent) -> bool,
}

/// About as exact as the fixes are, for each axis.
fn limits() -> OutsideLimits {
    OutsideLimits {
        position: meters(0.005),
        velocity: meters_per_second(0.01),
        ..OutsideLimits::default()
    }
}

impl<L: CourseLaw> Drive<L> {
    /// A robot at the origin that points to the north. It knows that to 1 cm and 1 degree.
    fn new(law: L, sensors: &Sensors, outside: OutsideLimits, seed: u64) -> Self {
        let geometry = DifferentialDrive::new(meters(0.033), meters(0.16)).unwrap();
        let config = RoverConfig::new(plane(), geometry);
        let config = RoverConfig {
            imu_interval: config.imu_interval.filter(|_| sensors.has_imu),
            ..config
        };
        let errors = SensorErrors {
            odometry: sensors.odometry,
            pose: sensors.fixes,
            ..SensorErrors::new(imu())
        };
        let suite = SensorSuite::new(errors, Seed::single(seed)).unwrap();
        let rover = DifferentialRover::new(config, suite, Micros(0), PlanarPose::default()).unwrap();

        let start = PlanarStart {
            time: Micros(0),
            pose: PlanarPose::default(),
            position_sigma: meters(0.01),
            heading_sigma: degrees(1.0),
        };
        let max_turn_rate = turning(2.0);
        let robot = DifferentialRobot::new(&DifferentialRobotProperties {
            drive: geometry,
            max_wheel_rate: config.fastest_wheel,
            max_turn_rate,
        });
        let autopilot = Autopilot::new(
            PlanarNavigator::new(PlanarConfig::new(plane()), start).unwrap(),
            PathFollower::new(law),
            TurnToHeading::new(Time::new::<time::second>(0.4), max_turn_rate).unwrap(),
            robot.unwrap(),
            AutopilotConfig {
                plane: plane(),
                start_actuators: WheelRates::default(),
                samples_per_command: 2,
                outside,
            },
        );
        Self {
            rover,
            autopilot: autopilot.unwrap(),
            time: Micros(0),
            is_lost: |_| false,
        }
    }

    /// Until the next tick, and the step that follows.
    fn step(&mut self) -> Output<WheelRates> {
        self.time = Micros(self.time.0.saturating_add(TICK.0));
        self.rover.advance(self.time).unwrap();
        let mut events = Vec::new();
        while let Some(event) = self.rover.next().unwrap() {
            if !(self.is_lost)(&event) {
                events.push(event);
            }
        }
        let output = self.autopilot.step(self.time, &events, &mut |_| {});
        self.rover.command(&output.actuators).unwrap();
        output
    }

    fn steps(&mut self, seconds: u32) -> Output<WheelRates> {
        let count = seconds.saturating_mul(100);
        (0..count).map(|_| self.step()).last().unwrap()
    }

    fn place(&self) -> Vector3<f64> {
        let pose = self.rover.pose();
        Vector3::new(pose.north.get::<length::meter>(), pose.east.get::<length::meter>(), 0.0)
    }

    /// Goes along `leg` to its end, and gives how far the robot truly was from it after each step, in metres.
    fn follow(&mut self, leg: &Leg) -> Vec<f64> {
        self.autopilot.follow(*leg, meters_per_second(SPEED)).unwrap();
        let mut from_leg = Vec::new();
        loop {
            let output = self.step();
            assert_healthy(&output.status);
            from_leg.push(cross_track(leg, &self.place()));
            let remaining = output.status.setpoint.and_then(|setpoint| setpoint.remaining);
            if remaining.is_some_and(|way| way <= Length::default()) {
                return from_leg;
            }
            assert!(from_leg.len() < 6_000, "it doesn't end within a minute");
        }
    }

    /// Drives once round the [`track`], and gives how far it was from it, in metres.
    fn lap(&mut self) -> Vec<f64> {
        track().iter().flat_map(|leg| self.follow(leg)).collect()
    }
}

/// Two lines of 3 m with half a circle at each end, 9.8 m in all. It ends where it begins.
fn track() -> [Leg; 4] {
    let radius = 0.6;
    let line = |from: [f64; 2], to: [f64; 2]| Leg::Line {
        from: point(from[0], from[1], 200.0),
        to: point(to[0], to[1], 200.0),
    };
    let half_turn = |north| Leg::Orbit {
        center: point(north, radius, 200.0),
        radius: meters(radius),
        direction: Turn::Right,
        turns: Some(0.5),
    };
    let across = 2.0 * radius;
    [
        line([0.0, 0.0], [3.0, 0.0]),
        half_turn(3.0),
        line([3.0, across], [0.0, across]),
        half_turn(0.0),
    ]
}

fn line_of_sight() -> LineOfSight<f64> {
    LineOfSight::new(0.25).unwrap()
}

/// With each set, in 10 laps with other errors each. The limits are for the RMS distance from the track, in metres.
///
/// Without fixes, the robot drifts off with its estimate, by about a hundredth of the way.
#[test]
fn a_robot_stays_on_its_track_whatever_shows_its_motion() {
    let with_visual_odometry = Sensors {
        odometry: [Some(visual_odometry()), None],
        ..NOTHING
    };
    let sets = [
        ("wheels", wheels_only(), 0.10),
        ("visual odometry", with_visual_odometry, 0.10),
        (
            "wheels and IMU",
            Sensors {
                has_imu: true,
                ..wheels_only()
            },
            0.10,
        ),
        (
            "wheels and visual odometry",
            Sensors {
                odometry: [Some(wheels()), Some(visual_odometry())],
                ..NOTHING
            },
            0.10,
        ),
        (
            "wheels and tags",
            Sensors {
                fixes: Some(tags()),
                ..wheels_only()
            },
            0.05,
        ),
        (
            "visual odometry and motion capture",
            Sensors {
                fixes: Some(motion_capture()),
                ..with_visual_odometry
            },
            0.01,
        ),
        (
            "IMU and motion capture",
            Sensors {
                has_imu: true,
                ..motion_capture_only()
            },
            0.01,
        ),
        ("motion capture", motion_capture_only(), 0.01),
    ];
    for (name, sensors, limit) in sets {
        let laps = (1..=10).map(|seed| {
            let from_track = Drive::new(line_of_sight(), &sensors, limits(), seed).lap();
            rms(from_track.into_iter())
        });
        let worst = laps.fold(0.0, f64::max);
        println!("{name}: at most {worst:.3} m RMS from the track");
        assert!(worst < limit, "{name}: {worst} m");
    }
}

#[test]
fn a_robot_stays_on_its_track_with_each_path_law() {
    fn check(name: &str, law: impl CourseLaw) {
        let sensors = Sensors {
            fixes: Some(motion_capture()),
            ..wheels_only()
        };
        let from_track = rms(Drive::new(law, &sensors, limits(), 1).lap().into_iter());
        println!("{name}: {from_track:.3} m RMS from the track");
        assert!(from_track < 0.05, "{name}: {from_track} m");
    }
    // They aim as many seconds ahead as is right for an aircraft, and a robot can turn much sooner.
    let PathLaws {
        line_of_sight,
        integral_line_of_sight,
        vector_field,
        pure_pursuit,
    } = aerosonde::path_laws(meters_per_second(SPEED / 2.0)).unwrap();
    check("LineOfSight", line_of_sight);
    check("IntegralLineOfSight", integral_line_of_sight);
    check("VectorField", vector_field);
    check("PurePursuit", pure_pursuit);
}

/// Its leg begins right behind it. It must not drive a loop, but turn on the spot.
#[test]
fn a_robot_that_points_the_wrong_way_turns_on_the_spot() {
    let mut drive = Drive::new(line_of_sight(), &wheels_only(), limits(), 1);
    let back = Leg::Line {
        from: point(0.0, 0.0, 200.0),
        to: point(-2.0, 0.0, 200.0),
    };
    let farthest = drive
        .follow(&back)
        .into_iter()
        .fold(0.0, |most: f64, off| most.max(off.abs()));
    assert!(farthest < 0.06, "{farthest} m");
}

fn ahead() -> HeadingSpeed {
    HeadingSpeed {
        heading: Angle::default(),
        rate: AngularVelocity::default(),
        speed: meters_per_second(SPEED),
    }
}

/// How fast the robot truly goes ahead, in m/s.
fn speed_of<L: CourseLaw>(drive: &Drive<L>) -> f64 {
    let geometry = DifferentialDrive::new(meters(0.033), meters(0.16)).unwrap();
    let (speed, _): (Velocity, _) = geometry.motion(drive.rover.wheel_rates());
    speed.get::<velocity::meter_per_second>()
}

/// Nobody knows any more how it moves. It stops, says why, and goes on when the encoders are back.
#[test]
fn a_robot_whose_only_sensor_falls_silent_stops() {
    let mut drive = Drive::new(line_of_sight(), &wheels_only(), limits(), 1);
    drive.autopilot.command(ahead());
    drive.steps(3);
    assert!((speed_of(&drive) - SPEED).abs() < 0.02);

    drive.is_lost = |_| true;
    let output = drive.steps(1);
    let fault = output.status.state.map(|failure| failure.fault);
    assert!(
        matches!(fault, Some(ControlFault::Navigation(NavError::NoMotion { .. }))),
        "{fault:?}"
    );
    assert_eq!((output.state, output.actuators), (None, WheelRates::default()));
    assert!(speed_of(&drive).abs() < 0.01, "{} m/s", speed_of(&drive));

    drive.is_lost = |_| false;
    let output = drive.steps(2);
    assert_healthy(&output.status);
    assert!((speed_of(&drive) - SPEED).abs() < 0.02);
}

/// It goes by its start for a quarter of a second. Then it stops, also if the first step only comes later than that.
#[test]
fn a_robot_whose_sensors_are_silent_from_the_start_does_not_get_far() {
    for ticks_before in [0, 100] {
        let mut drive = Drive::new(line_of_sight(), &wheels_only(), limits(), 1);
        drive.is_lost = |_| true;
        drive.autopilot.command(ahead());
        for _ in 0..ticks_before {
            drive.time = Micros(drive.time.0.saturating_add(TICK.0));
            drive.rover.advance(drive.time).unwrap();
            while drive.rover.next().unwrap().is_some() {}
        }
        let output = drive.steps(2);
        assert!(output.status.state.is_some());
        assert_eq!(output.actuators, WheelRates::default());
        assert!(speed_of(&drive).abs() < 0.01, "{} m/s", speed_of(&drive));
        let way = drive.place().norm();
        assert!(way < 0.10, "{way} m");
    }
}

/// Motion capture shows the motion too, and so the robot goes on without its IMU.
#[test]
fn a_robot_that_loses_its_imu_goes_on_with_motion_capture() {
    let sensors = Sensors {
        has_imu: true,
        ..motion_capture_only()
    };
    let mut drive = Drive::new(line_of_sight(), &sensors, limits(), 1);
    drive.autopilot.command(ahead());
    assert_healthy(&drive.steps(3).status);
    drive.is_lost = |event| matches!(event.sample, SensorSample::Imu(_));
    for _ in 0..200 {
        assert_healthy(&drive.step().status);
    }
    assert!((speed_of(&drive) - SPEED).abs() < 0.05, "{} m/s", speed_of(&drive));
}

/// Somebody stands in the way of the cameras. The robot stops, and goes on when they see it again.
#[test]
fn a_robot_that_only_has_motion_capture_stops_without_it() {
    let mut drive = Drive::new(line_of_sight(), &motion_capture_only(), limits(), 1);
    drive.autopilot.command(ahead());
    for _ in 0..300 {
        assert_healthy(&drive.step().status);
    }
    drive.is_lost = |_| true;
    let output = drive.steps(1);
    let fault = output.status.state.map(|failure| failure.fault);
    assert!(
        matches!(fault, Some(ControlFault::Navigation(NavError::NoMotion { .. }))),
        "{fault:?}"
    );
    assert_eq!(output.actuators, WheelRates::default());
    assert!(speed_of(&drive).abs() < 0.01, "{} m/s", speed_of(&drive));

    drive.is_lost = |_| false;
    assert_healthy(&drive.steps(2).status);
    assert!((speed_of(&drive) - SPEED).abs() < 0.05, "{} m/s", speed_of(&drive));
}

#[test]
fn a_robot_with_two_sensors_can_do_without_one() {
    let both = Sensors {
        odometry: [Some(wheels()), Some(visual_odometry())],
        ..NOTHING
    };
    let losses: [fn(&SensorEvent) -> bool; 2] = [
        |event| matches!(event.sample, SensorSample::Odometry(sample) if sample.source == WHEELS),
        |event| matches!(event.sample, SensorSample::Odometry(sample) if sample.source == VISUAL),
    ];
    for is_lost in losses {
        let mut drive = Drive::new(line_of_sight(), &both, limits(), 1);
        let [first, rest @ ..] = track();
        drive.follow(&first);
        drive.is_lost = is_lost;
        let from_track: Vec<f64> = rest.iter().flat_map(|leg| drive.follow(leg)).collect();
        let off = rms(from_track.into_iter());
        assert!(off < 0.10, "{off} m");
    }
}

/// The limits that are right beside GNSS throw away what motion capture knows.
#[test]
fn limits_for_outdoors_make_motion_capture_worse() {
    let sensors = Sensors {
        fixes: Some(motion_capture()),
        ..wheels_only()
    };
    let lap = |limits| {
        let mut drive = Drive::new(line_of_sight(), &sensors, limits, 1);
        drive.lap();
        let status = drive.step().status;
        assert!(status.outside.get(FIXES, Aid::Position).unwrap().trouble.is_none());
        rms(drive.lap().into_iter())
    };
    let (indoors, outdoors) = (lap(limits()), lap(OutsideLimits::default()));
    println!("{indoors:.3} m with limits for indoors, {outdoors:.3} m with those for outdoors");
    assert!(2.0 * indoors < outdoors, "{indoors} m and {outdoors} m");
}

#[test]
fn a_step_at_the_same_time_or_with_a_stamp_in_the_future_changes_nothing() {
    let mut drive = Drive::new(line_of_sight(), &wheels_only(), limits(), 1);
    drive.autopilot.command(ahead());
    let before = drive.steps(1);
    let again = drive.autopilot.step(drive.time, &[], &mut |_| {});
    assert_eq!(again, before);

    let later = Micros(drive.time.0.saturating_add(1_000_000));
    let geometry = DifferentialDrive::new(meters(0.033), meters(0.16)).unwrap();
    let noise = strapdown::WheelNoise {
        rate: turning(0.1),
        sideways: meters_per_second(0.01),
    };
    let event = SensorEvent {
        measured_at: later,
        available_at: later,
        sample: SensorSample::Odometry(geometry.odometry(WHEELS, WheelRates::default(), noise)),
    };
    let output = drive.autopilot.step(drive.time, &[event], &mut |_| {});
    let fault = output.status.event.map(|failure| failure.fault);
    assert!(matches!(
        fault,
        Some(ControlFault::Navigation(NavError::TimeMismatch { .. }))
    ));
    assert_eq!(output.actuators, before.actuators);
}

#[test]
fn limits_that_are_not_positive_are_refused() {
    let drive = Drive::new(line_of_sight(), &wheels_only(), limits(), 1);
    for bad in [0.0, -1.0, f64::NAN] {
        for outside in [
            OutsideLimits {
                position: meters(bad),
                ..limits()
            },
            OutsideLimits {
                velocity: meters_per_second(bad),
                ..limits()
            },
        ] {
            let made = Autopilot::new(
                drive.autopilot.estimator().clone(),
                PathFollower::new(line_of_sight()),
                TurnToHeading::new(Time::new::<time::second>(0.4), turning(2.0)).unwrap(),
                DifferentialRobot::new(&DifferentialRobotProperties {
                    drive: DifferentialDrive::new(meters(0.033), meters(0.16)).unwrap(),
                    max_wheel_rate: turning(20.0),
                    max_turn_rate: turning(2.0),
                })
                .unwrap(),
                AutopilotConfig {
                    plane: plane(),
                    start_actuators: WheelRates::default(),
                    samples_per_command: 2,
                    outside,
                },
            );
            assert!(matches!(made.err(), Some(ControlFault::Setting(_))));
        }
    }
}

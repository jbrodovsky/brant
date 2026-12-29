//! Whole missions of a small robot on wheels, with the commander, the navigation and the sensors of an aircraft.

use brant_flight::orientate::vehicle::path::LineOfSight;
use brant_flight::strapdown::uom::si::{angular_velocity, length, velocity};
use brant_flight::{
    Armed, Commander, CommanderConfig, CommanderStatus, DifferentialRobot, DifferentialRobotManoeuvres,
    DifferentialRobotPilot, DifferentialRobotProperties, Failsafe, Fences, Geofence, LostLimits, Manoeuvre, Mission,
    MissionItem, Mode, NavigationFrame, NotReady, OutsideLimits, PathFollower, Place, Request, TurnToHeading,
    lost_limits,
};
use strapdown::estimate::gaussian::Ekf;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::{AngularVelocity, Velocity};
use strapdown::{
    Alignment, AlignmentConfig, BiasSigmas, DifferentialDrive, HealthLimits, Ins, Micros, NavError, PlanarPose, Plant,
    SensorEvent, SensorSample, SensorSource, StartState, WheelRates,
};
use strapdown_physics::{DifferentialRover, RoverConfig, Seed, SensorSuite, SimulatedPlant};

use crate::sensing::{
    InsWith, State, ekf, health_limits, ins_config, magnetic_field, meters, meters_per_second, plane, seconds,
    sensor_errors, start_sigmas,
};

/// Along the lines, in m/s.
const SPEED: f64 = 1.0;
/// From one step to the next, 250 times a second as for an aircraft.
const SAMPLE: Micros = Micros(4_000);

type RobotCommander = Commander<
    InsWith<Ekf<State>>,
    LineOfSight<f64>,
    TurnToHeading,
    DifferentialRobotPilot,
    fn(&StartState) -> Result<InsWith<Ekf<State>>, NavError>,
>;

/// What is true at one moment, and what the commander says about it.
struct Moment {
    time: f64,
    armed: Armed,
    /// North and east of the start, in metres.
    place: Vector2<f64>,
    /// In m/s.
    speed: f64,
}

/// A drive, and how it goes on.
struct Drive {
    rover: DifferentialRover,
    commander: RobotCommander,
    geometry: DifferentialDrive,
    /// Says which events never come.
    is_lost: fn(&SensorEvent) -> bool,
    moments: Vec<Moment>,
}

fn turning(radians_per_second: f64) -> AngularVelocity {
    AngularVelocity::new::<angular_velocity::radian_per_second>(radians_per_second)
}

fn numbers() -> DifferentialRobotManoeuvres {
    DifferentialRobotManoeuvres {
        line_speed: meters_per_second(SPEED),
        slowing_time: seconds(2.0),
        arrival_distance: meters(1.0),
        still_speed: meters_per_second(0.3),
        still_time: seconds(1.0),
        waiting_time: seconds(60.0),
    }
}

fn make_ekf(start: &StartState) -> Result<InsWith<Ekf<State>>, NavError> {
    Ins::new(ekf(start.mean(), &start.covariance()?), start.time, ins_config())
}

impl Drive {
    fn new(items: &[MissionItem], seed: u64) -> Self {
        // Wheels of 20 cm, half a metre apart.
        let geometry = DifferentialDrive::new(meters(0.1), meters(0.5)).unwrap();
        let config = RoverConfig {
            fastest_wheel: turning(20.0),
            imu_interval: Some(SAMPLE),
            magnetic_field: Some(magnetic_field()),
            ..RoverConfig::new(plane(), geometry)
        };
        let suite = SensorSuite::new(sensor_errors(), Seed::single(seed)).unwrap();
        let rover = DifferentialRover::new(config, suite, Micros(0), PlanarPose::default()).unwrap();
        let mut commander = commander(geometry);
        commander.load(Mission::new(items).unwrap()).unwrap();
        Self {
            rover,
            commander,
            geometry,
            is_lost: |_| false,
            moments: Vec::new(),
        }
    }

    /// Waits until the robot can be armed, and arms it.
    fn arm(&mut self) {
        for _ in 0..15_000 {
            self.step();
            if self.commander.request(Request::Arm).is_ok() {
                return;
            }
        }
        panic!("it was never ready");
    }

    /// Until the next sample, and the step that follows.
    fn step(&mut self) -> CommanderStatus {
        let now = Micros(self.rover.time().0.saturating_add(SAMPLE.0));
        self.rover.advance(now).unwrap();
        let mut events = Vec::new();
        while let Some(event) = self.rover.next().unwrap() {
            if !(self.is_lost)(&event) {
                events.push(event);
            }
        }
        let output = self.commander.step(now, &events, &mut |_| {});
        self.rover.command(&output.actuators).unwrap();
        if let CommanderStatus::Armed(armed) = output.status {
            let pose = self.rover.pose();
            let (speed, _): (Velocity, _) = self.geometry.motion(self.rover.wheel_rates());
            self.moments.push(Moment {
                time: now.as_seconds(),
                armed,
                place: Vector2::new(pose.north.get::<length::meter>(), pose.east.get::<length::meter>()),
                speed: speed.get::<velocity::meter_per_second>(),
            });
        }
        output.status
    }

    /// Until this is so, or until it is disarmed.
    fn until(&mut self, is_so: impl Fn(&Moment) -> bool) {
        for _ in 0..200_000 {
            if matches!(self.step(), CommanderStatus::Disarmed(_)) || self.moments.last().is_some_and(&is_so) {
                return;
            }
        }
        panic!("it goes on and on");
    }

    fn finish(&mut self) {
        self.until(|_| false);
    }

    fn last(&self) -> &Moment {
        self.moments.last().unwrap()
    }

    fn modes(&self) -> Vec<Mode> {
        let mut modes: Vec<_> = self.moments.iter().map(|moment| moment.armed.stage.mode).collect();
        modes.dedup();
        modes
    }
}

fn commander(drive: DifferentialDrive) -> RobotCommander {
    let sigmas = start_sigmas();
    let biases = BiasSigmas {
        accel: sigmas.accel_bias,
        gyro: sigmas.gyro_bias,
        baro: sigmas.baro_bias,
        mag: sigmas.mag_bias,
    };
    let ins = ins_config();
    let config = CommanderConfig {
        frame: NavigationFrame::Geodetic,
        actuators_off: WheelRates::default(),
        samples_per_command: 5,
        health_limits: health_limits(),
        // An aircraft goes on until 50 m, because it can't just stop.
        lost_limits: LostLimits::from(HealthLimits {
            position: meters(3.0),
            ..lost_limits().uncertainty
        }),
        return_height: meters(40.0),
        outside: OutsideLimits::default(),
    };
    let robot = DifferentialRobot::new(&DifferentialRobotProperties {
        drive,
        max_wheel_rate: turning(20.0),
        max_turn_rate: turning(1.5),
    });
    Commander::new(
        Alignment::new(ins, AlignmentConfig::new(&ins.noise, biases)).unwrap(),
        make_ekf as fn(&StartState) -> _,
        PathFollower::new(LineOfSight::new(2.0).unwrap()),
        TurnToHeading::new(seconds(0.5), turning(1.5)).unwrap(),
        DifferentialRobotPilot::new(robot.unwrap(), numbers()).unwrap(),
        config,
    )
    .unwrap()
}

fn waypoint(north: f64, east: f64, height: f64) -> MissionItem {
    MissionItem::Waypoint {
        north: meters(north),
        east: meters(east),
        height: meters(height),
    }
}

/// One that an aircraft could fly as well, with its heights.
fn mission() -> [MissionItem; 6] {
    [
        MissionItem::TakeOff { height: meters(30.0) },
        waypoint(40.0, 0.0, 30.0),
        waypoint(40.0, 30.0, 60.0),
        MissionItem::Loiter {
            duration: seconds(20.0),
            radius: meters(50.0),
        },
        MissionItem::Return,
        MissionItem::Land,
    ]
}

#[test]
fn a_robot_drives_the_mission_of_an_aircraft() {
    for seed in 1..=5 {
        let mut drive = Drive::new(&mission(), seed);
        drive.arm();
        drive.finish();
        assert_eq!(drive.modes(), [Mode::TakeOff, Mode::Mission, Mode::Return, Mode::Land]);
        assert!(drive.moments.iter().all(|moment| moment.armed.failsafe.is_none()));
        // Its fixes are off by 1.5 m along each axis, and it is there when it is within a metre by its navigation.
        for (north, east) in [(40.0, 0.0), (40.0, 30.0)] {
            let place = Vector2::new(north, east);
            let nearest = drive.moments.iter().map(|moment| (moment.place - place).norm());
            let nearest = nearest.fold(f64::INFINITY, f64::min);
            assert!(nearest < 3.0, "{seed}: {nearest} m from {place}");
        }
        assert!(drive.last().place.norm() < 3.0, "{seed}: {}", drive.last().place);
        assert!(drive.last().speed.abs() < 0.01);
        // Where a boat would hold its place, it stands.
        let loiter: Vec<_> = drive
            .moments
            .iter()
            .filter(|moment| matches!(moment.armed.stage.manoeuvre, Manoeuvre::Loiter { .. }))
            .collect();
        let stood = loiter.iter().skip(250).all(|moment| moment.speed.abs() < 0.01);
        let lasted = loiter.last().unwrap().time - loiter.first().unwrap().time;
        assert!(stood && (lasted - 20.0).abs() < 0.1, "{lasted} s");
    }
}

#[test]
fn a_robot_holds_goes_on_and_turns_back() {
    let mut drive = Drive::new(&mission(), 1);
    drive.arm();
    drive.until(|now| now.place.x > 20.0);
    drive.commander.request(Request::Hold).unwrap();
    let asked = drive.last().time;
    drive.until(|now| now.time > asked + 5.0);
    assert!(drive.last().speed.abs() < 0.01 && drive.last().place.x < 21.5);
    drive.commander.request(Request::Continue).unwrap();
    drive.until(|now| now.place.y > 10.0);
    drive.commander.request(Request::Return).unwrap();
    drive.finish();
    let farthest = drive.moments.iter().map(|moment| moment.place.y).fold(0.0, f64::max);
    assert!(farthest < 12.0, "{farthest} m");
    assert!(drive.last().place.norm() < 3.0, "{}", drive.last().place);
}

/// An aircraft comes down then. The robot stops, and nothing on it says that it descends to anywhere.
#[test]
fn a_robot_that_is_lost_stops_and_goes_on_when_it_knows_its_place_again() {
    let mut drive = Drive::new(&[mission()[0], waypoint(400.0, 0.0, 30.0), MissionItem::Land], 1);
    drive.arm();
    drive.until(|now| now.place.x > 20.0);
    drive.is_lost = |event| matches!(event.sample, SensorSample::Gnss(_));
    drive.until(|now| now.armed.failsafe.is_some());
    assert!(matches!(drive.last().armed.failsafe, Some(Failsafe::NavigationLost(_))));
    let stopped = drive.last().time;
    drive.until(|now| now.time > stopped + 5.0);
    let place = drive.last().place;
    assert!(drive.last().speed.abs() < 0.01);

    drive.is_lost = |_| false;
    drive.until(|now| now.armed.stage.mode == Mode::Mission);
    assert!((drive.last().place - place).norm() < 0.01);
    drive.finish();
    assert!(
        (drive.last().place - Vector2::new(400.0, 0.0)).norm() < 3.0,
        "{}",
        drive.last().place
    );
}

#[test]
fn a_robot_that_stays_lost_is_disarmed_where_it_stands() {
    let mut drive = Drive::new(&[mission()[0], waypoint(400.0, 0.0, 30.0), MissionItem::Land], 1);
    drive.arm();
    drive.until(|now| now.place.x > 20.0);
    drive.is_lost = |event| matches!(event.sample, SensorSample::Gnss(_));
    drive.until(|now| now.armed.failsafe.is_some());
    let stopped = drive.last().time;
    drive.finish();
    let waited = drive.last().time - stopped;
    assert!((waited - 60.0).abs() < 0.1, "{waited} s");
}

/// The rest of the path is out of the question, and so the robot doesn't start.
#[test]
fn a_robot_refuses_a_mission_that_leads_through_a_fence() {
    let mut drive = Drive::new(&mission(), 1);
    let place = |north, east| Place {
        north: meters(north),
        east: meters(east),
    };
    let house = [place(15.0, -5.0), place(25.0, -5.0), place(25.0, 5.0), place(15.0, 5.0)];
    let fence = Geofence::keep_out(&house).unwrap();
    let origin = crate::sensing::origin();
    drive
        .commander
        .set_fences(Fences::new(origin, &[fence]).unwrap())
        .unwrap();
    let status = (0..5_000).map(|_| drive.step()).last().unwrap();
    let CommanderStatus::Disarmed(disarmed) = status else {
        panic!("it was armed")
    };
    let why: NotReady = disarmed.ready.unwrap_err();
    assert!(why.to_string().contains("fence"), "{why}");
}

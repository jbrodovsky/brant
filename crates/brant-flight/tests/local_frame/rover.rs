//! The simulated robot with its commander.

use brant_flight::orientate::vehicle::path::LineOfSight;
use brant_flight::{
    Armed, Commander, CommanderConfig, CommanderStatus, DifferentialRobot, DifferentialRobotManoeuvres,
    DifferentialRobotPilot, DifferentialRobotProperties, Disarmed, LocalAlignment, LocalAlignmentConfig, LocalPose,
    Mission, MissionItem, Mode, NavigationFrame, OutsideLimits, PathFollower, Request, TurnToHeading, lost_limits,
};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::{Angle, AngularVelocity, Length, Time, Velocity};
use strapdown::uom::si::{angle, angular_velocity, length, time, velocity};
use strapdown::{
    DifferentialDrive, HealthLimits, Micros, NavError, PlanarConfig, PlanarNavigator, PlanarPose, PlanarStart, Plant,
    SensorEvent, SensorSource, SourceId, StartState, TangentPlane, Vec3, WheelRates,
};
use strapdown_physics::{
    DifferentialRover, ImuErrors, OdometryErrors, PoseErrors, RoverConfig, Seed, SensorErrors, SensorSuite,
    SimulatedPlant,
};

/// From one step to the next.
const TICK: Micros = Micros(10_000);
pub(crate) const CAPTURE: SourceId = SourceId(3);

pub(crate) type MakeNavigator = fn(&StartState) -> Result<PlanarNavigator, NavError>;
pub(crate) type RobotCommander =
    Commander<PlanarNavigator, LineOfSight<f64>, TurnToHeading, DifferentialRobotPilot, MakeNavigator, LocalAlignment>;

pub(crate) fn meters(number: f64) -> Length {
    Length::new::<length::meter>(number)
}

pub(crate) fn degrees(number: f64) -> Angle {
    Angle::new::<angle::degree>(number)
}

fn meters_per_second(number: f64) -> Velocity {
    Velocity::new::<velocity::meter_per_second>(number)
}

fn turning(radians_per_second: f64) -> AngularVelocity {
    AngularVelocity::new::<angular_velocity::radian_per_second>(radians_per_second)
}

fn drive() -> DifferentialDrive {
    DifferentialDrive::new(meters(0.033), meters(0.16)).unwrap()
}

/// On wheels whose size and distance are known to 0.5 %.
fn encoders() -> OdometryErrors {
    OdometryErrors {
        source: SourceId(1),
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

/// Motion capture that begins to see the robot `first_at`.
pub(crate) fn motion_capture(first_at: Micros) -> PoseErrors {
    PoseErrors {
        source: CAPTURE,
        position: meters(0.002),
        heading: Some(degrees(0.5)),
        lever_arm: Vec3::zeros(),
        interval: Micros(20_000),
        first_at,
        delay: Micros(30_000),
    }
}

/// Where the robot stands: north, east, and where it points, in metres and degrees.
pub(crate) fn pose([north, east, heading]: [f64; 3]) -> LocalPose {
    LocalPose {
        position: Vec3::north_east_down::<length::meter>(north, east, 0.0),
        heading: degrees(heading),
        ..LocalPose::default()
    }
}

pub(crate) fn config() -> CommanderConfig<WheelRates> {
    CommanderConfig {
        frame: NavigationFrame::Local,
        actuators_off: WheelRates::default(),
        samples_per_command: 2,
        health_limits: HealthLimits::default(),
        lost_limits: lost_limits(),
        return_height: Length::default(),
        outside: OutsideLimits {
            position: meters(0.005),
            velocity: meters_per_second(0.01),
            ..OutsideLimits::default()
        },
    }
}

/// On a plane with the same axes and the same origin as the frame.
fn navigator(start: &StartState) -> Result<PlanarNavigator, NavError> {
    navigator_on(TangentPlane::local(), start)
}

pub(crate) fn navigator_on(plane: TangentPlane, start: &StartState) -> Result<PlanarNavigator, NavError> {
    let place = TangentPlane::local().to_local(&start.position);
    let attitude = TangentPlane::local().axes().inverse() * start.attitude;
    let start = PlanarStart {
        time: start.time,
        pose: PlanarPose {
            north: meters(place.si().x),
            east: meters(place.si().y),
            heading: attitude.roll_pitch_heading().heading,
        },
        position_sigma: start.sigmas.position,
        heading_sigma: start.sigmas.heading,
    };
    PlanarNavigator::new(PlanarConfig::new(plane), start)
}

pub(crate) fn commander(alignment: LocalAlignmentConfig, config: CommanderConfig<WheelRates>) -> RobotCommander {
    commander_with(alignment, config, navigator)
}

pub(crate) fn commander_with(
    alignment: LocalAlignmentConfig,
    config: CommanderConfig<WheelRates>,
    make_navigator: MakeNavigator,
) -> RobotCommander {
    let robot = DifferentialRobot::new(&DifferentialRobotProperties {
        drive: drive(),
        max_wheel_rate: turning(20.0),
        max_turn_rate: turning(2.0),
    });
    let seconds = Time::new::<time::second>;
    let numbers = DifferentialRobotManoeuvres {
        line_speed: meters_per_second(0.5),
        slowing_time: seconds(1.0),
        arrival_distance: meters(0.1),
        still_speed: meters_per_second(0.05),
        still_time: seconds(1.0),
        waiting_time: seconds(10.0),
    };
    Commander::new(
        LocalAlignment::new(alignment).unwrap(),
        make_navigator,
        PathFollower::new(LineOfSight::new(0.25).unwrap()),
        TurnToHeading::new(seconds(0.4), turning(2.0)).unwrap(),
        DifferentialRobotPilot::new(robot.unwrap(), numbers).unwrap(),
        config,
    )
    .unwrap()
}

pub(crate) fn waypoint(north: f64, east: f64) -> MissionItem {
    MissionItem::Waypoint {
        north: meters(north),
        east: meters(east),
        height: meters(1.0),
    }
}

/// Along these places, from where the robot is armed, and then `end`.
pub(crate) fn mission(places: &[[f64; 2]], end: &[MissionItem]) -> Mission {
    let mut items = vec![MissionItem::TakeOff { height: meters(1.0) }];
    items.extend(places.iter().map(|[north, east]| waypoint(*north, *east)));
    items.extend_from_slice(end);
    Mission::new(&items).unwrap()
}

/// What is true at one moment while the robot is armed, and what the commander says about it.
pub(crate) struct Moment {
    /// In seconds.
    pub(crate) time: f64,
    pub(crate) armed: Armed,
    /// North and east of the origin of the frame, in metres.
    pub(crate) place: Vector2<f64>,
}

/// A robot in a room, and how its drive goes on.
pub(crate) struct Robot {
    rover: DifferentialRover,
    pub(crate) commander: RobotCommander,
    /// Says which events never come.
    pub(crate) is_lost: fn(&SensorEvent) -> bool,
    pub(crate) moments: Vec<Moment>,
}

impl Robot {
    /// One that truly is `there`: north, east, and where it points, in metres and degrees.
    pub(crate) fn new(
        [north, east, heading]: [f64; 3],
        capture: Option<PoseErrors>,
        commander: RobotCommander,
    ) -> Self {
        let errors = SensorErrors {
            odometry: [Some(encoders()), None],
            pose: capture,
            ..SensorErrors::new(ImuErrors::bmi088())
        };
        let suite = SensorSuite::new(errors, Seed::single(1)).unwrap();
        let config = RoverConfig {
            imu_interval: None,
            ..RoverConfig::new(TangentPlane::local(), drive())
        };
        let there = PlanarPose {
            north: meters(north),
            east: meters(east),
            heading: degrees(heading),
        };
        Self {
            rover: DifferentialRover::new(config, suite, Micros(0), there).unwrap(),
            commander,
            is_lost: |_| false,
            moments: Vec::new(),
        }
    }

    pub(crate) fn place(&self) -> Vector2<f64> {
        let pose = self.rover.pose();
        Vector2::new(pose.north.get::<length::meter>(), pose.east.get::<length::meter>())
    }

    /// Until the next step, with the events of the sensors and `more`.
    pub(crate) fn step_with(&mut self, more: &[SensorEvent]) -> CommanderStatus {
        let now = Micros(self.rover.time().0.saturating_add(TICK.0));
        self.rover.advance(now).unwrap();
        let mut events = more.to_vec();
        while let Some(event) = self.rover.next().unwrap() {
            if !(self.is_lost)(&event) {
                events.push(event);
            }
        }
        let output = self.commander.step(now, &events, &mut |_| {});
        self.rover.command(&output.actuators).unwrap();
        if let CommanderStatus::Armed(armed) = output.status {
            self.moments.push(Moment {
                time: now.as_seconds(),
                armed,
                place: self.place(),
            });
        }
        output.status
    }

    pub(crate) fn time(&self) -> Micros {
        self.rover.time()
    }

    /// Stands for so many seconds, and gives the last status.
    pub(crate) fn wait(&mut self, seconds: u32) -> Disarmed {
        let mut last = None;
        for _ in 0..seconds.saturating_mul(100) {
            last = Some(self.step_with(&[]));
        }
        match last {
            Some(CommanderStatus::Disarmed(disarmed)) => disarmed,
            other => panic!("{other:?}"),
        }
    }

    /// Goes on for so many seconds, armed.
    pub(crate) fn wait_armed(&mut self, seconds: u32) {
        for _ in 0..seconds.saturating_mul(100) {
            let status = self.step_with(&[]);
            assert!(matches!(status, CommanderStatus::Armed(_)), "{status:?}");
        }
    }

    /// Loads `mission`, and arms the robot for it.
    pub(crate) fn arm(&mut self, mission: &Mission) {
        self.commander.load(*mission).unwrap();
        self.step_with(&[]);
        self.commander.request(Request::Arm).unwrap();
        self.moments.clear();
    }

    /// Until this is so. If it is disarmed before that, this gives why.
    pub(crate) fn until(&mut self, is_so: impl Fn(&Moment) -> bool) -> Option<Disarmed> {
        for _ in 0..60_000 {
            if let CommanderStatus::Disarmed(disarmed) = self.step_with(&[]) {
                return Some(disarmed);
            }
            if self.moments.last().is_some_and(&is_so) {
                return None;
            }
        }
        panic!("it goes on and on");
    }

    /// Until it is disarmed.
    pub(crate) fn finish(&mut self) -> Disarmed {
        self.until(|_| false).unwrap()
    }

    pub(crate) fn last(&self) -> &Moment {
        self.moments.last().unwrap()
    }

    pub(crate) fn modes(&self) -> Vec<Mode> {
        let mut modes: Vec<_> = self.moments.iter().map(|moment| moment.armed.stage.mode).collect();
        modes.dedup();
        modes
    }

    /// How close it came to this place, in metres north and east of the origin of the frame.
    pub(crate) fn nearest_to(&self, [north, east]: [f64; 2]) -> f64 {
        let place = Vector2::new(north, east);
        let distances = self.moments.iter().map(|moment| (moment.place - place).norm());
        distances.fold(f64::INFINITY, f64::min)
    }
}

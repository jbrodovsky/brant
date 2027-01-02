//! The autopilot of the robot: a commander on the navigation of a floor, which is nowhere on the Earth or at a place there.

use std::f64::consts::SQRT_2;
use std::mem;

use brant::loops::each_loop_of;
use brant::mavlink::VehicleKind;
use brant::orientate::vehicle::path::LineOfSight;
use brant::world::MotionSensors;
use brant::{
    Armed, Commander, CommanderConfig, CommanderStatus, ControlFault, ControlLoop, DifferentialRobot,
    DifferentialRobotManoeuvres, DifferentialRobotPilot, DifferentialRobotProperties, Disarmed, Doubts, Failsafe,
    HeadingSpeed, LocalPose, LostLimits, Mission, MissionItem, Mode, NavigationFrame, OutsideLimits, PathFollower,
    PositionSource, Refusal, Request, SourceRanking, SpeedTurn, TurnToHeading, lost_limits,
};
use strapdown::nalgebra::Matrix2;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{Angle, AngularVelocity, Length, Time, Velocity};
use strapdown::uom::si::length::{centimeter, meter};
use strapdown::uom::si::time::second;
use strapdown::uom::si::velocity::{centimeter_per_second, meter_per_second};
use strapdown::{
    DifferentialDrive, Estimator, Geodetic, HealthLimits, MeasurementReport, Micros, NavError, NavSolution,
    PlanarNavigator, PlanarPose, PlanarStart, SensorEvent, StartState, TangentPlane, Vec3, WheelRates,
};

use super::finder::MAP;
use super::place::FloorAlignment;
use super::sensors::refused;
use super::tuning::to_manoeuvres;
use super::{DriveConfig, DriveError};
use crate::config::{ManoeuvresConfig, MapConfig, MavlinkConfig, UnseenGround};
use crate::fly::{FenceOrigin, FlightError, GroundStation, Link, Pace, check_origin, fences_for, limits_of_a_robot};
use crate::planar::start_on;
use crate::scene::{FenceVolumes, PlannedPath};
use crate::signals::{LoopRecord, LoopsError};

/// Makes the navigation from where the robot is armed.
type MakeNavigator = Box<dyn Fn(&StartState) -> Result<PlanarNavigator, NavError>>;
type RobotCommander =
    Commander<PlanarNavigator, LineOfSight<f64>, TurnToHeading, DifferentialRobotPilot, MakeNavigator, FloorAlignment>;

/// The robot never turns faster than this, in rad/s. That is twice what its guide asks for.
const FASTEST_TURN: f64 = 2.0;

/// The program beside the robot that speaks to a ground station.
struct GroundLink {
    link: Link,
    /// Makes the simulated time pass as the real one.
    pace: Pace,
    /// What has come over the line for the next step.
    from_outside: Vec<SensorEvent>,
}

impl GroundLink {
    fn open(config: &MavlinkConfig) -> Result<Self, FlightError> {
        let ground_station = GroundStation::open(config, VehicleKind::Rover)?;
        Ok(Self {
            link: Link::to_ground_station(ground_station),
            pace: Pace::new(config)?,
            from_outside: Vec::new(),
        })
    }
}

/// Refuses a ground station that a robot on this `plane` can't have.
pub(super) fn check_ground_station(config: &MavlinkConfig, plane: &TangentPlane) -> Result<(), DriveError> {
    let refused = |error| DriveError::GroundStation(Box::new(error));
    check_origin(config, plane.is_local()).map_err(refused)?;
    Pace::new(config).map(drop).map_err(refused)
}

/// Drives the robot as its guide says, with a [`Commander`]: the same one that flies aircraft, with all its failsafes.
///
/// With a ground station, whoever is there arms the robot, and has it go on a mission or steers it. Otherwise,
/// the robot is armed at its start. Its mission only has a place to stay, because nobody knows the way before the robot has seen the
/// rooms. So the commander holds, and whoever knows the way [steers](Commander::steer) it.
pub(super) struct Pilot {
    commander: Box<RobotCommander>,
    wheels: DifferentialDrive,
    /// What the commander wants the wheels to do.
    rates: WheelRates,
    solution: NavSolution,
    pose: PlanarPose,
    /// Whether the robot is nowhere on the Earth.
    is_local: bool,
    /// How far the north of the floor plan is clockwise of the commander's. On the Earth, that one is north where the robot was armed.
    /// Near a pole, this is another way than at the origin of the plan.
    north: Angle,
    /// The time from one step to the next.
    step: Micros,
    now: Micros,
    is_holding: bool,
    failsafe: Option<Failsafe>,
    was_armed: bool,
    /// Whether [`Self::new_mission`] has given its mission.
    has_told_mission: bool,
    /// How it was disarmed, once it is.
    end: Option<End>,
    ground: Option<GroundLink>,
}

/// How a robot was disarmed.
struct End {
    why: String,
    /// Whether that was meant to be: it was told to stop, or its mission was over.
    is_good: bool,
}

impl Pilot {
    /// Arms the robot on these `wheels` at the `start` on the floor `plane`, which nothing has measured. What its motion
    /// `sensors` are like, its navigation is told. How well it has to know its state, `limits` says.
    pub(super) fn arm(
        manoeuvres: DifferentialRobotManoeuvres,
        wheels: DifferentialDrive,
        sensors: &MotionSensors,
        plane: TangentPlane,
        start: &PlanarStart,
        limits: Limits,
    ) -> Result<Self, DriveError> {
        let mut commander = commander(manoeuvres, wheels, sensors, plane, start, limits)?;
        // Goals are places on the map, so that is what the navigation has to fit first. Tags and all else are in reserve.
        commander.rank_sources(SourceRanking::new(&[PositionSource::Outside(MAP)])?);
        commander.load(stay()?)?;
        commander.request(Request::Arm)?;
        Self::with(commander, None, wheels, sensors, plane, start)
    }

    /// Lets the ground station of the `config` arm and command the robot.
    pub(super) fn wait_for(
        config: &MavlinkConfig,
        manoeuvres: DifferentialRobotManoeuvres,
        wheels: DifferentialDrive,
        sensors: &MotionSensors,
        plane: TangentPlane,
        start: &PlanarStart,
        limits: Limits,
    ) -> Result<Self, DriveError> {
        let refused = |error| DriveError::GroundStation(Box::new(error));
        let origin = if plane.is_local() {
            FenceOrigin::OfTheFrame
        } else {
            FenceOrigin::At(Geodetic::from_ecef(&plane.to_ecef(&Vec3::zeros()))?)
        };
        let fences = fences_for(config, origin, false).map_err(refused)?;
        let mut commander = commander(manoeuvres, wheels, sensors, plane, start, limits)?;
        commander.rank_sources(SourceRanking::new(&[PositionSource::Outside(MAP)])?);
        commander.set_fences(fences)?;
        let ground = GroundLink::open(config).map_err(refused)?;
        Self::with(commander, Some(ground), wheels, sensors, plane, start)
    }

    fn with(
        commander: Box<RobotCommander>,
        ground: Option<GroundLink>,
        wheels: DifferentialDrive,
        sensors: &MotionSensors,
        plane: TangentPlane,
        start: &PlanarStart,
    ) -> Result<Self, DriveError> {
        let navigator = sensors.navigator_on(plane, *start)?;
        Ok(Self {
            commander,
            wheels,
            rates: WheelRates::default(),
            solution: navigator.solution(),
            pose: navigator.pose(),
            is_local: plane.is_local(),
            north: Angle::default(),
            step: Micros(0),
            now: start.time,
            is_holding: false,
            failsafe: None,
            was_armed: false,
            has_told_mission: false,
            end: None,
            ground,
        })
    }

    /// Rolls and turns like this until the time `until`. While a failsafe has the robot stand, that changes nothing.
    pub(super) fn steer(&mut self, speeds: &SpeedTurn, until: Micros) -> Result<(), DriveError> {
        // The law turns the robot to a heading. In the next step, it will point there by itself.
        let command = HeadingSpeed {
            heading: self.pose.heading + self.north + (speeds.turn_rate * self.step.as_time()).into(),
            rate: speeds.turn_rate,
            speed: speeds.speed,
        };
        match self.commander.steer(command, until) {
            Err(Refusal::Fault(fault)) => Err(fault.into()),
            Ok(()) | Err(_) => Ok(()),
        }
    }

    /// Whether whoever started the drive wants it to end.
    pub(super) fn is_stopped(&self) -> bool {
        self.ground.as_ref().is_some_and(|ground| ground.pace.is_stopped())
    }

    /// Shows `see` the control loops of the robot.
    pub(super) fn each_loop(&self, see: &mut dyn FnMut(ControlLoop<'_>)) {
        self.commander.each_loop(see);
    }

    /// Goes through the commander once, with all that has come since the last time.
    pub(super) fn step(
        &mut self,
        now: Micros,
        events: &[SensorEvent],
        report: &mut dyn FnMut(MeasurementReport),
    ) -> Result<(), DriveError> {
        self.step = now.since(self.now).unwrap_or_default();
        self.now = now;
        let output = match &mut self.ground {
            Some(ground) => {
                if ground.pace.wait_until(now) {
                    ground.link.drop_what_waits();
                }
                let mut all = mem::take(&mut ground.from_outside);
                all.extend_from_slice(events);
                self.commander.step(now, &all, report)
            }
            None => self.commander.step(now, events, report),
        };
        self.rates = output.actuators;
        if let Some(navigator) = self.commander.estimator() {
            (self.solution, self.pose) = (navigator.solution(), navigator.pose());
        }
        match output.status {
            CommanderStatus::Armed(armed) => self.go_on(&armed)?,
            CommanderStatus::Disarmed(disarmed) if self.was_armed => {
                self.is_holding = false;
                let failsafe = self.failsafe;
                self.end.get_or_insert_with(|| End {
                    why: why(&disarmed, failsafe),
                    is_good: disarmed.failed.is_none() && disarmed.gave_up.is_none() && failsafe.is_none(),
                });
            }
            CommanderStatus::Disarmed(_) => {}
        }
        if let Some(ground) = &mut self.ground {
            ground.from_outside = ground
                .link
                .exchange(now, &output.status, self.commander.as_mut())
                .map_err(|error| DriveError::Line(Box::new(error)))?;
        }
        Ok(())
    }

    fn go_on(&mut self, armed: &Armed) -> Result<(), DriveError> {
        self.was_armed = true;
        self.failsafe = armed.failsafe;
        self.is_holding = armed.stage.mode == Mode::Hold;
        if let Some(state) = armed.state.filter(|_| !self.is_local) {
            self.north = state.attitude.roll_pitch_heading().heading - self.pose.heading;
        }
        if armed.stage.mode == Mode::Mission && self.ground.is_none() {
            self.commander.request(Request::Hold)?;
        }
        Ok(())
    }

    /// Ends the drive where the robot is. It is disarmed once it stands.
    pub(super) fn land(&mut self) {
        // If a failsafe is about to do the same, this is refused.
        self.commander.request(Request::Land).ok();
    }

    /// The mission that a ground station has the robot armed for, once, with the plane that its places are on.
    pub(super) fn new_mission(&mut self) -> Result<Option<(TangentPlane, PlannedPath)>, NavError> {
        if self.has_told_mission || !self.was_armed || self.ground.is_none() {
            return Ok(None);
        }
        self.has_told_mission = true;
        let Some((mission, start)) = self.commander.mission().zip(self.commander.start_state()) else {
            return Ok(None);
        };
        let plane = self.commander.frame().plane_at(&start.position)?;
        Ok(Some((plane, PlannedPath::of(mission).at_the_bottom())))
    }

    /// The fences of the robot, on this `plane` if they have none.
    pub(super) fn fences(&self, plane: TangentPlane) -> (TangentPlane, FenceVolumes) {
        let fences = self.commander.fences();
        (fences.plane().unwrap_or(plane), fences.into())
    }

    /// What the commander wants the wheels to do now.
    pub(super) fn wanted(&self) -> SpeedTurn {
        let (speed, turn_rate) = self.wheels.motion(self.rates);
        SpeedTurn { speed, turn_rate }
    }

    /// Where the navigation has the robot, and the time of that.
    pub(super) const fn pose(&self) -> (Micros, PlanarPose) {
        (self.solution.time, self.pose)
    }

    pub(super) const fn solution(&self) -> &NavSolution {
        &self.solution
    }

    /// How well the navigation knows where the robot is: the standard deviation of north and east together.
    pub(super) fn known_to(&self) -> Length {
        Length::new::<meter>(self.position_covariance().trace().sqrt())
    }

    /// The same as the covariance of north and east, in metres.
    pub(super) fn position_covariance(&self) -> Matrix2<f64> {
        self.solution
            .position_covariance
            .si()
            .fixed_view::<2, 2>(0, 0)
            .into_owned()
    }

    /// Whether the robot can be steered.
    pub(super) const fn is_holding(&self) -> bool {
        self.is_holding
    }

    /// Why the robot was disarmed, once it is.
    pub(super) fn end(&self) -> Option<&str> {
        self.end.as_ref().map(|end| end.why.as_str())
    }

    /// Whether it was disarmed as somebody wanted.
    pub(super) fn has_ended_well(&self) -> bool {
        self.end.as_ref().is_some_and(|end| end.is_good)
    }

    /// From now on, the ground station can only watch.
    pub(super) const fn say_goodbye(&mut self) {
        if let Some(ground) = &mut self.ground {
            ground.link.close();
        }
    }
}

/// The start of a robot that is known to 1 cm and half a degree.
pub(super) fn exactly_at(pose: PlanarPose) -> PlanarStart {
    PlanarStart {
        time: Micros(0),
        pose,
        position_sigma: Length::new::<centimeter>(1.0),
        heading_sigma: Angle::new::<degree>(0.5),
    }
}

/// The largest uncertainty that a robot may start with on its map. The config says it for each axis, and the limits are for north and
/// east together.
fn largest_at_start() -> (Length, Angle) {
    let along_each_axis = Length::new::<meter>(MapConfig::LARGEST_POSITION_SIGMA_M);
    (
        along_each_axis * SQRT_2,
        Angle::new::<degree>(MapConfig::LARGEST_HEADING_SIGMA_DEG),
    )
}

/// From when on the robot isn't sure where it is: it doesn't set out then. That is a little more than it may start with. What nothing
/// has measured for a while is still good, because its wheels know how far they have rolled.
fn health_limits() -> HealthLimits {
    let (position, heading) = largest_at_start();
    HealthLimits {
        position: 1.1 * position,
        heading: 1.5 * heading,
        ..HealthLimits::default()
    }
}

/// It stops where it is once it has been this uncertain for 5 s, until something finds it: 51 cm and 20 degrees. The limits for aircraft are 50 m and 45 degrees. A
/// robot that doesn't know its place to half a metre could be on the other side of a wall, or miss a door that is 1 m wide.
///
/// On open ground, there is neither, and half a metre is what an ordinary receiver is good to. There the limits for aircraft hold, and
/// what the lidar sees keeps the robot from whatever stands around.
fn limits_to_stop() -> LostLimits {
    let (position, heading) = largest_at_start();
    LostLimits::from(HealthLimits {
        position: 1.2 * position,
        velocity: Velocity::new::<meter_per_second>(1.0),
        heading: 2.0 * heading,
        ..lost_limits().uncertainty
    })
}

/// From when on a robot doesn't set out, and from when on it stops.
pub(super) type Limits = (HealthLimits, LostLimits);

/// Those of `config`. What it doesn't say depends on whether the robot keeps off unseen ground.
pub(super) fn limits_of(config: &DriveConfig) -> Result<Limits, DriveError> {
    let lost = match config.route.unseen_ground {
        UnseenGround::Closed => limits_to_stop(),
        UnseenGround::Open => lost_limits(),
    };
    limits_of_a_robot(&config.arming, &config.failsafe, (health_limits(), lost)).map_err(refused)
}

fn commander(
    manoeuvres: DifferentialRobotManoeuvres,
    wheels: DifferentialDrive,
    sensors: &MotionSensors,
    plane: TangentPlane,
    start: &PlanarStart,
    (health_limits, lost_limits): Limits,
) -> Result<Box<RobotCommander>, DriveError> {
    let assigned = LocalPose {
        position: Vec3::north_east_down::<meter>(start.pose.north.get::<meter>(), start.pose.east.get::<meter>(), 0.0),
        heading: start.pose.heading,
        position_sigma: start.position_sigma,
        heading_sigma: start.heading_sigma,
    };
    let sensors = *sensors;
    let make_navigator: MakeNavigator = Box::new(move |start| sensors.navigator_on(plane, start_on(&plane, start)));
    let config = CommanderConfig {
        frame: NavigationFrame::of(&plane),
        actuators_off: WheelRates::default(),
        samples_per_command: 1,
        health_limits,
        lost_limits,
        return_height: Length::default(),
        outside: OutsideLimits {
            position: Length::new::<centimeter>(1.0),
            velocity: Velocity::new::<centimeter_per_second>(1.0),
            ..OutsideLimits::default()
        },
    };
    let commander = Commander::new(
        FloorAlignment::new(plane, assigned)?,
        make_navigator,
        follower()?,
        law()?,
        vehicle(wheels, manoeuvres)?,
        config,
    )?;
    Ok(Box::new(commander))
}

fn follower() -> Result<PathFollower<LineOfSight<f64>>, ControlFault> {
    Ok(PathFollower::new(LineOfSight::new(0.25)?))
}

fn law() -> Result<TurnToHeading, ControlFault> {
    let fastest_turn = AngularVelocity::new::<radian_per_second>(FASTEST_TURN);
    Ok(TurnToHeading::new(Time::new::<second>(0.4), fastest_turn)?)
}

/// The control loops of a robot that doesn't run.
pub(crate) fn loops() -> Result<Vec<LoopRecord>, LoopsError> {
    // The wires are the same with all wheels.
    let wheels = DifferentialDrive::new(Length::new::<centimeter>(3.0), Length::new::<centimeter>(16.0))?;
    let vehicle = vehicle(wheels, to_manoeuvres(&ManoeuvresConfig::default()))?;
    let mut loops = Vec::new();
    each_loop_of(&follower()?, &law()?, &vehicle, &mut |shown| loops.push(shown.into()));
    Ok(loops)
}

fn vehicle(
    wheels: DifferentialDrive,
    manoeuvres: DifferentialRobotManoeuvres,
) -> Result<DifferentialRobotPilot, ControlFault> {
    let robot = DifferentialRobot::new(&DifferentialRobotProperties {
        drive: wheels,
        max_wheel_rate: AngularVelocity::new::<radian_per_second>(20.0),
        max_turn_rate: AngularVelocity::new::<radian_per_second>(FASTEST_TURN),
    })?;
    DifferentialRobotPilot::new(robot, manoeuvres)
}

/// A mission that goes nowhere. The height is one of an aircraft, which means nothing to a robot.
fn stay() -> Result<Mission, DriveError> {
    let one = Length::new::<meter>(1.0);
    let items = [
        MissionItem::TakeOff { height: one },
        MissionItem::Loiter {
            duration: Time::new::<second>(1.0),
            radius: one,
        },
        MissionItem::Land,
    ];
    Mission::new(&items).map_err(|_| Refusal::Fault(ControlFault::Setting("a mission that only stays")).into())
}

/// Why the robot was disarmed, in words that go on after a colon.
fn why(disarmed: &Disarmed, failsafe: Option<Failsafe>) -> String {
    let doubts = |doubts: Doubts| {
        let words: Vec<_> = doubts.iter().map(ToString::to_string).collect();
        words.join(", and ")
    };
    if let Some(failure) = disarmed.failed {
        return failure.fault.to_string();
    }
    let gave_up = disarmed.gave_up.map(doubts);
    gave_up
        .or_else(|| failsafe.map(|failsafe| failsafe.to_string()))
        .unwrap_or_else(|| "it was told to stop".to_owned())
}

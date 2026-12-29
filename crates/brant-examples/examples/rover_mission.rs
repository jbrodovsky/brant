//! A small robot on wheels drives a whole mission, the way that an aircraft flies one. On the way it loses GNSS.

use std::error::Error;
use std::io::{Write, stdout};
use std::iter;

use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::setup::{meters, meters_per_second, place, start_sigmas};
use brant_examples::x500::{Navigation, magnetic_field, navigation_config, navigation_from, plane, sensor_errors};
use brant_examples::{ExampleResult, wants_figure};
use brant_flight::orientate::vehicle::path::LineOfSight;
use brant_flight::{
    Armed, Commander, CommanderConfig, CommanderStatus, DifferentialRobot, DifferentialRobotManoeuvres,
    DifferentialRobotPilot, DifferentialRobotProperties, Disarmed, Fences, Geofence, LostLimits, Mission, MissionItem,
    NavigationFrame, OutsideLimits, PathFollower, Place, Request, TurnToHeading, lost_limits,
};
use strapdown::uom::si::f64::{AngularVelocity, Time};
use strapdown::uom::si::{angular_velocity, length, time};
use strapdown::{
    Alignment, AlignmentConfig, BiasSigmas, DifferentialDrive, HealthLimits, Micros, NavError, PlanarPose, Plant,
    SensorSample, SensorSource, StartState, WheelRates,
};
use strapdown_physics::{DifferentialRover, RoverConfig, Seed, SensorSuite, SimulatedPlant};

const SEED: u64 = 1;
/// The time from one step to the next.
const TICK: Micros = Micros(4_000);
/// The mission takes less than this.
const LONGEST: Micros = Micros(900_000_000);
/// To the north and to the east of the start, in metres.
const CORNERS: [(f64, f64); 4] = [(60.0, 0.0), (60.0, 50.0), (0.0, 50.0), (0.0, 0.0)];
/// A house, with some room around it.
const HOUSE: [(f64, f64); 4] = [(15.0, 10.0), (45.0, 10.0), (45.0, 40.0), (15.0, 40.0)];
/// There is no GNSS from this second to that one.
const OUTAGE: (f64, f64) = (100.0, 170.0);

type Navigator = fn(&StartState) -> Result<Navigation, NavError>;
type RobotCommander = Commander<Navigation, LineOfSight<f64>, TurnToHeading, DifferentialRobotPilot, Navigator>;

fn turning(number: f64) -> AngularVelocity {
    AngularVelocity::new::<angular_velocity::radian_per_second>(number)
}

fn seconds(number: f64) -> Time {
    Time::new::<time::second>(number)
}

/// Finds out where the robot stands and how.
fn alignment() -> Result<Alignment, NavError> {
    let (ins, sigmas) = (navigation_config(), start_sigmas());
    let biases = BiasSigmas {
        accel: sigmas.accel_bias,
        gyro: sigmas.gyro_bias,
        baro: sigmas.baro_bias,
        mag: sigmas.mag_bias,
    };
    Alignment::new(ins, AlignmentConfig::new(&ins.noise, biases))
}

/// Everything but the mission and the fence.
fn commander(drive: DifferentialDrive) -> Result<RobotCommander, Box<dyn Error>> {
    let config = CommanderConfig {
        frame: NavigationFrame::Geodetic,
        actuators_off: WheelRates::default(),
        samples_per_command: 5,
        health_limits: HealthLimits::default(),
        // --8<-- [start:limits]
        // An aircraft goes on until 50 m, because it can't just stop.
        lost_limits: LostLimits::from(HealthLimits {
            position: meters(3.0),
            ..lost_limits().uncertainty
        }),
        // --8<-- [end:limits]
        // The robot has no use for it.
        return_height: meters(0.0),
        outside: OutsideLimits::default(),
    };
    // --8<-- [start:pilot]
    let robot = DifferentialRobot::new(&DifferentialRobotProperties {
        drive,
        max_wheel_rate: turning(20.0),
        max_turn_rate: turning(1.5),
    })?;
    let pilot = DifferentialRobotPilot::new(
        robot,
        DifferentialRobotManoeuvres {
            line_speed: meters_per_second(1.0),
            slowing_time: seconds(2.0),
            arrival_distance: meters(1.0),
            still_speed: meters_per_second(0.3),
            still_time: seconds(1.0),
            waiting_time: seconds(60.0),
        },
    )?;
    let commander = Commander::new(
        alignment()?,
        navigation_from as Navigator,
        PathFollower::new(LineOfSight::new(2.0)?),
        TurnToHeading::new(seconds(0.5), turning(1.5))?,
        pilot,
        config,
    )?;
    // --8<-- [end:pilot]
    Ok(commander)
}

/// Once round the house, with a halt at the second corner. An aircraft would do it 10 m up.
fn mission() -> Result<Mission, Box<dyn Error>> {
    let height = meters(10.0);
    let [first, second, third, last] = CORNERS.map(|(north, east)| MissionItem::Waypoint {
        north: meters(north),
        east: meters(east),
        height,
    });
    let halt = MissionItem::Loiter {
        duration: seconds(10.0),
        radius: meters(20.0),
    };
    Ok(Mission::new(&[
        MissionItem::TakeOff { height },
        first,
        second,
        halt,
        third,
        last,
        MissionItem::Land,
    ])?)
}

fn around_the_house() -> Result<Fences, Box<dyn Error>> {
    let corners = HOUSE.map(|(north, east)| Place {
        north: meters(north),
        east: meters(east),
    });
    Ok(Fences::new(place()?, &[Geofence::keep_out(&corners)?])?)
}

/// What the commander does, in words.
fn in_words(armed: &Armed) -> String {
    let mode = format!("{:?}", armed.stage.mode).to_lowercase();
    let failsafe = armed.failsafe.as_ref();
    failsafe.map_or_else(|| mode.clone(), |failsafe| format!("{mode}, because {failsafe}"))
}

/// Places to the east and to the north of the start, in metres.
type Places = Vec<(f64, f64)>;

/// Where the robot truly was, from the arming to the end, and where it stood without GNSS.
fn drive(out: &mut impl Write) -> Result<(Places, Places), Box<dyn Error>> {
    // Wheels with a radius of 10 cm, half a metre apart.
    let wheels = DifferentialDrive::new(meters(0.1), meters(0.5))?;
    let config = RoverConfig {
        fastest_wheel: turning(20.0),
        imu_interval: Some(TICK),
        magnetic_field: Some(magnetic_field()),
        ..RoverConfig::new(plane()?, wheels)
    };
    let sensors = SensorSuite::new(sensor_errors(), Seed::single(SEED))?;
    let mut rover = DifferentialRover::new(config, sensors, Micros(0), PlanarPose::default())?;
    let mut commander = commander(wheels)?;
    commander.set_fences(around_the_house()?)?;
    commander.load(mission()?)?;

    let (mut places, mut waited) = (Places::new(), Places::new());
    let mut said = String::new();
    while rover.time() < LONGEST {
        rover.advance(Micros(rover.time().0.saturating_add(TICK.0)))?;
        let now = rover.time().as_seconds();
        let is_out = now >= OUTAGE.0 && now < OUTAGE.1;
        let mut events = Vec::new();
        while let Some(event) = rover.next()? {
            if !(is_out && matches!(event.sample, SensorSample::Gnss(_))) {
                events.push(event);
            }
        }
        let output = commander.step(rover.time(), &events, &mut |_report| {});
        let words = match &output.status {
            CommanderStatus::Disarmed(_) if !places.is_empty() => {
                writeln!(out, "{now:5.1} s: disarmed")?;
                return Ok((places, waited));
            }
            CommanderStatus::Disarmed(Disarmed { ready: Ok(()), .. }) => {
                commander.request(Request::Arm)?;
                "ready, so it is armed".to_owned()
            }
            CommanderStatus::Disarmed(_) => "finds out where it stands".to_owned(),
            CommanderStatus::Armed(armed) => {
                let pose = rover.pose();
                let place = (pose.east.get::<length::meter>(), pose.north.get::<length::meter>());
                places.push(place);
                if armed.failsafe.is_some() {
                    waited.push(place);
                }
                in_words(armed)
            }
        };
        if words != said {
            writeln!(out, "{now:5.1} s: {words}")?;
            said = words;
        }
        rover.command(&output.actuators)?;
    }
    Err("the robot is still on its way".into())
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let (places, waited) = drive(&mut out)?;
    if let Some((east, north)) = places.last() {
        writeln!(out, "{:.1} m from where it started", east.hypot(*north))?;
    }

    if wants_figure() {
        let planned = iter::once((0.0, 0.0)).chain(CORNERS.map(|(north, east)| (east, north)));
        let [first, ..] = HOUSE;
        let house = HOUSE.into_iter().chain([first]).map(|(north, east)| (east, north));
        let figure = Figure::new("east (m)", "north (m)")
            .equal_axes()
            .legend(Corner::Center)
            .line("keep out", Color::Orange, house)
            .dashed("the mission", Color::Grey, planned)
            .line("the robot", Color::Blue, places.into_iter().step_by(50))
            .dots("waits for GNSS", Color::Red, waited.into_iter().take(1));
        writeln!(out, "wrote {}", figure.save("rover_mission")?.display())?;
    }
    Ok(())
}

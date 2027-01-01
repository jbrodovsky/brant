//! A small robot on wheels that drives the same track with five different sets of sensors. Nothing else changes.

use std::error::Error;
use std::io::{Write, stdout};

use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::setup::{degrees, meters, meters_per_second};
use brant_examples::{ExampleResult, wants_figure};
use brant_flight::orientate::vehicle::path::LineOfSight;
use brant_flight::{
    Autopilot, AutopilotConfig, DifferentialRobot, DifferentialRobotProperties, Leg, OutsideLimits, PathFollower,
    PathPoint, Turn, TurnToHeading,
};
use strapdown::uom::si::f64::{AngularVelocity, Length, Time};
use strapdown::uom::si::{angular_velocity, length, time};
use strapdown::{
    DifferentialDrive, Micros, PlanarConfig, PlanarNavigator, PlanarPose, PlanarStart, Plant, SensorSource, SourceId,
    TangentPlane, Vec3, WheelRates,
};
use strapdown_physics::{
    DifferentialRover, ImuErrors, OdometryErrors, PoseErrors, RoverConfig, Seed, SensorErrors, SensorSuite,
};

const SEED: u64 = 2;
const LAPS: usize = 3;
/// The time from one step to the next.
const TICK: Micros = Micros(10_000);
/// Longer than any lap takes.
const END: Micros = Micros(300_000_000);

fn turning(number: f64) -> AngularVelocity {
    AngularVelocity::new::<angular_velocity::radian_per_second>(number)
}

/// Encoders at 50 Hz, on wheels whose size and distance are known to 0.5%.
fn wheels() -> OdometryErrors {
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

/// Visual odometry: 20 times a second, and 40 ms late. Only its result is simulated, speeds and a turn rate with noise. There
/// are no images.
fn visual_odometry() -> OdometryErrors {
    OdometryErrors {
        source: SourceId(2),
        forward: Some(meters_per_second(0.02)),
        right: Some(meters_per_second(0.02)),
        turn_rate: Some(turning(0.02)),
        interval: Micros(50_000),
        delay: Micros(40_000),
        ..wheels()
    }
}

/// Motion capture at 50 Hz, 30 ms late.
fn motion_capture() -> PoseErrors {
    PoseErrors {
        source: SourceId(3),
        position: meters(0.002),
        heading: Some(degrees(0.5)),
        lever_arm: Vec3::zeros(),
        interval: Micros(20_000),
        first_at: Micros(0),
        delay: Micros(30_000),
    }
}

/// A camera that sees a tag on the wall every two seconds, and needs 200 ms to find out where it was.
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
struct Sensors {
    name: &'static str,
    odometry: Option<OdometryErrors>,
    fixes: Option<PoseErrors>,
    has_imu: bool,
}

fn sets() -> [Sensors; 5] {
    let nothing = Sensors {
        name: "",
        odometry: None,
        fixes: None,
        has_imu: false,
    };
    [
        Sensors {
            name: "wheels",
            odometry: Some(wheels()),
            ..nothing
        },
        Sensors {
            name: "visual odo.",
            odometry: Some(visual_odometry()),
            ..nothing
        },
        Sensors {
            name: "wheels+tags",
            odometry: Some(wheels()),
            fixes: Some(tags()),
            ..nothing
        },
        Sensors {
            name: "IMU+mocap",
            fixes: Some(motion_capture()),
            has_imu: true,
            ..nothing
        },
        Sensors {
            name: "mocap",
            fixes: Some(motion_capture()),
            ..nothing
        },
    ]
}

/// It points to the east.
fn start() -> PlanarPose {
    PlanarPose {
        heading: degrees(90.0),
        ..PlanarPose::default()
    }
}

/// The simulated robot with its sensors, at rest.
fn robot(
    plane: TangentPlane,
    drive: DifferentialDrive,
    sensors: &Sensors,
) -> Result<DifferentialRover, Box<dyn Error>> {
    let errors = SensorErrors {
        odometry: [sensors.odometry, None],
        pose: sensors.fixes,
        ..SensorErrors::new(ImuErrors::bmi088())
    };
    let config = RoverConfig::new(plane, drive);
    let config = RoverConfig {
        imu_interval: config.imu_interval.filter(|_| sensors.has_imu),
        ..config
    };
    let suite = SensorSuite::new(errors, Seed::single(SEED))?;
    Ok(DifferentialRover::new(config, suite, Micros(0), start())?)
}

/// A place on the floor, in metres.
fn floor(north: f64, east: f64) -> PathPoint {
    PathPoint {
        north: meters(north),
        east: meters(east),
        height: meters(0.0),
    }
}

/// Two lines of 3 m to the east and back, with half a circle at each end.
fn track() -> [Leg; 4] {
    let half_turn = |east| Leg::Orbit {
        center: floor(-0.6, east),
        radius: meters(0.6),
        direction: Turn::Right,
        turns: Some(0.5),
    };
    let line = |from, to| Leg::Line { from, to };
    [
        line(floor(0.0, 0.0), floor(0.0, 3.0)),
        half_turn(3.0),
        line(floor(-1.2, 3.0), floor(-1.2, 0.0)),
        half_turn(0.0),
    ]
}

/// How far a place is from the track, in metres.
fn distance(north: f64, east: f64) -> f64 {
    let from_middle_line = (north + 0.6).hypot(east - east.clamp(0.0, 3.0));
    (from_middle_line - 0.6).abs()
}

/// Where the robot truly was, east and north in metres, with every tenth step.
type Track = Vec<(f64, f64)>;

/// Drives some laps, and gives the way of each.
fn drive(sensors: &Sensors) -> Result<Vec<Track>, Box<dyn Error>> {
    let speed = meters_per_second(0.3);
    // --8<-- [start:parts]
    let plane = TangentPlane::local();
    let start = PlanarStart {
        time: Micros(0),
        pose: start(),
        position_sigma: meters(0.01),
        heading_sigma: degrees(1.0),
    };
    let wheels = DifferentialDrive::new(meters(0.033), meters(0.16))?;
    let properties = DifferentialRobotProperties {
        drive: wheels,
        max_wheel_rate: turning(20.0),
        max_turn_rate: turning(2.0),
    };
    let config = AutopilotConfig {
        plane,
        start_actuators: WheelRates::default(),
        samples_per_command: 2,
        // Motion capture is good to millimetres.
        outside: OutsideLimits {
            position: meters(0.005),
            velocity: meters_per_second(0.01),
            ..OutsideLimits::default()
        },
    };
    let mut autopilot = Autopilot::new(
        PlanarNavigator::new(PlanarConfig::new(plane), start)?,
        PathFollower::new(LineOfSight::new(0.25)?),
        TurnToHeading::new(Time::new::<time::second>(0.4), properties.max_turn_rate)?,
        DifferentialRobot::new(&properties)?,
        config,
    )?;
    // --8<-- [end:parts]
    let mut robot = robot(plane, wheels, sensors)?;

    let mut now = Micros(0);
    let mut laps = Vec::new();
    for _ in 0..LAPS {
        let mut way = Track::new();
        for leg in track() {
            autopilot.follow(leg, speed)?;
            let mut is_there = false;
            while !is_there && now < END {
                // --8<-- [start:loop]
                now = Micros(now.0.saturating_add(TICK.0));
                robot.advance(now)?;
                let mut events = Vec::new();
                while let Some(event) = robot.next()? {
                    events.push(event);
                }
                let output = autopilot.step(now, &events, &mut |_report| {});
                robot.command(&output.actuators)?;
                // --8<-- [end:loop]
                let remaining = output.status.setpoint.and_then(|setpoint| setpoint.remaining);
                is_there = remaining.is_some_and(|way| way <= Length::default());
                if now.0.is_multiple_of(10 * TICK.0) {
                    let pose = robot.pose();
                    way.push((pose.east.get::<length::meter>(), pose.north.get::<length::meter>()));
                }
            }
        }
        laps.push(way);
    }
    Ok(laps)
}

/// The track itself, for the figure.
fn outline() -> Track {
    let half_circle = |east: f64, first: f64| {
        (0_u8..=30).map(move |step| {
            let (sine, cosine) = (first + f64::from(step) * 6.0).to_radians().sin_cos();
            (0.6_f64.mul_add(sine, east), 0.6_f64.mul_add(cosine, -0.6))
        })
    };
    let closed = half_circle(3.0, 0.0).chain(half_circle(0.0, 180.0));
    closed.chain([(3.0, 0.0)]).collect()
}

fn main() -> ExampleResult {
    let sets = sets();
    let drives = sets.iter().map(drive).collect::<Result<Vec<_>, _>>()?;

    let mut out = stdout().lock();
    writeln!(out, "Largest distance from the track in centimetres:")?;
    writeln!(out, "{:>12}{:>8}{:>8}{:>8}", "", "lap 1", "lap 2", "lap 3")?;
    for (set, laps) in sets.iter().zip(&drives) {
        write!(out, "{:>12}", set.name)?;
        for way in laps {
            let farthest = way.iter().map(|(east, north)| distance(*north, *east));
            write!(out, "{:>8.1}", 100.0 * farthest.fold(0.0, f64::max))?;
        }
        writeln!(out)?;
    }

    if wants_figure() {
        let colors = [Color::Blue, Color::Orange, Color::Green, Color::Purple, Color::Sky];
        let mut figure = Figure::new("east (m)", "north (m)").equal_axes().legend(Corner::Center);
        for ((set, laps), color) in sets.iter().zip(&drives).zip(colors) {
            figure = figure.line(set.name, color, laps.concat());
        }
        let figure = figure.dashed("track", Color::Black, outline());
        writeln!(out, "wrote {}", figure.save("on_wheels")?.display())?;
    }
    Ok(())
}

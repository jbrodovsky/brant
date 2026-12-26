//! A planner that has lost its mind drives a robot straight at the walls. A collision guard stops it each time.

use std::io::{Write, stdout};

use brant_examples::figure::{Color, Figure};
use brant_examples::{ExampleResult, wants_figure};
use brant_flight::{CollisionGuard, CollisionGuardConfig, Echo, GuardReason, RobotShape, SpeedTurn};
use brant_world::{FloorPlan, LidarConfig, LidarRobot, Seen, position};
use strapdown::SensorSample;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{AngularVelocity, Velocity};
use strapdown::uom::si::velocity::meter_per_second;
use strapdown_physics::Seed;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

/// Two minutes, in ticks of 10 ms.
const TICKS: u32 = 12_000;

/// Full speed ahead, whatever is there. Every six seconds, it turns for a while.
fn broken_planner(tick: u32) -> SpeedTurn {
    let turns = tick % 600 < 130;
    SpeedTurn {
        speed: Velocity::new::<meter_per_second>(if turns { 0.0 } else { 0.5 }),
        turn_rate: AngularVelocity::new::<radian_per_second>(if turns { 1.4 } else { 0.0 }),
    }
}

/// Gives the guard what a sensor saw.
fn show(guard: &mut CollisionGuard, seen: &Seen) {
    // --8<-- [start:sensors]
    match seen {
        Seen::Scan(scan) => guard.see(scan.view().beams().map(|beam| Echo {
            time: beam.time,
            angle: beam.angle,
            range: beam.range,
        })),
        Seen::Sensor(event) => {
            if let SensorSample::Odometry(wheels) = &event.sample
                && let (Some(speed), Some(turn_rate)) = (&wheels.forward, &wheels.turn_rate)
            {
                let rolled = SpeedTurn {
                    speed: speed.value,
                    turn_rate: turn_rate.value,
                };
                guard.roll(event.measured_at, &rolled);
            }
        }
    }
    // --8<-- [end:sensors]
}

/// How a drive went.
struct Drive {
    way: Vec<Vector2<f64>>,
    /// Where it was stopped, or ran into a wall.
    ends: Vec<Vector2<f64>>,
    touched: bool,
}

impl Drive {
    fn meters(&self) -> f64 {
        let steps = self.way.iter().zip(self.way.iter().skip(1));
        steps.map(|(from, to)| (to - from).norm()).sum()
    }
}

/// Drives for two minutes, or until the robot runs into a wall.
fn drive(has_guard: bool) -> Result<Drive> {
    let lidar = LidarConfig::ld19();
    let mut robot = LidarRobot::new(FloorPlan::office()?, lidar, Seed::single(1))?;
    // --8<-- [start:guard]
    let mut guard = CollisionGuard::new(&CollisionGuardConfig {
        smallest_range: lidar.smallest_range,
        ..CollisionGuardConfig::new(RobotShape::Round {
            radius: LidarRobot::radius(),
        })
    })?;
    // --8<-- [end:guard]
    let mut ends = Vec::new();
    let mut before = None;
    for tick in 0..TICKS {
        let wanted = broken_planner(tick);
        // --8<-- [start:check]
        let guarded = guard.check(robot.now(), &wanted);
        // --8<-- [end:check]
        let speeds = if has_guard { guarded.speeds } else { wanted };
        if has_guard && guarded.reason == Some(GuardReason::Blocked) && before != guarded.reason {
            ends.push(position(&robot.pose()));
        }
        before = guarded.reason;
        for seen in robot.go(speeds.speed, speeds.turn_rate)? {
            show(&mut guard, &seen);
        }
        if robot.is_at_a_wall()? {
            ends.push(position(&robot.pose()));
            break;
        }
    }
    Ok(Drive {
        way: robot.way().collect(),
        ends,
        touched: robot.is_at_a_wall()?,
    })
}

fn main() -> ExampleResult {
    let mut out = stdout().lock();
    let (without, with) = (drive(false)?, drive(true)?);
    for (name, drive) in [("without a guard", &without), ("with a guard   ", &with)] {
        let end = if drive.touched {
            "ran into a wall"
        } else {
            "touched nothing"
        };
        writeln!(out, "{name}: {end} in {:.1} m", drive.meters())?;
    }
    if wants_figure() {
        writeln!(
            out,
            "wrote {}",
            figure(&without, &with)?.save("collision_guard")?.display()
        )?;
    }
    Ok(())
}

fn figure(without: &Drive, with: &Drive) -> Result<Figure> {
    let drawn = |point: &Vector2<f64>| (point.y, point.x);
    let plan = FloorPlan::office()?;
    let figure = Figure::new("east (m)", "north (m)").equal_axes();
    let figure = plan.walls().iter().fold(figure, |figure, wall| {
        figure.line("", Color::Grey, [drawn(&wall.from), drawn(&wall.to)])
    });
    Ok(figure
        .line("with a guard", Color::Blue, with.way.iter().map(drawn))
        .small_dots("stopped here", Color::Blue, with.ends.iter().map(drawn))
        .line("without a guard", Color::Orange, without.way.iter().map(drawn))
        .small_dots("ran into a wall", Color::Orange, without.ends.iter().map(drawn)))
}

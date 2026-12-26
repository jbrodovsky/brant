//! Whether the collision guard keeps a robot off the walls when whatever tells it to drive has gone mad.
// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::ops::Range;

use brant_flight::{CollisionGuard, CollisionGuardConfig, Echo, RobotShape, SpeedTurn};
use brant_world::{FloorPlan, LidarConfig, LidarRobot, Seen};
use rand_chacha::ChaCha12Rng;
use rand_core::{Rng, SeedableRng};
use strapdown::SensorSample;
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{AngularVelocity, Velocity};
use strapdown::uom::si::velocity::meter_per_second;
use strapdown_physics::Seed;

/// A planner that has gone mad.
#[derive(Clone, Copy, Debug)]
enum Planner {
    /// Something else every so many ticks of 10 ms.
    Nonsense(u32),
    /// Always straight on at full speed, but for a turn of a second in every five.
    Bull,
}

fn between(rng: &mut impl Rng, low: f64, high: f64) -> f64 {
    low + (high - low) * f64::from(rng.next_u32()) / f64::from(u32::MAX)
}

impl Planner {
    fn plan(self, tick: u32, rng: &mut impl Rng, wanted: SpeedTurn) -> SpeedTurn {
        let (speed, turn) = match self {
            Self::Nonsense(ticks) if tick.is_multiple_of(ticks) => {
                (between(rng, -0.25, 0.75).min(0.5), between(rng, -1.5, 1.5))
            }
            Self::Bull if tick.is_multiple_of(500) => (0.0, between(rng, -1.5, 1.5)),
            Self::Bull if tick % 500 == 100 => (0.5, 0.0),
            _ => return wanted,
        };
        SpeedTurn {
            speed: Velocity::new::<meter_per_second>(speed),
            turn_rate: AngularVelocity::new::<radian_per_second>(turn),
        }
    }
}

/// How a run went.
#[derive(Debug)]
struct Run {
    touched: bool,
    /// How far it drove in metres.
    way: f64,
}

fn guard(lidar: &LidarConfig) -> CollisionGuard {
    let shape = RobotShape::Round {
        radius: LidarRobot::radius(),
    };
    let config = CollisionGuardConfig {
        smallest_range: lidar.smallest_range,
        ..CollisionGuardConfig::new(shape)
    };
    CollisionGuard::new(&config).unwrap()
}

fn show(guard: &mut CollisionGuard, seen: &Seen) {
    match seen {
        Seen::Scan(scan) => guard.see(scan.view().beams().map(|beam| Echo {
            time: beam.time,
            angle: beam.angle,
            range: beam.range,
        })),
        Seen::Sensor(event) => {
            if let SensorSample::Odometry(rolled) = &event.sample {
                let speeds = SpeedTurn {
                    speed: rolled.forward.unwrap().value,
                    turn_rate: rolled.turn_rate.unwrap().value,
                };
                guard.roll(event.measured_at, &speeds);
            }
        }
    }
}

/// Drives as the planner says for two minutes, or until the robot touches a wall.
fn drive(planner: Planner, lidar: LidarConfig, seed: u64, has_guard: bool) -> Run {
    let mut robot = LidarRobot::new(FloorPlan::office().unwrap(), lidar, Seed::single(seed)).unwrap();
    let mut guard = guard(&lidar);
    let mut rng = ChaCha12Rng::seed_from_u64(seed);
    let mut wanted = SpeedTurn::default();
    let mut touched = false;
    for tick in 0..12_000 {
        wanted = planner.plan(tick, &mut rng, wanted);
        let speeds = if has_guard {
            guard.check(robot.now(), &wanted).speeds
        } else {
            wanted
        };
        for seen in robot.go(speeds.speed, speeds.turn_rate).unwrap() {
            show(&mut guard, &seen);
        }
        touched = robot.is_at_a_wall().unwrap();
        if touched {
            break;
        }
    }
    let places = robot.way().zip(robot.way().skip(1));
    Run {
        touched,
        way: places.map(|(from, to)| (to - from).norm()).sum(),
    }
}

/// Checks that nothing is touched with any of the `seeds`, with each planner and each lidar. Each pair has a thread of its own.
fn check(seeds: &Range<u64>) {
    std::thread::scope(|scope| {
        for planner in [Planner::Nonsense(100), Planner::Nonsense(7), Planner::Bull] {
            for lidar in [LidarConfig::small(), LidarConfig::ld19()] {
                scope.spawn(move || check_one(planner, lidar, seeds));
            }
        }
    });
}

fn check_one(planner: Planner, lidar: LidarConfig, seeds: &Range<u64>) {
    let runs: Vec<_> = seeds.clone().map(|seed| drive(planner, lidar, seed, true)).collect();
    let touched: Vec<_> = seeds.clone().zip(&runs).filter(|(_, run)| run.touched).collect();
    assert!(touched.is_empty(), "{planner:?} touches a wall: {touched:?}");
    // It doesn't just stand there.
    let way = runs.iter().map(|run| run.way).sum::<f64>() / runs.len() as f64;
    assert!(way > 2.0, "{planner:?} drives only {way:.1} m");
    println!(
        "{planner:?}, {} beams: {way:.1} m in each of {} runs",
        lidar.beams,
        runs.len()
    );
}

#[test]
fn a_mad_planner_drives_into_no_wall() {
    check(&(0..2));
}

#[test]
#[ignore = "takes minutes: run it in release after a change of the guard"]
fn a_mad_planner_drives_into_no_wall_in_a_thousand_runs() {
    check(&(0..170));
}

#[test]
fn without_a_guard_it_would() {
    for planner in [Planner::Nonsense(100), Planner::Bull] {
        let touched = (0..5).filter(|seed| drive(planner, LidarConfig::small(), *seed, false).touched);
        assert!(touched.count() >= 4, "{planner:?}");
    }
}

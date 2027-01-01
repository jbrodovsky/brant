//! The lidar against rooms whose walls are known, and the plans that come with the crate.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use brant::world::{
    FloorPlan, GnssReceiver, Lean, Lidar, LidarConfig, LidarRobot, MotionSensors, Scan, Scene, Seen, Wall, WorldError,
    position,
};
use strapdown::nalgebra::{Vector2, Vector3};
use strapdown::uom::si::angle::{degree, radian};
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{Angle, AngularVelocity, Length, Time, Velocity};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::time::second;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::{
    Body, Covariance, Estimator, FixVelocity, Geodetic, GnssFix, LatitudeLongitude, LinearVelocity, Micros, NavError,
    OdometrySample, PlanarPose, PlanarStart, Reading, SensorEvent, SensorSample, SourceId, TangentPlane, Vec3,
};
use strapdown_physics::{GnssErrors, GnssLastingErrors, Seed};

const TICK: u64 = 10_000;

fn meters(number: f64) -> Length {
    Length::new::<meter>(number)
}

fn pose(north: f64, east: f64, heading: f64) -> PlanarPose {
    PlanarPose {
        north: meters(north),
        east: meters(east),
        heading: Angle::new::<radian>(heading),
    }
}

/// A square of 10 m around the origin.
fn square() -> Scene {
    let corners = [[-5.0, -5.0], [5.0, -5.0], [5.0, 5.0], [-5.0, 5.0]].map(Vector2::from);
    let ends = corners.iter().cycle().skip(1);
    let walls = corners.iter().zip(ends).map(|(from, to)| Wall { from: *from, to: *to });
    Scene::new(FloorPlan::new("square", PlanarPose::default(), walls.collect()).unwrap())
}

/// How far it is to the side of the square in this direction from the middle.
fn to_side_of_square(angle: f64) -> f64 {
    5.0 / angle.cos().abs().max(angle.sin().abs())
}

fn exact() -> LidarConfig {
    LidarConfig {
        noise: Length::default(),
        missing: 0.0,
        ..LidarConfig::small()
    }
}

/// Every scan within this many ticks, on a way that starts at time 0.
fn scans(config: LidarConfig, scene: &Scene, seed: u64, ticks: u64, way: impl Fn(f64) -> PlanarPose) -> Vec<Scan> {
    let mut lidar = Lidar::new(config, Seed::single(seed)).unwrap();
    let mut scans = Vec::new();
    for tick in 0..=ticks {
        let now = Micros(tick.saturating_mul(TICK));
        lidar.observe(now, &way(now.as_seconds()), scene).unwrap();
        while let Some(scan) = lidar.next_scan() {
            assert!(scan.available_at <= now);
            scans.push(scan);
        }
    }
    scans
}

fn still(_: f64) -> PlanarPose {
    PlanarPose::default()
}

#[test]
fn a_still_lidar_sees_the_walls_where_they_are() {
    let scans = scans(exact(), &square(), 1, 11, still);
    assert_eq!(scans.len(), 1);
    let view = scans[0].view();
    assert_eq!(view.beams().count(), 360);
    for beam in view.beams() {
        let expected = to_side_of_square(beam.angle.get::<radian>());
        assert!((beam.range.unwrap().get::<meter>() - expected).abs() < 1e-9);
    }
}

/// Each beam is from where the robot was when it went out. Here it drives and turns fast.
#[test]
fn the_scan_of_a_moving_robot_is_smeared() {
    let way = |seconds: f64| pose(0.5 * seconds, 0.0, 2.0 * seconds);
    let scans = scans(exact(), &square(), 1, 11, way);
    for beam in scans[0].view().beams() {
        let robot = way(beam.time.as_seconds());
        let direction = (robot.heading + beam.angle).get::<radian>();
        let north = robot.north.get::<meter>();
        // The distance to each side that the beam goes towards. The nearest one stops it.
        let to_north = (5.0 * direction.cos().signum() - north) / direction.cos();
        let to_east = 5.0 / direction.sin().abs();
        let range = beam.range.unwrap().get::<meter>();
        assert!((range - to_north.min(to_east)).abs() < 1e-6, "{beam:?}");
    }
    // In 100 ms it turns by 0.2 rad, so the first and the last beam are 11 degrees further apart than on a robot at rest.
    let last = scans[0].view().beams().last().unwrap();
    assert!((way(last.time.as_seconds()).heading.get::<degree>() - 11.4).abs() < 0.1);
}

/// The ranges of a scan in the middle of the square, by a lidar that leans all the time. Its beams are one degree apart, from the
/// back over the left, ahead and the right.
fn leaning_ranges(heading: f64, roll: f64, pitch: f64, height: f64) -> Vec<Option<f64>> {
    let mut lidar = Lidar::new(exact(), Seed::single(1)).unwrap();
    let lean = Lean {
        roll: Angle::new::<degree>(roll),
        pitch: Angle::new::<degree>(pitch),
        height: meters(height),
    };
    let pose = pose(0.0, 0.0, heading);
    for tick in 0..=11 {
        lidar
            .observe_leaning(Micros(u64::saturating_mul(tick, TICK)), &pose, &lean, &square())
            .unwrap();
    }
    let scan = lidar.next_scan().unwrap();
    let ranges = scan.view().ranges.iter();
    ranges.map(|range| range.map(|range| range.get::<meter>())).collect()
}

/// A multirotor that flies ahead points its nose down.
#[test]
fn a_lidar_that_leans_sees_walls_too_far_away_and_the_floor() {
    let close = |range: Option<f64>, expected: f64| {
        let range = range.unwrap();
        assert!((range - expected).abs() < 1e-9, "{range} and not {expected}");
    };
    let lean = 10_f64.to_radians();
    let [back, left, ahead, right] = [0, 90, 180, 270];
    // High up, only the walls ahead and behind are further away.
    let ranges = leaning_ranges(0.0, 0.0, -10.0, 100.0);
    close(ranges[ahead], 5.0 / lean.cos());
    close(ranges[back], 5.0 / lean.cos());
    close(ranges[left], 5.0);
    close(ranges[right], 5.0);
    // Low down, the beam ahead ends on the floor, and the one behind goes up. So it does with its nose to the east.
    for heading in [0.0, FRAC_PI_2] {
        let ranges = leaning_ranges(heading, 0.0, -10.0, 0.5);
        close(ranges[ahead], 0.5 / lean.sin());
        close(ranges[back], 5.0 / lean.cos());
    }
    // One that leans to the right sees the floor there.
    let ranges = leaning_ranges(0.0, 10.0, 0.0, 0.5);
    close(ranges[right], 0.5 / lean.sin());
    close(ranges[left], 5.0 / lean.cos());
    close(ranges[ahead], 5.0);
}

#[test]
fn a_mounted_lidar_sees_from_its_own_place() {
    let config = LidarConfig {
        mounting: pose(0.2, -0.1, PI),
        ..exact()
    };
    // The robot points to the east, so the lidar is at 0.1 m north and 0.2 m east, and points to the west.
    let scans = scans(config, &square(), 1, 11, |_| pose(0.0, 0.0, FRAC_PI_2));
    let view = scans[0].view();
    let along = |angle: f64| {
        let beam = view.beams().min_by(|one, other| {
            let off = |beam: &brant::map::Beam| (beam.angle.get::<radian>() - angle).abs();
            off(one).total_cmp(&off(other))
        });
        beam.unwrap().range.unwrap().get::<meter>()
    };
    assert!((along(0.0) - 5.2).abs() < 1e-9);
    assert!((along(FRAC_PI_2) - 4.9).abs() < 1e-9);
}

#[test]
fn a_lidar_can_turn_to_the_left_and_see_only_ahead() {
    let config = LidarConfig {
        beams: 181,
        first_angle: Angle::new::<degree>(90.0),
        sweep: Angle::new::<degree>(-181.0),
        ..exact()
    };
    let scans = scans(config, &square(), 1, 11, |_| pose(0.0, 2.0, 0.0));
    let ranges = scans[0].view().ranges;
    assert_eq!(ranges.len(), 181);
    for (index, expected) in [(0, 3.0), (90, 5.0), (180, 7.0)] {
        assert!((ranges[index].unwrap().get::<meter>() - expected).abs() < 1e-9);
    }
}

#[test]
fn noise_and_missing_returns_are_as_stated() {
    let config = LidarConfig {
        noise: meters(0.02),
        missing: 0.05,
        ..LidarConfig::small()
    };
    let scans = scans(config, &square(), 3, 3_000, still);
    let beams: Vec<_> = scans
        .iter()
        .flat_map(|scan| scan.view().beams().collect::<Vec<_>>())
        .collect();
    let errors: Vec<_> = beams
        .iter()
        .filter_map(|beam| Some(beam.range?.get::<meter>() - to_side_of_square(beam.angle.get::<radian>())))
        .collect();
    let missing = 1.0 - errors.len() as f64 / beams.len() as f64;
    let deviation = (errors.iter().map(|error| error * error).sum::<f64>() / errors.len() as f64).sqrt();
    assert!((missing - 0.05).abs() < 0.002, "{missing}");
    assert!((deviation / 0.02 - 1.0).abs() < 0.01, "{deviation}");
}

#[test]
fn nothing_is_seen_too_near_or_too_far() {
    let config = LidarConfig {
        smallest_range: meters(1.0),
        largest_range: meters(6.0),
        ..exact()
    };
    let scans = scans(config, &square(), 1, 11, |_| pose(4.5, 0.0, 0.0));
    let ranges = scans[0].view().ranges;
    // Ahead at 0.5 m, at the sides at 5 m, and behind at 9.5 m.
    assert_eq!((ranges[180], ranges[0]), (None, None));
    assert!(ranges[90].is_some());
}

#[test]
fn the_same_seed_gives_the_same_scans() {
    let office = Scene::new(FloorPlan::office().unwrap());
    let start = office.plan().start();
    let way = |seconds: f64| PlanarPose {
        east: start.east + meters(0.4 * seconds),
        ..start
    };
    let run = |seed| scans(LidarConfig::small(), &office, seed, 1_000, way);
    let first = run(7);
    assert_eq!(first.len(), 99);
    assert_eq!(first, run(7));
    assert_ne!(first, run(8));
}

/// A cupboard changes what the beams see that meet it, and nothing else.
#[test]
fn one_more_wall_leaves_the_other_beams_as_they_were() {
    let empty = square();
    let mut walls = empty.plan().walls().to_vec();
    walls.push(Wall {
        from: Vector2::new(2.0, -0.5),
        to: Vector2::new(2.0, 0.5),
    });
    let furnished = Scene::new(FloorPlan::new("", PlanarPose::default(), walls).unwrap());
    let run = |scene| scans(LidarConfig::small(), scene, 1, 100, still);
    let (without, with) = (run(&empty), run(&furnished));
    for (without, with) in without.iter().zip(&with) {
        let changed = without
            .view()
            .beams()
            .zip(with.view().beams())
            .filter(|(one, other)| one != other);
        // It covers 28 degrees.
        assert!((20..=30).contains(&changed.count()));
    }
}

#[test]
fn time_does_not_run_backwards() {
    let mut lidar = Lidar::new(exact(), Seed::single(1)).unwrap();
    let scene = square();
    lidar.observe(Micros(TICK), &still(0.0), &scene).unwrap();
    let result = lidar.observe(Micros(0), &still(0.0), &scene);
    let expected = NavError::TimeMismatch {
        expected: Micros(TICK),
        found: Micros(0),
    };
    assert_eq!(result, Err(expected));
    let nowhere = lidar.observe(Micros(TICK), &pose(f64::NAN, 0.0, 0.0), &scene);
    assert_eq!(nowhere, Err(NavError::NonFinite { what: "robot pose" }));
}

#[test]
fn settings_that_make_no_sense_are_refused() {
    let small = LidarConfig::small();
    for config in [
        LidarConfig { beams: 0, ..small },
        LidarConfig {
            turn: Micros(0),
            ..small
        },
        LidarConfig {
            largest_range: meters(0.1),
            ..small
        },
        LidarConfig {
            noise: meters(-0.1),
            ..small
        },
        LidarConfig {
            missing: f64::NAN,
            ..small
        },
        LidarConfig { missing: 5.0, ..small },
        LidarConfig {
            sweep: Angle::default(),
            ..small
        },
    ] {
        assert!(Lidar::new(config, Seed::single(1)).is_err(), "{config:?}");
    }
    assert!(FloorPlan::new("", PlanarPose::default(), Vec::new()).is_err());
}

#[test]
fn a_robot_touches_a_wall_with_its_outline() {
    let scene = square();
    for (north, touches) in [(4.6, false), (4.75, true), (-4.75, true)] {
        assert_eq!(
            scene.is_touched_by(meters(0.3), &pose(north, 0.0, 0.0)).unwrap(),
            touches
        );
    }
    assert!(scene.is_touched_by(meters(0.0), &PlanarPose::default()).is_err());
}

#[test]
fn the_ways_through_the_plans_touch_no_wall() {
    for plan in [
        FloorPlan::office(),
        FloorPlan::corridor(),
        FloorPlan::ring(),
        FloorPlan::floor(),
    ] {
        let plan = plan.unwrap();
        let way = plan.way().to_vec();
        assert_ne!(way, [] as [Vector2<f64>; 0]);
        let scene = Scene::new(plan.clone());
        let mut robot = LidarRobot::new(plan, LidarConfig::small(), Seed::single(1)).unwrap();
        for place in way {
            robot.drive_to(place).unwrap();
        }
        for place in robot.way() {
            let pose = pose(place.x, place.y, 0.0);
            assert!(!scene.is_touched_by(LidarRobot::radius(), &pose).unwrap(), "{place:?}");
        }
    }
}

/// Its wheels are off by a few percent at most, and its lidar sees what is there.
#[test]
fn a_robot_has_wheels_and_a_lidar() {
    let mut robot = LidarRobot::new(FloorPlan::office().unwrap(), LidarConfig::small(), Seed::single(2)).unwrap();
    let start = robot.pose();
    let mut wheels = brant::world::navigator(start).unwrap();
    let mut scans = 0;
    for seen in robot.drive_to(Vector2::new(5.5, 12.0)).unwrap() {
        match seen {
            Seen::Sensor(event) => {
                wheels.handle(&event, &mut |_| {}).unwrap();
            }
            Seen::Scan(scan) => {
                assert!(scan.view().ranges.iter().flatten().count() > 300);
                scans += 1;
            }
        }
    }
    let off = (brant::world::position(&wheels.pose()) - brant::world::position(&robot.pose())).norm();
    assert!((0.001..0.8).contains(&off), "{off}");
    assert!(scans > 200, "{scans}");
}

#[test]
fn the_plans_that_come_with_it_are_closed_and_have_room_at_the_start() {
    for plan in [
        FloorPlan::office(),
        FloorPlan::corridor(),
        FloorPlan::ring(),
        FloorPlan::floor(),
    ] {
        let scene = Scene::new(plan.unwrap());
        let start = scene.plan().start();
        let name = scene.plan().name();
        assert!(scene.clearance(&start) > meters(0.5), "{name}");
        for step in 0..3_600 {
            let direction = Angle::new::<radian>(f64::from(step) * TAU / 3_600.0);
            assert!(
                scene.distance(&start, direction, meters(60.0)).is_some(),
                "{name}: {step}"
            );
        }
    }
}

/// From the middle of the corridor, a lidar can't see its ends, and what it sees is the same a metre further on.
#[test]
fn a_corridor_does_not_show_how_far_one_has_come() {
    let scene = Scene::new(FloorPlan::corridor().unwrap());
    let ranges = |north: f64| {
        let scans = scans(exact(), &scene, 1, 11, |_| pose(north, 1.0, 0.0));
        scans[0].view().ranges.to_vec()
    };
    let (here, further) = (ranges(18.0), ranges(19.0));
    assert!(here.iter().any(Option::is_none));
    for (here, further) in here.iter().zip(&further) {
        let off = here.unwrap_or_default() - further.unwrap_or_default();
        assert!(off.get::<meter>().abs() < 1e-6);
    }
}

#[test]
fn a_plan_with_a_misspelt_key_is_refused() {
    let text = "wall = [[[0.0, 0.0], [1.0, 0.0]]]";
    assert!(matches!(FloorPlan::from_toml(text), Err(WorldError::Toml(_))));
    let missing = FloorPlan::load("no such file.toml");
    assert!(matches!(missing, Err(WorldError::Read { .. })));
}

#[test]
fn a_wall_needs_two_corners() {
    for wall in ["[]", "[[1.0, 1.0]]", "[[nan, 1.0]]"] {
        let text =
            format!("walls = [[[0.0, 0.0], [1.0, 0.0]], {wall}]\nname = \"\"\nstart = {{ north = 0.0, east = 0.0 }}");
        let plan = FloorPlan::from_toml(&text);
        assert!(
            matches!(plan, Err(WorldError::Number(NavError::Invalid { .. }))),
            "{plan:?}"
        );
    }
}

#[test]
fn a_robot_drives_to_no_place_that_is_none() {
    // It looks to the east at the start. An infinite place then lies in a finite direction.
    let mut robot = LidarRobot::new(FloorPlan::office().unwrap(), LidarConfig::small(), Seed::single(1)).unwrap();
    let start = robot.pose();
    for number in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for place in [[number, 1.0], [1.0, number], [number; 2]].map(Vector2::from) {
            assert!(matches!(robot.drive_to(place), Err(NavError::NonFinite { .. })));
            assert!(matches!(robot.steer(&start, place), Err(NavError::NonFinite { .. })));
        }
        let lost = robot.steer(&pose(1.0, 1.0, number), Vector2::new(1.0, 1.0));
        assert!(matches!(lost, Err(NavError::NonFinite { .. })));
    }
    assert_eq!(robot.now(), Micros(0));
}

#[test]
fn a_lidar_stops_where_the_clock_ends() {
    let config = LidarConfig { beams: 4, ..exact() };
    // Two turns fit in, and the third doesn't.
    let start = u64::MAX - 250_000;
    let mut lidar = Lidar::new(config, Seed::single(1)).unwrap();
    for now in [start, u64::MAX, u64::MAX] {
        lidar.observe(Micros(now), &still(0.0), &square()).unwrap();
    }
    let found = std::iter::from_fn(|| lidar.next_scan()).count();
    assert_eq!(found, 2);
    // As short as a turn can be, and as late.
    let config = LidarConfig {
        turn: Micros(1),
        ..config
    };
    let mut lidar = Lidar::new(config, Seed::single(1)).unwrap();
    lidar.observe(Micros(u64::MAX), &still(0.0), &square()).unwrap();
    assert!(std::iter::from_fn(|| lidar.next_scan()).count() <= 1);
}

#[test]
fn a_very_long_turn_has_all_its_beams_on_time() {
    let turn = u64::MAX / 2;
    let config = LidarConfig {
        beams: 4,
        turn: Micros(turn),
        delay: Micros(0),
        ..exact()
    };
    let mut lidar = Lidar::new(config, Seed::single(1)).unwrap();
    for now in [0, turn] {
        lidar.observe(Micros(now), &still(0.0), &square()).unwrap();
    }
    let scan = lidar.next_scan().unwrap();
    assert_eq!(scan.available_at, Micros(turn));
    let times: Vec<_> = scan.view().beams().map(|beam| beam.time.0).collect();
    let expected = (0..4_u128).map(|beam| u64::try_from(u128::from(turn) * beam / 4).unwrap());
    assert_eq!(times, expected.collect::<Vec<_>>());
}

#[test]
fn a_beam_into_the_open_meets_nothing_however_far_it_may_go() {
    let wall = Wall {
        from: Vector2::new(1.0, -1.0),
        to: Vector2::new(1.0, 1.0),
    };
    let scene = Scene::new(FloorPlan::new("", PlanarPose::default(), vec![wall]).unwrap());
    let everywhere = meters(f64::INFINITY);
    let to = |angle: f64| scene.distance(&PlanarPose::default(), Angle::new::<radian>(angle), everywhere);
    assert_eq!(to(PI), None);
    assert!((to(0.0).unwrap().get::<meter>() - 1.0).abs() < 1e-12);
    assert!(scene.clearance(&pose(f64::NAN, 0.0, 0.0)).is_nan());
}

/// Between two ticks too, on a way that bends.
#[test]
fn the_true_state_of_a_time_is_where_the_robot_was_then() {
    let mut robot = LidarRobot::new(FloorPlan::office().unwrap(), LidarConfig::small(), Seed::single(1)).unwrap();
    for _ in 0..100 {
        let (speed, turn_rate) = (
            Velocity::new::<meter_per_second>(0.5),
            AngularVelocity::new::<radian_per_second>(1.0),
        );
        robot.go(speed, turn_rate).unwrap();
    }
    let plane = TangentPlane::local();
    for time in [0, 10_000, 334_000, 773_333, 1_000_000].map(Micros) {
        let (state, pose) = (robot.true_state_at(time), robot.pose_at(time));
        let off = plane.to_local(&state.position).get::<meter>().xy() - position(&pose);
        assert!(off.norm() < 1e-6, "{time:?}: {off:?}");
        let ahead = plane.axes().inverse() * (state.attitude * Vec3::<Body, LinearVelocity>::from_si(Vector3::x()));
        let heading = ahead.si().y.atan2(ahead.si().x);
        assert!(
            (heading - pose.heading.get::<radian>()).abs() < 1e-6,
            "{time:?}: {heading}"
        );
    }
    let (now, later) = (Micros(1_000_000), Micros(1_040_000));
    assert_eq!(robot.true_state_at(later), robot.true_state_at(now));
}

/// A minute of fixes at one place would otherwise make it believe that it knows that to centimetres.
#[test]
fn a_robot_knows_that_its_receiver_is_off_for_long() {
    let place = LatitudeLongitude {
        latitude: Angle::new::<degree>(40.0),
        longitude: Angle::new::<degree>(-75.0),
    };
    let origin = Geodetic::new(place, meters(12.0)).unwrap();
    let slow = Reading {
        value: Velocity::default(),
        sigma: Velocity::new::<meter_per_second>(0.01),
    };
    let at_rest = OdometrySample {
        source: SourceId(1),
        forward: Some(slow),
        right: Some(slow),
        turn_rate: None,
    };
    let position_sigma_with = |lasting| {
        let errors = GnssErrors {
            lasting,
            ..GnssErrors::zed_f9p_rtk()
        };
        let sensors = MotionSensors {
            gnss: Some(GnssReceiver {
                errors,
                delay: Micros(0),
            }),
            ..MotionSensors::wheels()
        };
        let start = PlanarStart {
            time: Micros(0),
            pose: pose(0.0, 0.0, 0.0),
            position_sigma: meters(10.0),
            heading_sigma: Angle::new::<degree>(1.0),
        };
        let mut navigator = sensors.navigator_on(TangentPlane::new(origin), start).unwrap();
        let fix = GnssFix {
            position: origin.to_ecef(),
            position_covariance: Covariance::from_standard_deviations::<meter>([2.5; 3]),
            has_height: true,
            velocity: FixVelocity::None,
        };
        for tenth in 1..=600 {
            let time = Micros(tenth * 100_000);
            let mut samples = vec![SensorSample::Odometry(at_rest)];
            if tenth % 10 == 0 {
                samples.push(SensorSample::Gnss(fix));
            }
            for sample in samples {
                let event = SensorEvent {
                    measured_at: time,
                    available_at: time,
                    sample,
                };
                navigator.handle(&event, &mut |_| {}).unwrap();
            }
        }
        navigator.solution().position_covariance.standard_deviations::<meter>()[0]
    };
    let time_constant = Time::new::<second>(300.0);
    let lasting = GnssLastingErrors {
        position_ned: [1.5, 2.0, 3.0].map(meters),
        position_time_constant: time_constant,
        velocity_ned: [Velocity::default(); 3],
        velocity_time_constant: time_constant,
    };
    let (without, with) = (position_sigma_with(None), position_sigma_with(Some(lasting)));
    assert!(
        without < 1.0 && with > 1.5,
        "{without} m, and {with} m with a lasting error"
    );
}

//! How well a robot maps a building that it doesn't know.
// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use brant::map::{Cell, Mapper, MapperConfig, PoseHistory};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Seen, Wall, navigator, position, seen_from};
use strapdown::nalgebra::{Matrix3, Vector2};
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;
use strapdown::{Estimator, Micros, PlanarPose};
use strapdown_physics::Seed;

struct Drive {
    mapper: Mapper,
    /// How far off the pose on the map was after each scan, in metres.
    errors: Vec<f64>,
    /// How far it may have drifted by then where no walls held it: the standard deviation of north and east together, in metres.
    adrift: Vec<f64>,
    /// What each scan left unseen of where it was, as the same deviation. `None` if it showed nothing.
    unseen: Vec<Option<f64>>,
}

/// Drives through a building that nobody has a map of. The lidar sees this many metres far.
fn drive(plan: FloorPlan, way: &[Vector2<f64>], reach: f64) -> Drive {
    drive_with(1, plan, way, reach)
}

/// The same with other errors of the sensors.
fn drive_with(seed: u64, plan: FloorPlan, way: &[Vector2<f64>], reach: f64) -> Drive {
    let start = plan.start();
    let lidar = LidarConfig {
        largest_range: Length::new::<meter>(reach),
        ..LidarConfig::small()
    };
    let mut robot = LidarRobot::new(plan, lidar, Seed::single(seed)).unwrap();
    let mut seen = robot.wait(20).unwrap();
    for place in way {
        seen.extend(robot.drive_to(*place).unwrap());
    }
    // The wheels start at the origin, so their axes aren't those of the map.
    let mut wheels = navigator(PlanarPose::default()).unwrap();
    let mut history = PoseHistory::new(Micros(500_000));
    let mut mapper = Mapper::new(&start, MapperConfig::default()).unwrap();
    let (mut errors, mut adrift, mut unseen) = (Vec::new(), Vec::new(), Vec::new());
    for seen in seen {
        match seen {
            Seen::Sensor(event) => {
                wheels.handle(&event, &mut |_| {}).unwrap();
                history.push(event.available_at, wheels.pose()).unwrap();
            }
            Seen::Scan(scan) => {
                mapper.step(&scan.view(), |time| history.at(time).unwrap()).unwrap();
                let truth = robot.pose_at(scan.view().beams().last().unwrap().time);
                errors.push((position(&mapper.pose()) - position(&truth)).norm());
                let deviation = |covariance: Matrix3<f64>| (covariance.m11 + covariance.m22).sqrt();
                adrift.push(deviation(mapper.adrift()));
                unseen.push(mapper.unseen().map(deviation));
            }
        }
    }
    Drive {
        mapper,
        errors,
        adrift,
        unseen,
    }
}

fn worst(errors: &[f64]) -> f64 {
    errors.iter().copied().fold(0.0, f64::max)
}

/// How far the farthest taken cell of the map is from a wall, in metres.
fn thickest(mapper: &mut Mapper, walls: &[Wall]) -> f64 {
    let map = mapper.map().unwrap();
    let taken = map.cells().filter(|(_, cell)| *cell == Cell::Taken);
    let distances = taken.map(|(middle, _)| {
        walls
            .iter()
            .map(|wall| distance(middle, wall))
            .fold(f64::INFINITY, f64::min)
    });
    distances.fold(0.0, f64::max)
}

fn distance(point: Vector2<f64>, wall: &Wall) -> f64 {
    let along = wall.to - wall.from;
    let part = (point - wall.from).dot(&along) / along.norm_squared();
    (point - wall.from - along * part.clamp(0.0, 1.0)).norm()
}

#[test]
fn a_loop_ends_where_it_began_and_walls_are_not_double() {
    let plan = FloorPlan::ring().unwrap();
    let way = [[1.0, 12.0], [12.0, 12.0], [12.0, 1.0], [1.0, 1.0], [1.0, 12.0]].map(Vector2::from);
    let mut drive = drive(plan.clone(), &way, 12.0);
    assert!(drive.mapper.loops() > 3);
    assert!(worst(&drive.errors) < 0.05, "{}", worst(&drive.errors));
    assert!(*drive.errors.last().unwrap() < 0.01);
    assert_eq!(worst(&drive.adrift), 0.0, "walls held it all the time");
    assert!(drive.unseen.iter().all(|unseen| *unseen == Some(0.0)));
    let thickest = thickest(&mut drive.mapper, plan.walls());
    assert!(thickest < 0.08, "{thickest}");
}

/// Out there the lidar sees nothing. The robot goes by its wheels, says so, and is sure again once it is back between the walls that it knows.
#[test]
fn on_open_ground_the_robot_says_how_far_it_may_have_drifted() {
    let shed = "name = \"shed\"\nstart = { north = 2.0, east = 2.0 }\n\
                walls = [[[6.0, 0.0], [0.0, 0.0], [0.0, 6.0], [4.0, 6.0]], [[2.5, 3.5], [2.5, 4.5], [3.5, 4.5]]]";
    let way = [
        [5.0, 2.0],
        [40.0, 2.0],
        [40.0, 15.0],
        [5.0, 3.0],
        [1.5, 1.5],
        [1.5, 5.0],
        [4.0, 2.0],
    ];
    let drive = drive(FloorPlan::from_toml(shed).unwrap(), &way.map(Vector2::from), 12.0);
    let most = worst(&drive.adrift);
    assert!(most > 1.0, "{most}");
    for (error, adrift) in drive.errors.iter().zip(&drive.adrift) {
        assert!(*error < 3.0 * adrift + 0.05, "{error} m off, and it says {adrift} m");
    }
    let blind = drive.unseen.iter().filter(|unseen| unseen.is_none()).count();
    assert!(blind > drive.unseen.len() / 3, "{blind} of {}", drive.unseen.len());
    assert!(matches!(drive.unseen.last(), Some(Some(unseen)) if *unseen < 0.05));
    let last = *drive.adrift.last().unwrap();
    assert!(last < 0.05 && drive.mapper.loops() > 0, "{last}");
}

/// The robot sweeps one of the rooms of the office, once it has seen them all. The walls between the rooms are 10 cm thick.
#[test]
fn long_work_in_one_room_does_not_turn_the_map() {
    let plan = FloorPlan::office().unwrap();
    let rows = (0..26).flat_map(|row| {
        let north = 0.15_f64.mul_add(-f64::from(row), 4.2);
        let ends = [[north, 1.1], [north, 4.7]];
        if row % 2 == 0 { ends } else { [ends[1], ends[0]] }
    });
    let to_the_room = [[5.5, 2.5], [3.0, 2.5]];
    let way = to_the_room.into_iter().chain(rows).map(Vector2::from);
    let way: Vec<_> = plan.way().iter().copied().chain(way).collect();
    let drive = drive(plan, &way, 12.0);
    assert!(worst(&drive.errors) < 0.03, "{}", worst(&drive.errors));
}

/// A floor whose long corridors have the same niche every 3 m, half way around it and back to the start.
#[test]
fn corridors_that_look_alike_do_not_bend_the_map() {
    let plan = FloorPlan::floor().unwrap();
    let mut walls = plan.walls()[..12].to_vec();
    let mut wall = |from: [f64; 2], to: [f64; 2]| {
        walls.push(Wall {
            from: from.into(),
            to: to.into(),
        });
    };
    for niche in 0..12 {
        let west = 3.0_f64.mul_add(f64::from(niche), 4.0);
        for south in [0.0, 23.8] {
            let (north, east) = (south + 0.2, west + 0.3);
            wall([south, west], [north, west]);
            wall([north, west], [north, east]);
            wall([north, east], [south, east]);
            wall([south, east], [south, west]);
        }
    }
    let way = plan.way()[..6].to_vec();
    let plan = FloorPlan::new("niches", plan.start(), walls).unwrap();
    // The lidar can't see from one end to the other, so only the wheels say how long the corridors are.
    let mut drive = drive(plan.clone(), &way, 6.0);
    assert!(drive.mapper.loops() > 3);
    let worst = worst(&drive.errors);
    assert!(worst < 0.4, "{worst}");
    let thickest = thickest(&mut drive.mapper, plan.walls());
    assert!(thickest < worst + 0.08, "{thickest}");
}

/// The huts are 7 m apart. The robot looks into each of them, drives 170 m over a field on which its lidar sees nothing, and looks into
/// them again. By then it has drifted so far that it may be at any of them.
#[test]
fn huts_that_look_alike_are_not_taken_for_each_other() {
    let souths = [0.0, 7.0, 14.0];
    let walls = souths.map(|south| {
        let [door, far_door, north] = [south + 1.8, south + 3.2, south + 5.0];
        format!(
            "[[{door}, 0.0], [{south}, 0.0], [{south}, 4.0], [{north}, 4.0], [{north}, 0.0], [{far_door}, 0.0]], \
             [[{south}, 3.0], [{door}, 3.0], [{door}, 4.0]]"
        )
    });
    let plan = format!(
        "name = \"huts\"\nstart = {{ north = 2.5, east = -2.5, heading_deg = 90.0 }}\nwalls = [{}]",
        walls.join(", ")
    );
    let plan = FloorPlan::from_toml(&plan).unwrap();
    let look = |south: f64| {
        let inside = [[2.5, -1.5], [2.5, 2.0], [4.0, 2.0], [4.0, 3.2], [2.5, 2.0], [2.5, -1.5]];
        inside.map(|[north, east]| [south + north, east])
    };
    let field = [[2.0, -30.0], [40.0, -30.0], [40.0, -45.0], [2.0, -45.0], [2.0, -5.0]];
    let huts = souths.into_iter().flat_map(look);
    let way: Vec<_> = huts.clone().chain(field).chain(huts).map(Vector2::from).collect();
    for seed in [3, 12] {
        let drive = drive_with(seed, plan.clone(), &way, 8.0);
        for (error, adrift) in drive.errors.iter().zip(&drive.adrift) {
            assert!(
                *error < 3.0 * adrift + 0.3,
                "seed {seed}: {error} m off, and it says {adrift} m"
            );
        }
    }
}

#[test]
fn the_same_drive_gives_the_same_map() {
    let plan = FloorPlan::floor().unwrap();
    let half = || drive(plan.clone(), &plan.way()[..6], 12.0);
    let (mut one, mut other) = std::thread::scope(|scope| {
        let one = scope.spawn(half);
        (half(), one.join().unwrap())
    });
    assert!(one.mapper.loops() > 3);
    let is_same = one.mapper.map().unwrap() == other.mapper.map().unwrap();
    assert!(is_same);
    assert_eq!(one.mapper.pose(), other.mapper.pose());
}

/// The robot steers by its wheels alone, in axes that drift away from those of the map. Goals on the map are brought into these.
#[test]
fn an_autopilot_reaches_goals_on_the_map_and_sees_no_jump() {
    let plan = FloorPlan::floor().unwrap();
    let start = plan.start();
    let mut robot = LidarRobot::new(plan, LidarConfig::small(), Seed::single(2)).unwrap();
    let mut wheels = navigator(PlanarPose::default()).unwrap();
    let mut history = PoseHistory::new(Micros(500_000));
    let mut mapper = Mapper::new(&start, MapperConfig::default()).unwrap();
    history.push(Micros(0), wheels.pose()).unwrap();
    let mut seen = robot.wait(20).unwrap();
    // Around the western block, and on until the map was corrected.
    let ways = [[1.0, 20.0], [23.0, 20.0], [23.0, 1.0], [1.0, 1.0], [1.0, 20.0]];
    let mut farthest_drift = 0.0_f64;
    for place in ways {
        let goal = PlanarPose {
            north: Length::new::<meter>(place[0]),
            east: Length::new::<meter>(place[1]),
            ..PlanarPose::default()
        };
        loop {
            for seen in std::mem::take(&mut seen) {
                match seen {
                    Seen::Sensor(event) => {
                        let before = wheels.pose();
                        wheels.handle(&event, &mut |_| {}).unwrap();
                        history.push(event.available_at, wheels.pose()).unwrap();
                        // It drives 1 cm in 20 ms.
                        let step = position(&wheels.pose()) - position(&before);
                        assert!(step.norm() < 0.02, "{step}");
                    }
                    Seen::Scan(scan) => mapper.step(&scan.view(), |time| history.at(time).unwrap()).unwrap(),
                }
            }
            let goal = position(&mapper.from_map(&goal));
            if (goal - position(&wheels.pose())).norm() < 0.1 {
                break;
            }
            seen = robot.steer(&wheels.pose(), goal).unwrap();
        }
        let off = position(&robot.pose()) - position(&goal);
        assert!(off.norm() < 0.2, "{off}");
        let by_wheels = seen_from(&seen_from(&start, &PlanarPose::default()), &wheels.pose());
        farthest_drift = farthest_drift.max((position(&by_wheels) - position(&robot.pose())).norm());
    }
    assert!(mapper.loops() > 3);
    assert!(farthest_drift > 0.5, "{farthest_drift}");
    let there = mapper.from_map(&mapper.pose());
    assert!((position(&mapper.on_map(&there)) - position(&mapper.pose())).norm() < 1e-9);
}

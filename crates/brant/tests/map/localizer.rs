//! Whether a robot finds itself on a map that it has.
// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use brant::map::{
    GridConfig, LaserScan, Localizer, LocalizerConfig, Mapper, MapperConfig, OccupancyGrid, PoseHistory, ScanPoints,
    Whereabouts,
};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Seen, Wall, navigator, position, seen_from};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::{
    Estimator, Micros, Outcome, PlanarConfig, PlanarNavigator, PlanarPose, PlanarStart, SensorEvent, SourceId,
    TangentPlane,
};
use strapdown_physics::Seed;

/// A map from a robot that knows where it is.
fn map_of(plan: &FloorPlan) -> OccupancyGrid {
    let mut robot = LidarRobot::new(plan.clone(), LidarConfig::small(), Seed::single(9)).unwrap();
    let mut map = OccupancyGrid::new(GridConfig::default()).unwrap();
    for place in plan.way() {
        for seen in robot.drive_to(*place).unwrap() {
            if let Seen::Scan(scan) = seen {
                let pose_at = |time| robot.pose_at(time);
                let points = ScanPoints::straighten(&scan.view(), &PlanarPose::default(), pose_at).unwrap();
                map.add(&points, &robot.pose_at(points.taken_at())).unwrap();
            }
        }
    }
    map
}

/// A map from a robot that had to find out where it is while it made it.
fn made_map_of(plan: &FloorPlan, seed: u64) -> OccupancyGrid {
    let mut robot = LidarRobot::new(plan.clone(), LidarConfig::small(), Seed::single(seed)).unwrap();
    let mut mapper = Mapper::new(&robot.pose(), MapperConfig::default()).unwrap();
    let mut wheels = navigator(PlanarPose::default()).unwrap();
    let mut history = PoseHistory::new(Micros(500_000));
    for seen in plan.way().iter().flat_map(|place| robot.drive_to(*place).unwrap()) {
        match seen {
            Seen::Sensor(event) => {
                wheels.handle(&event, &mut |_| {}).unwrap();
                history.push(event.available_at, wheels.pose()).unwrap();
            }
            Seen::Scan(scan) => mapper
                .step(&scan.view(), |time| history.at(time).unwrap_or_default())
                .unwrap(),
        }
    }
    mapper.map().unwrap().clone()
}

fn pose(north: f64, east: f64, heading: f64) -> PlanarPose {
    PlanarPose {
        north: Length::new::<meter>(north),
        east: Length::new::<meter>(east),
        heading: Angle::new::<degree>(heading),
    }
}

/// The same building with a box of 60 cm around each place.
fn with_boxes(plan: &FloorPlan, places: &[[f64; 2]]) -> FloorPlan {
    let mut walls = plan.walls().to_vec();
    for place in places.iter().copied().map(Vector2::from) {
        let corners = [[0.3, 0.3], [0.3, -0.3], [-0.3, -0.3], [-0.3, 0.3], [0.3, 0.3]]
            .map(|corner| place + Vector2::from(corner));
        walls.extend(
            corners
                .iter()
                .zip(&corners[1..])
                .map(|(from, to)| Wall { from: *from, to: *to }),
        );
    }
    FloorPlan::new("with boxes", plan.start(), walls)
        .unwrap()
        .with_way(plan.way().to_vec())
        .unwrap()
}

/// What the robot said after a scan, and the truth.
struct Said {
    seconds: f64,
    whereabouts: Whereabouts,
    truth: PlanarPose,
}

impl Said {
    /// How far off it was in metres, if it said that it knows.
    fn off(&self) -> Option<Vector2<f64>> {
        let located = self.whereabouts.located()?;
        Some(position(&located.pose) - position(&self.truth))
    }
}

struct Drive {
    localizer: Localizer,
    history: PoseHistory,
    /// When it was put down last, and where its wheels had it then.
    since: Micros,
    before: PlanarPose,
    said: Vec<Said>,
}

impl Drive {
    fn new(map: &OccupancyGrid) -> Self {
        Self {
            localizer: Localizer::new(map, LocalizerConfig::default()).unwrap(),
            history: PoseHistory::new(Micros(500_000)),
            since: Micros(0),
            before: PlanarPose::default(),
            said: Vec::new(),
        }
    }

    /// Puts the robot down at the start of the plan, and drives along its way. The wheels don't notice how it got there.
    fn along(&mut self, plan: &FloorPlan, seed: u64) {
        let mut robot = LidarRobot::new(plan.clone(), LidarConfig::small(), Seed::single(seed)).unwrap();
        let mut wheels = navigator(PlanarPose::default()).unwrap();
        let later = |time: Micros| Micros(time.0.saturating_add(self.since.0));
        let back = seen_from(&self.before, &PlanarPose::default());
        let mut last = self.before;
        for place in plan.way() {
            for seen in robot.drive_to(*place).unwrap() {
                match seen {
                    Seen::Sensor(event) => {
                        wheels.handle(&event, &mut |_| {}).unwrap();
                        last = seen_from(&back, &wheels.pose());
                        self.history.push(later(event.available_at), last).unwrap();
                    }
                    Seen::Scan(scan) => {
                        let scan = scan.view();
                        let truth = robot.pose_at(scan.beams().last().unwrap().time);
                        let scan = LaserScan {
                            started_at: later(scan.started_at),
                            ..scan
                        };
                        let pose_at = |time| self.history.at(time).unwrap();
                        let whereabouts = self.localizer.step(&scan, pose_at).unwrap();
                        self.said.push(Said {
                            seconds: scan.started_at.as_seconds(),
                            whereabouts,
                            truth,
                        });
                    }
                }
            }
        }
        self.since = later(robot.now());
        self.before = last;
    }

    /// When it said that it knows for the first time, and how far off it was at worst.
    fn found(&self) -> (f64, f64) {
        let found = || {
            self.said
                .iter()
                .filter_map(|said| Some((said.seconds, said.off()?.norm())))
        };
        let worst = found().map(|(_, off)| off).fold(0.0, f64::max);
        (found().next().unwrap().0, worst)
    }
}

#[test]
fn it_finds_itself_and_keeps_that_over_a_long_drive() {
    let plan = FloorPlan::floor().unwrap();
    let map = map_of(&plan);
    // Twice around, which is 560 m.
    let way = [plan.way(), plan.way()].concat();
    let mut drive = Drive::new(&map);
    drive.along(&plan.with_way(way).unwrap(), 1);
    let (first, worst) = drive.found();
    // It starts in a long corridor that looks the same from both ends.
    assert!((5.0..40.0).contains(&first), "{first}");
    assert!(worst < 0.06, "{worst}");
    let from = drive.said.iter().filter(|said| said.seconds > first);
    assert!(from.clone().all(|said| said.off().is_some()));
    // How far it is off, as the square of what it says. One if that is honest.
    let squares = from.map(|said| {
        let covariance = said.whereabouts.located().unwrap().covariance;
        let inverse = covariance.fixed_view::<2, 2>(0, 0).try_inverse().unwrap();
        let off = said.off().unwrap();
        off.dot(&(inverse * off)) / 2.0
    });
    let squares: Vec<_> = squares.collect();
    let mean = squares.iter().sum::<f64>() / squares.len() as f64;
    assert!((0.3..1.2).contains(&mean), "{mean}");
}

/// Such a map is a little off, and its walls aren't quite along its cells. They go from one row of cells to the next in
/// steps, which looked like the frames of doors to the robot in this corridor. It then was off by 40 cm.
#[test]
fn it_is_not_misled_on_a_map_that_it_made() {
    let plan = FloorPlan::floor().unwrap();
    let mut drive = Drive::new(&made_map_of(&plan, 2));
    let around = [[1.0, 1.0], [23.0, 1.0], [23.0, 39.0], [1.0, 39.0], [1.0, 20.0]];
    let from_the_other_side = FloorPlan::new("floor", pose(1.0, 20.0, -90.0), plan.walls().to_vec()).unwrap();
    let way = around.map(Vector2::from).to_vec();
    drive.along(&from_the_other_side.with_way(way).unwrap(), 102);
    let (_, worst) = drive.found();
    // The map itself is off by up to 7 cm.
    assert!(worst < 0.12, "{worst}");
}

#[test]
fn a_rough_start_is_enough() {
    let plan = FloorPlan::floor().unwrap();
    let map = map_of(&plan);
    let start = plan.start();
    for (north, east, turned) in [(0.4, -0.3, 10.0), (-0.3, 0.5, -10.0)] {
        let mut drive = Drive::new(&map);
        let about = PlanarPose {
            north: start.north + Length::new::<meter>(north),
            east: start.east + Length::new::<meter>(east),
            heading: start.heading + Angle::new::<degree>(turned),
        };
        drive
            .localizer
            .start_at(&about, Length::new::<meter>(0.5), Angle::new::<degree>(10.0))
            .unwrap();
        let plan = plan.clone().with_way(plan.way()[..2].to_vec()).unwrap();
        drive.along(&plan, 3);
        let (first, worst) = drive.found();
        assert!(first < 5.0 && worst < 0.06, "{first} {worst}");
    }
}

#[test]
fn it_notices_that_it_was_carried_to_another_room() {
    let plan = FloorPlan::office().unwrap();
    let mut drive = Drive::new(&map_of(&plan));
    let way = |start, way: &[[f64; 2]]| {
        let way = way.iter().copied().map(Vector2::from).collect();
        FloorPlan::new("office", start, plan.walls().to_vec())
            .unwrap()
            .with_way(way)
            .unwrap()
    };
    drive.along(&way(plan.start(), &[[5.5, 8.0], [3.7, 8.0]]), 4);
    assert!(drive.said.last().unwrap().off().unwrap().norm() < 0.05);
    let carried = drive.said.len();
    // Into the room at the north-west.
    drive.along(&way(pose(8.0, 3.0, 40.0), &[[8.5, 4.5], [7.5, 3.5], [5.5, 3.5]]), 5);
    let after = &drive.said[carried..];
    let wrong = after
        .iter()
        .take_while(|said| said.off().is_some_and(|off| off.norm() > 0.1))
        .count();
    assert!(wrong < 15, "{wrong}");
    assert!(
        after[wrong..]
            .iter()
            .all(|said| said.off().is_none_or(|off| off.norm() < 0.06))
    );
    assert!(after.last().unwrap().off().is_some());
}

#[test]
fn furniture_that_is_not_on_the_map_does_no_harm() {
    let plan = FloorPlan::office().unwrap();
    let map = map_of(&plan);
    let boxes = [
        [1.5, 3.5],
        [3.5, 1.0],
        [2.5, 6.0],
        [1.2, 9.5],
        [2.0, 12.3],
        [3.7, 15.0],
        [9.5, 3.0],
        [7.3, 1.0],
        [7.5, 7.5],
        [9.5, 10.3],
        [9.2, 11.8],
        [7.5, 14.5],
        [5.9, 6.5],
        [5.1, 11.0],
    ];
    let mut drive = Drive::new(&map);
    drive.along(&with_boxes(&plan, &boxes), 6);
    let (first, worst) = drive.found();
    assert!(first < 10.0 && worst < 0.08, "{first} {worst}");

    // The other way around: what is on the map has gone.
    let mut drive = Drive::new(&map_of(&with_boxes(&plan, &boxes)));
    drive.along(&plan, 7);
    let (first, worst) = drive.found();
    assert!(first < 10.0 && worst < 0.08, "{first} {worst}");
}

/// Two rooms beside each other that are the same, with a corridor that has a niche at one end.
fn twins() -> FloorPlan {
    let wall = |from: [f64; 2], to: [f64; 2]| Wall {
        from: from.into(),
        to: to.into(),
    };
    // Around it all, with the niche in the north-east.
    let corners = [
        [0.0, 0.0],
        [0.0, 10.1],
        [6.0, 10.1],
        [6.0, 8.0],
        [5.0, 8.0],
        [5.0, 0.0],
        [0.0, 0.0],
    ];
    let mut walls: Vec<_> = corners
        .iter()
        .zip(&corners[1..])
        .map(|(from, to)| wall(*from, *to))
        .collect();
    // Each room has a door of 1 m, and something in a corner. The walls inside are 10 cm thick.
    let sides = [
        ([0.0, 0.0], [3.0, 0.0]),
        ([0.0, 5.0], [3.0, 5.0]),
        ([3.0, 0.0], [3.0, 1.0]),
        ([3.1, 0.0], [3.1, 1.0]),
        ([3.0, 1.0], [3.1, 1.0]),
        ([3.0, 2.0], [3.0, 5.0]),
        ([3.1, 2.0], [3.1, 5.0]),
        ([3.0, 2.0], [3.1, 2.0]),
        ([0.0, 4.0], [1.0, 4.0]),
        ([1.0, 4.0], [1.0, 5.0]),
    ];
    for west in [0.0, 5.1] {
        walls.extend(sides.map(|(from, to)| wall([from[0], from[1] + west], [to[0], to[1] + west])));
    }
    let way = [
        [2.0, 3.5],
        [1.0, 2.0],
        [2.0, 1.5],
        [4.0, 1.5],
        [4.0, 6.6],
        [1.0, 6.6],
        [2.0, 8.6],
        [2.0, 6.6],
        [4.0, 6.6],
        [4.0, 9.0],
    ];
    let plan = FloorPlan::new("twins", pose(1.5, 1.0, 0.0), walls).unwrap();
    plan.with_way(way.map(Vector2::from).to_vec()).unwrap()
}

#[test]
fn rooms_that_look_the_same_leave_it_unsure() {
    let plan = twins();
    let mut drive = Drive::new(&map_of(&plan));
    // It starts in the eastern one.
    let way = [[2.0, 8.6], [1.0, 7.1], [2.0, 6.6], [4.0, 6.6], [4.0, 8.6]].map(Vector2::from);
    let east = FloorPlan::new("twins", pose(1.5, 6.1, 0.0), plan.walls().to_vec()).unwrap();
    drive.along(&east.with_way(way.to_vec()).unwrap(), 8);
    let (_, worst) = drive.found();
    assert!(worst < 0.06, "{worst}");
    let in_the_room = drive
        .said
        .iter()
        .take_while(|said| said.truth.north.get::<meter>() < 2.5);
    assert!(
        in_the_room
            .skip(1)
            .all(|said| said.whereabouts == Whereabouts::Unsure(2))
    );
}

/// An estimator of the wheels gets the place on the map as one source among others, once a second.
#[test]
fn an_estimator_gets_the_place_as_a_source() {
    let plan = FloorPlan::office().unwrap();
    let mut localizer = Localizer::new(&map_of(&plan), LocalizerConfig::default()).unwrap();
    let mut robot = LidarRobot::new(plan.clone(), LidarConfig::small(), Seed::single(11)).unwrap();
    let mut wheels = navigator(PlanarPose::default()).unwrap();
    let mut history = PoseHistory::new(Micros(500_000));
    let mut fused: Option<PlanarNavigator> = None;
    let (mut last, mut worst) = (Micros(0), 0.0_f64);
    let mut sent = 0;
    for place in plan.way() {
        for seen in robot.drive_to(*place).unwrap() {
            match seen {
                Seen::Sensor(event) => {
                    wheels.handle(&event, &mut |_| {}).unwrap();
                    history.push(event.available_at, wheels.pose()).unwrap();
                    if let Some(fused) = &mut fused {
                        fused.handle(&event, &mut |_| {}).unwrap();
                        let off = position(&fused.pose()) - position(&robot.pose_at(event.available_at));
                        worst = worst.max(off.norm());
                    }
                }
                Seen::Scan(scan) => {
                    let pose_at = |time| history.at(time).unwrap();
                    let whereabouts = localizer.step(&scan.view(), pose_at).unwrap();
                    let Some(located) = whereabouts.located() else { continue };
                    let now = scan.view().beams().last().unwrap().time;
                    let Some(fused) = &mut fused else {
                        // It starts here and now.
                        let start = PlanarStart {
                            time: now,
                            pose: located.pose,
                            position_sigma: Length::new::<meter>(0.03),
                            heading_sigma: Angle::new::<degree>(1.0),
                        };
                        fused = Some(PlanarNavigator::new(PlanarConfig::new(TangentPlane::local()), start).unwrap());
                        last = now;
                        continue;
                    };
                    if now.0 < last.0.saturating_add(1_000_000) {
                        continue;
                    }
                    last = now;
                    sent += 1;
                    for sample in located.samples(&TangentPlane::local(), SourceId(7)) {
                        let event = SensorEvent {
                            measured_at: now,
                            available_at: now,
                            sample,
                        };
                        let mut is_taken = false;
                        fused
                            .handle(&event, &mut |report| is_taken |= report.outcome == Outcome::Accepted)
                            .unwrap();
                        assert!(is_taken);
                    }
                }
            }
        }
    }
    assert!(sent > 100, "{sent}");
    assert!(worst < 0.1, "{worst}");
}

#[test]
fn it_stays_in_its_room_after_somebody_stood_around_it() {
    let plan = twins();
    let mut drive = Drive::new(&map_of(&plan));
    let part = |start, way: &[[f64; 2]], walls: Vec<Wall>| {
        let way = way.iter().copied().map(Vector2::from).collect();
        FloorPlan::new("twins", start, walls).unwrap().with_way(way).unwrap()
    };
    // From the niche, which only the eastern end has, into the room there.
    let way = [[4.0, 9.0], [4.0, 6.6], [2.0, 6.6]];
    drive.along(&part(pose(4.0, 6.0, 90.0), &way, plan.walls().to_vec()), 8);
    let here = drive.said.last().unwrap();
    assert!(here.off().unwrap().norm() < 0.06);
    let here = here.truth;
    let crowded = with_boxes(&plan, &[position(&here).into()]);
    let before = drive.said.len();
    drive.along(
        &part(here, &[[2.0, 6.5], [2.0, 6.7], [2.0, 6.5]], crowded.walls().to_vec()),
        9,
    );
    // Much longer than it may see walls that aren't there.
    assert!(drive.said.len() - before > 30);
    let here = drive.said.last().unwrap().truth;
    drive.along(&part(here, &[[1.0, 7.1], [2.0, 8.0]], plan.walls().to_vec()), 10);
    // It never thinks that it may be in the other room, which looks just the same.
    let after = &drive.said[before..];
    assert!(after.iter().all(|said| said.off().is_some_and(|off| off.norm() < 0.08)));
}

//! Whether a robot gets onto a dock.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::ops::Mul;
use std::sync::{Arc, LazyLock};

use brant::map::{GridConfig, OccupancyGrid, ScanPoints};
use brant::route::{
    DockConfig, DockProgress, DockShape, DockWay, Docking, Guide, GuideConfig, Layer, Reason, RouteError, Rule, Zone,
};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Seen, Wall};
use strapdown::PlanarPose;
use strapdown::nalgebra::{Isometry2, Point2, Vector2};
use strapdown::uom::si::angle::{degree, radian};
use strapdown::uom::si::f64::{Angle, Length, Velocity};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown_physics::Seed;

/// A room of 4 by 5 m.
const ROOM: &str = r#"
name = "room"
way = [[1.0, 4.0], [3.0, 4.0], [3.0, 1.5], [1.0, 1.5], [1.0, 4.0]]
walls = [[[0.0, 0.0], [4.0, 0.0], [4.0, 5.0], [0.0, 5.0], [0.0, 0.0]]]

[start]
north = 1.0
east = 4.0
heading_deg = 0.0
"#;

/// What a lidar sees of the dock, from the robot that stands on it forwards: a plate with two wings.
const SHAPE: [[f64; 2]; 4] = [[0.05, -0.25], [0.15, -0.15], [0.15, 0.15], [0.05, 0.25]];

fn pose(north: f64, east: f64, degrees: f64) -> PlanarPose {
    PlanarPose {
        north: Length::new::<meter>(north),
        east: Length::new::<meter>(east),
        heading: Angle::new::<degree>(degrees),
    }
}

/// The robot stands at the west wall and looks at it, or has it behind.
fn dock(way: DockWay) -> PlanarPose {
    match way {
        DockWay::DriveOn => pose(2.0, 0.45, 270.0),
        DockWay::BackIn => pose(2.0, 0.45, 90.0),
    }
}

/// The shape as seen from a robot that stands on the dock this way.
fn corners(way: DockWay) -> Vec<Vector2<f64>> {
    let turned = match way {
        DockWay::DriveOn => 1.0,
        DockWay::BackIn => -1.0,
    };
    SHAPE.iter().map(|corner| Vector2::from(*corner) * turned).collect()
}

fn as_isometry(pose: &PlanarPose) -> Isometry2<f64> {
    let at = Vector2::new(pose.north.get::<meter>(), pose.east.get::<meter>());
    Isometry2::new(at, pose.heading.get::<radian>())
}

fn as_pose(isometry: &Isometry2<f64>) -> PlanarPose {
    PlanarPose {
        north: Length::new::<meter>(isometry.translation.x),
        east: Length::new::<meter>(isometry.translation.y),
        heading: Angle::new::<radian>(isometry.rotation.angle()),
    }
}

/// A pose as seen from another.
fn seen_from(from: &PlanarPose, pose: &PlanarPose) -> Isometry2<f64> {
    as_isometry(from).inv_mul(&as_isometry(pose))
}

/// The room with the dock, and more walls.
fn room(more: &[[[f64; 2]; 2]]) -> FloorPlan {
    let plain = FloorPlan::from_toml(ROOM).unwrap();
    let dock = as_isometry(&dock(DockWay::DriveOn));
    let corners: Vec<Vector2<f64>> = corners(DockWay::DriveOn)
        .into_iter()
        .map(|corner| dock.transform_point(&Point2::from(corner)).coords)
        .collect();
    let dock = corners
        .iter()
        .zip(corners.iter().skip(1))
        .map(|(from, to)| Wall { from: *from, to: *to });
    let more = more.iter().map(|[from, to]| Wall {
        from: (*from).into(),
        to: (*to).into(),
    });
    let walls = plain.walls().iter().copied().chain(dock).chain(more).collect();
    FloorPlan::new("room", plain.start(), walls)
        .unwrap()
        .with_way(plain.way().to_vec())
        .unwrap()
}

fn seen(robot: &LidarRobot, seen: Seen) -> Option<(ScanPoints, PlanarPose)> {
    let Seen::Scan(scan) = seen else { return None };
    let points = ScanPoints::straighten(&scan.view(), &PlanarPose::default(), |time| robot.pose_at(time)).unwrap();
    let pose = robot.pose_at(points.taken_at());
    Some((points, pose))
}

/// A map of the room, made with where the robot truly was.
static MAP: LazyLock<OccupancyGrid> = LazyLock::new(|| {
    let mut robot = LidarRobot::new(room(&[]), LidarConfig::small(), Seed::single(1)).unwrap();
    let mut map = OccupancyGrid::new(GridConfig::default()).unwrap();
    for place in room(&[]).way() {
        for scan in robot.drive_to(*place).unwrap() {
            if let Some((points, pose)) = seen(&robot, scan) {
                map.add(&points, &pose).unwrap();
            }
        }
    }
    map
});

/// Where the robot thinks it is: 5 cm and 1.5° off, as after a long drive.
fn believed(truly: &PlanarPose) -> PlanarPose {
    PlanarPose {
        north: truly.north + Length::new::<meter>(0.04),
        east: truly.east - Length::new::<meter>(0.03),
        heading: truly.heading + Angle::new::<degree>(1.5),
    }
}

/// A drive onto the dock.
struct Drive {
    robot: LidarRobot,
    docking: Docking,
    way: DockWay,
    /// What it said, without repeats.
    said: Vec<DockProgress>,
    /// How far beside the middle line of the dock it was when it began with the last stretch, in metres.
    began: Option<f64>,
    /// The fastest that it drove on the last stretch, in m/s.
    fastest: f64,
}

impl Drive {
    fn new(way: DockWay, plan: FloorPlan) -> Self {
        let guide = Guide::new(&MAP, GuideConfig::new(LidarRobot::radius())).unwrap();
        Self {
            robot: LidarRobot::new(plan, LidarConfig::small(), Seed::single(3)).unwrap(),
            docking: Docking::new(guide, dock(way), DockConfig::new(way)).unwrap(),
            way,
            said: Vec::new(),
            began: None,
            fastest: 0.0,
        }
    }

    /// With settings of its own, and a dock that is so far to the north of where the robot thinks that it is, in metres.
    fn with(way: DockWay, config: DockConfig, layers: Vec<Arc<dyn Layer>>, off: f64) -> Self {
        let mut drive = Self::new(way, room(&[]));
        let guide = Guide::new(&MAP, GuideConfig::new(LidarRobot::radius())).unwrap();
        let mut dock = dock(way);
        dock.north -= Length::new::<meter>(off);
        drive.docking = Docking::new(guide.with_layers(layers), dock, config).unwrap();
        drive
    }

    /// Takes down how it goes on the last stretch, and checks that the robot gets faster and slower no quicker than it can.
    fn notice(&mut self, before: DockProgress, now: DockProgress) {
        if !matches!(now, DockProgress::Docking(_) | DockProgress::Missed(..)) {
            return;
        }
        if self.began.is_none() {
            self.began = Some(self.off()[1].abs());
        }
        let [before, now] = [before, now].map(|progress| progress.speeds().forward.get::<meter_per_second>());
        self.fastest = self.fastest.max(now.abs());
        // 0.5 m/s² to get faster and 1 m/s² to stop, for a tenth of a second.
        let faster = now.abs() - before.abs();
        assert!(faster < 0.05 + 1e-9 && faster > -0.1 - 1e-9, "{before} {now}");
    }

    fn with_shape(mut self) -> Self {
        let shape = DockShape::new(corners(self.way)).unwrap();
        self.docking = self.docking.with_shape(shape);
        self
    }

    /// Where the dock is as the robot would see it by a tag, in the frame of what it believes: only from this near, in metres.
    fn tag(&self, truly: &PlanarPose, from: f64) -> Option<PlanarPose> {
        let from_robot = seen_from(truly, &dock(self.way));
        let is_near = from_robot.translation.vector.norm() < from;
        is_near.then(|| as_pose(&as_isometry(&believed(truly)).mul(from_robot)))
    }

    /// Drives until the robot is docked or has given up. `tag_from` is from how near it sees a tag on the dock.
    fn go(&mut self, tag_from: f64) -> DockProgress {
        let mut speeds = DockProgress::Waiting.speeds();
        let mut last = DockProgress::Waiting;
        for _ in 0..30_000 {
            for scan in self.robot.go(speeds.forward, speeds.turn_rate).unwrap() {
                let Some((points, truly)) = seen(&self.robot, scan) else {
                    continue;
                };
                let tag = self.tag(&truly, tag_from);
                let progress = self.docking.step_seeing(&points, &believed(&truly), tag).unwrap();
                speeds = progress.speeds();
                self.notice(last, progress);
                last = progress;
                let kind = std::mem::discriminant(&progress);
                if self.said.last().map(std::mem::discriminant) != Some(kind) {
                    self.said.push(progress);
                }
                if matches!(progress, DockProgress::Docked | DockProgress::GaveUp(_)) {
                    return progress;
                }
            }
            assert!(!self.robot.is_at_a_wall().unwrap(), "at {:?}", self.robot.pose());
        }
        panic!("still driving after five minutes, at {:?}", self.robot.pose());
    }

    /// How far the robot truly is from where it should stand: along the dock, to the side in metres, and turned in degrees.
    fn off(&self) -> [f64; 3] {
        let off = seen_from(&dock(self.way), &self.robot.pose());
        [off.translation.x, off.translation.y, off.rotation.angle().to_degrees()]
    }

    fn misses(&self) -> usize {
        let is_miss = |said: &&DockProgress| matches!(said, DockProgress::Missed(..));
        self.said.iter().filter(is_miss).count()
    }
}

#[test]
fn by_its_shape_it_drives_onto_the_dock() {
    let mut drive = Drive::new(DockWay::DriveOn, room(&[])).with_shape();
    assert_eq!(drive.go(0.0), DockProgress::Docked);
    let [along, aside, turned] = drive.off();
    assert!(
        along.abs() < 0.02 && aside.abs() < 0.015 && turned.abs() < 2.0,
        "{:?}",
        drive.off()
    );
    assert_eq!(drive.misses(), 0);
}

#[test]
fn by_its_shape_it_backs_into_the_dock() {
    let mut drive = Drive::new(DockWay::BackIn, room(&[])).with_shape();
    assert_eq!(drive.go(0.0), DockProgress::Docked);
    let [along, aside, turned] = drive.off();
    assert!(
        along.abs() < 0.02 && aside.abs() < 0.015 && turned.abs() < 2.0,
        "{:?}",
        drive.off()
    );
}

/// It thinks that it is docked, and stands where its wrong place on the map leads it.
#[test]
fn without_a_sight_of_the_dock_it_is_as_far_off_as_its_place_on_the_map() {
    let mut drive = Drive::new(DockWay::DriveOn, room(&[]));
    assert_eq!(drive.go(0.0), DockProgress::Docked);
    let [_, aside, _] = drive.off();
    assert!((0.025..0.06).contains(&aside.abs()), "{:?}", drive.off());
}

/// A tag that the camera only sees from 25 cm comes too late for the first attempt.
#[test]
fn after_a_miss_it_backs_out_and_tries_again() {
    let mut drive = Drive::new(DockWay::DriveOn, room(&[]));
    assert_eq!(drive.go(0.25), DockProgress::Docked);
    assert!(drive.misses() >= 1, "{:?}", drive.said);
    let [along, aside, turned] = drive.off();
    assert!(
        along.abs() < 0.02 && aside.abs() < 0.015 && turned.abs() < 2.0,
        "{:?}",
        drive.off()
    );
}

/// Nobody ends within a hundredth of a millimetre of the middle.
#[test]
fn it_gives_up_after_as_many_misses_as_it_may_have() {
    let mut drive = Drive::new(DockWay::DriveOn, room(&[])).with_shape();
    let config = DockConfig {
        nearness: Length::new::<meter>(1e-5),
        attempts: 2,
        ..DockConfig::new(DockWay::DriveOn)
    };
    let guide = Guide::new(&MAP, GuideConfig::new(LidarRobot::radius())).unwrap();
    let shape = DockShape::new(corners(DockWay::DriveOn)).unwrap();
    drive.docking = Docking::new(guide, dock(DockWay::DriveOn), config)
        .unwrap()
        .with_shape(shape);
    assert_eq!(drive.go(0.0), DockProgress::GaveUp(Reason::Blocked));
    assert_eq!(drive.misses(), 1, "{:?}", drive.said);
    // It still stands where it should, as well as it can.
    let [along, aside, _] = drive.off();
    assert!(along.abs() < 0.02 && aside.abs() < 0.015, "{:?}", drive.off());
}

#[test]
fn it_waits_for_what_is_on_the_last_stretch_and_gives_up() {
    // A box of 10 by 20 cm, 25 cm before where the robot will stand.
    let sides = [
        [[1.9, 0.7], [2.1, 0.7]],
        [[2.1, 0.7], [2.1, 0.8]],
        [[2.1, 0.8], [1.9, 0.8]],
        [[1.9, 0.8], [1.9, 0.7]],
    ];
    let mut drive = Drive::new(DockWay::DriveOn, room(&sides)).with_shape();
    assert_eq!(drive.go(0.0), DockProgress::GaveUp(Reason::Blocked));
    assert!(drive.said.contains(&DockProgress::Waiting), "{:?}", drive.said);
    // It stands before the box.
    assert!(
        drive.robot.pose().east.get::<meter>() > 0.8 + 0.12 + 0.03,
        "{:?}",
        drive.robot.pose()
    );
}

/// The dock is 8 cm from where the robot was told. Each sight moves that by less than what counts as another place.
#[test]
fn it_lines_up_with_the_dock_that_it_sees() {
    let mut drive = Drive::with(DockWay::DriveOn, DockConfig::new(DockWay::DriveOn), vec![], 0.08);
    assert_eq!(drive.go(10.0), DockProgress::Docked);
    // The place before the dock is good to 5 cm.
    assert!(drive.began.unwrap() < 0.055, "{:?}", drive.began);
}

#[test]
fn it_docks_as_slowly_as_it_is_told() {
    let config = DockConfig {
        speed: Velocity::new::<meter_per_second>(0.01),
        approach: Length::new::<meter>(0.4),
        ..DockConfig::new(DockWay::DriveOn)
    };
    let mut drive = Drive::with(DockWay::DriveOn, config, vec![], 0.0).with_shape();
    assert_eq!(drive.go(0.0), DockProgress::Docked);
    assert!(drive.fastest <= 0.01 + 1e-9, "{}", drive.fastest);
}

/// The guide would drive 0.5 m/s at most, and 0.15 m/s in the zone around the dock. The dock is outside of a closed one.
#[test]
fn the_last_stretch_keeps_to_the_limits_of_the_guide() {
    let zone = |west: f64, east: f64, rule: Rule| -> Arc<dyn Layer> {
        let corners = [[0.0, west], [4.0, west], [4.0, east], [0.0, east]].map(Vector2::from);
        Arc::new(Zone::new(corners.to_vec(), rule).unwrap())
    };
    let slow = Velocity::new::<meter_per_second>(0.15);
    let config = DockConfig {
        speed: Velocity::new::<meter_per_second>(0.8),
        approach: Length::new::<meter>(1.0),
        ..DockConfig::new(DockWay::BackIn)
    };
    for (layers, fastest) in [(vec![], 0.5), (vec![zone(0.0, 2.0, Rule::AtMost(slow))], 0.15)] {
        let mut drive = Drive::with(DockWay::BackIn, config, layers, 0.0).with_shape();
        assert_eq!(drive.go(0.0), DockProgress::Docked);
        assert!(
            drive.fastest > 0.8 * fastest && drive.fastest < fastest + 1e-9,
            "{} {fastest}",
            drive.fastest
        );
    }
    let closed = vec![zone(0.9, 1.2, Rule::Closed)];
    let mut drive = Drive::with(DockWay::BackIn, config, closed, 0.0).with_shape();
    assert_eq!(drive.go(0.0), DockProgress::GaveUp(Reason::Blocked));
}

/// The sights of a robot whose wheels are stuck jump around, and some put the dock into the wall.
#[test]
fn sights_that_jump_do_not_keep_it_from_giving_up() {
    let mut drive = Drive::new(DockWay::DriveOn, room(&[]));
    let robot = pose(1.0, 4.0, 0.0);
    let scan = scan_at(robot);
    let mut said = DockProgress::Waiting;
    for step in 0..150 {
        let off = [0.3, -0.3, 0.0][step % 3];
        let sight = if step % 40 == 20 {
            pose(-3.0, 0.1, 270.0)
        } else {
            pose(2.0 + off, 0.45, 270.0 + 50.0 * off)
        };
        said = drive.docking.step_seeing(&scan, &robot, Some(sight)).unwrap();
    }
    assert_eq!(said, DockProgress::GaveUp(Reason::Blocked));
}

/// The scan of a robot that stands still at a place.
fn scan_at(pose: PlanarPose) -> ScanPoints {
    let plan = room(&[]).with_start(pose).unwrap();
    let mut robot = LidarRobot::new(plan, LidarConfig::small(), Seed::single(4)).unwrap();
    let scans = robot.wait(300).unwrap();
    scans.into_iter().find_map(|scan| seen(&robot, scan)).unwrap().0
}

#[test]
fn a_dock_is_found_by_its_shape_in_one_scan() {
    let shape = DockShape::new(corners(DockWay::DriveOn)).unwrap();
    let robot = pose(2.1, 1.1, 260.0);
    let scan = scan_at(robot);
    for (north, east, degrees) in [(0.0, 0.0, 0.0), (0.08, -0.05, 8.0), (-0.07, 0.06, -9.0)] {
        let near = pose(2.0 + north, 0.45 + east, 270.0 + degrees);
        let found = shape.find(&scan, &robot, &near).unwrap();
        let off = seen_from(&dock(DockWay::DriveOn), &found);
        let turned = off.rotation.angle().to_degrees();
        assert!(off.translation.vector.norm() < 0.015 && turned.abs() < 4.0, "{off}");
    }
}

#[test]
fn a_plain_wall_is_not_a_dock() {
    let shape = DockShape::new(corners(DockWay::DriveOn)).unwrap();
    // The robot looks at the east wall, where the dock isn't.
    let robot = pose(2.0, 4.3, 90.0);
    // Its plate would lie on the wall, or a little before it.
    for east in [4.85, 4.8, 4.9] {
        let found = shape.find(&scan_at(robot), &robot, &pose(2.0, east, 90.0));
        assert_eq!(found, None);
    }
    // The dock is there, but half a metre from where it is looked for.
    let robot = pose(2.0, 1.1, 270.0);
    let found = shape.find(&scan_at(robot), &robot, &pose(2.5, 0.45, 270.0));
    assert_eq!(found, None);
}

#[test]
fn settings_that_make_no_sense_are_refused() {
    let guide = || Guide::new(&MAP, GuideConfig::new(LidarRobot::radius())).unwrap();
    let right = DockConfig::new(DockWay::DriveOn);
    let zero = Length::new::<meter>(0.0);
    for wrong in [
        DockConfig {
            approach: zero,
            ..right
        },
        DockConfig {
            nearness: zero,
            ..right
        },
        DockConfig {
            speed: right.speed * f64::NAN,
            ..right
        },
        DockConfig { attempts: 0, ..right },
    ] {
        let docking = Docking::new(guide(), dock(DockWay::DriveOn), wrong);
        assert!(matches!(docking, Err(RouteError::Number(_))), "{wrong:?}");
    }
    // The place before this dock is in the wall.
    let docking = Docking::new(guide(), pose(2.0, 0.45, 90.0), right);
    assert!(matches!(docking, Err(RouteError::GoalTaken)));
    let docking = Docking::new(guide(), pose(f64::NAN, 0.45, 90.0), right);
    assert!(matches!(docking, Err(RouteError::Number(_))));
}

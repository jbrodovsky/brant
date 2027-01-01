//! Whether a robot gets to its goal and touches nothing.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

mod job;
mod lanes;
mod shape;
mod unseen;
mod zones;

use std::sync::LazyLock;

use brant::map::{GridConfig, Mapper, MapperConfig, OccupancyGrid, PoseHistory, ScanPoints};
use brant::route::{Guide, GuideConfig, Progress, Reason, RouteError, Speeds};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Scan, Seen, Surroundings, Wall, navigator, position};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angle::{degree, radian};
use strapdown::uom::si::angular_velocity::degree_per_second;
use strapdown::uom::si::f64::{Angle, AngularVelocity, Length, Time, Velocity};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::time::second;
use strapdown::{Estimator, Micros, PlanarPose};
use strapdown_physics::Seed;

/// A place in each of the six rooms.
const ROOMS: [[f64; 2]; 6] = [[3.0, 2.5], [3.7, 8.0], [3.0, 13.5], [8.0, 3.5], [7.5, 9.5], [8.0, 12.5]];

/// A map of the office, made with where the robot truly was.
static OFFICE: LazyLock<OccupancyGrid> = LazyLock::new(|| {
    let plan = FloorPlan::office().unwrap();
    let mut robot = LidarRobot::new(plan.clone(), LidarConfig::small(), Seed::single(99)).unwrap();
    let mut map = OccupancyGrid::new(GridConfig::default()).unwrap();
    for place in plan.way() {
        for seen in robot.drive_to(*place).unwrap() {
            if let Seen::Scan(scan) = seen {
                let points = points_of(&scan, |time| robot.pose_at(time));
                map.add(&points, &robot.pose_at(points.taken_at())).unwrap();
            }
        }
    }
    map
});

fn points_of(scan: &Scan, pose_at: impl Fn(Micros) -> PlanarPose) -> ScanPoints {
    ScanPoints::straighten(&scan.view(), &PlanarPose::default(), pose_at).unwrap()
}

fn config() -> GuideConfig {
    GuideConfig::new(LidarRobot::radius())
}

/// The robot of the tests, and what it is told to do.
struct Drive {
    robot: LidarRobot,
    guide: Guide,
    speeds: Speeds,
}

impl Drive {
    fn new(plan: FloorPlan, seed: u64) -> Self {
        Self {
            robot: LidarRobot::new(plan, LidarConfig::small(), Seed::single(seed)).unwrap(),
            guide: Guide::new(&OFFICE, config()).unwrap(),
            speeds: Speeds::default(),
        }
    }

    /// Drives until the robot has arrived or given up. It never touches a wall on the way, and keeps its limits.
    fn go_to(&mut self, goal: [f64; 2], heading: Option<Angle>) -> Progress {
        self.guide.go_to(goal.into(), heading).unwrap();
        self.go_on(|_| {})
    }

    /// Drives on until the robot has arrived or has given up, and shows itself to `watch` after each step.
    fn go_on(&mut self, mut watch: impl FnMut(&LidarRobot)) -> Progress {
        for _ in 0..30_000 {
            let progress = self.tick();
            watch(&self.robot);
            let Some(progress) = progress else { continue };
            if matches!(progress, Progress::Arrived | Progress::GaveUp(_)) {
                return progress;
            }
        }
        panic!("still driving after five minutes, at {:?}", self.robot.pose());
    }

    fn tick(&mut self) -> Option<Progress> {
        let mut progress = None;
        for seen in self.robot.go(self.speeds.forward, self.speeds.turn_rate).unwrap() {
            let Seen::Scan(scan) = seen else { continue };
            let points = points_of(&scan, |time| self.robot.pose_at(time));
            let next = self
                .guide
                .step(&points, &self.robot.pose_at(points.taken_at()))
                .unwrap();
            // It may always stop.
            if next.speeds() != Speeds::default() {
                self.check_limits(next.speeds());
            }
            self.speeds = next.speeds();
            progress = Some(next);
        }
        assert!(!self.robot.is_at_a_wall().unwrap(), "at {:?}", self.robot.pose());
        progress
    }

    fn check_limits(&self, next: Speeds) {
        let (config, rounding) = (config(), 1.0 + 1e-9);
        let faster = next.forward - self.speeds.forward;
        assert!(next.forward <= config.speed * rounding, "{next:?}");
        assert!(next.turn_rate.abs() <= config.turn_rate * rounding, "{next:?}");
        let most = Velocity::from(config.acceleration * config.interval) * rounding;
        assert!(faster <= most, "{next:?}");
        let most = Velocity::from(config.braking * config.interval) * rounding;
        assert!(-faster <= most, "{next:?}");
        let most = AngularVelocity::from(config.turn_acceleration * config.interval) * rounding;
        assert!((next.turn_rate - self.speeds.turn_rate).abs() <= most, "{next:?}");
    }
}

fn office() -> FloorPlan {
    FloorPlan::office().unwrap()
}

/// The office with a box that isn't on the map.
fn with_box([south, west]: [f64; 2], [north, east]: [f64; 2]) -> FloorPlan {
    let corners = [[south, west], [south, east], [north, east], [north, west]].map(Vector2::from);
    let next = corners.into_iter().cycle().skip(1);
    let sides = corners.into_iter().zip(next).map(|(from, to)| Wall { from, to });
    let walls = office().walls().iter().copied().chain(sides).collect();
    FloorPlan::new("box", office().start(), walls).unwrap()
}

#[test]
fn it_drives_from_room_to_room() {
    let mut drive = Drive::new(office(), 1);
    for goal in ROOMS {
        assert_eq!(drive.go_to(goal, None), Progress::Arrived);
        let off = (position(&drive.robot.pose()) - Vector2::from(goal)).norm();
        assert!(off < 0.06, "{off} m off");
    }
    // The ways from door to door are 55 m, which take 110 s at full speed.
    let seconds = drive.robot.now().as_seconds();
    assert!(seconds < 180.0, "{seconds} s");
}

#[test]
fn it_points_where_it_should_at_the_goal() {
    let mut drive = Drive::new(office(), 2);
    for degrees in [90.0, -135.0] {
        let heading = Angle::new::<degree>(degrees);
        assert_eq!(drive.go_to([5.5, 3.0], Some(heading)), Progress::Arrived);
        let off = (drive.robot.pose().heading - heading).get::<degree>();
        let off = (off + 180.0).rem_euclid(360.0) - 180.0;
        assert!(off.abs() < 4.0, "{off} degrees off");
    }
}

#[test]
fn it_goes_around_a_box_that_is_not_on_the_map() {
    // The free way is first on one side, then on the other.
    for (south_west, north_east) in [([4.6, 5.0], [5.6, 5.6]), ([5.3, 5.0], [6.4, 5.6])] {
        let mut drive = Drive::new(with_box(south_west, north_east), 3);
        assert_eq!(drive.go_to([5.5, 9.0], None), Progress::Arrived);
    }
}

#[test]
fn it_gives_up_when_a_box_closes_the_only_way() {
    let mut drive = Drive::new(with_box([4.6, 5.0], [6.4, 5.6]), 4);
    assert_eq!(drive.go_to([5.5, 9.0], None), Progress::GaveUp(Reason::NoWay));
    assert_eq!(drive.speeds, Speeds::default());
    // It is ready for something else.
    assert_eq!(drive.go_to([5.5, 1.5], None), Progress::Arrived);
}

#[test]
fn it_gets_away_from_something_that_is_too_close() {
    // The robot starts at 5.5 north and 1 east, with a radius of 12 cm. The box begins 3 cm beside it.
    for (south_west, north_east) in [([5.65, 0.8], [5.9, 1.2]), ([5.0, 0.8], [5.35, 1.2])] {
        let mut drive = Drive::new(with_box(south_west, north_east), 6);
        assert_eq!(drive.go_to([5.5, 4.0], None), Progress::Arrived);
    }
}

/// Half a turn at 10 degrees/s takes longer than its patience.
#[test]
fn a_robot_that_turns_slowly_at_the_goal_does_not_give_up() {
    let mut drive = Drive::new(office(), 7);
    let slow = GuideConfig {
        turn_rate: AngularVelocity::new::<degree_per_second>(10.0),
        patience: Time::new::<second>(6.0),
        ..config()
    };
    drive.guide = Guide::new(&OFFICE, slow).unwrap();
    // It is there already.
    let (start, back) = (drive.robot.pose(), Angle::new::<degree>(179.0));
    let goal = [start.north, start.east].map(|along| along.get::<meter>());
    assert_eq!(drive.go_to(goal, Some(start.heading + back)), Progress::Arrived);
    assert!(drive.robot.now() > Micros(15_000_000));
}

#[test]
fn a_new_goal_or_a_stop_leaves_nothing_of_the_old_one() {
    let mut drive = Drive::new(office(), 9);
    assert_eq!(drive.go_to([5.5, 3.0], None), Progress::Arrived);
    // 8 cm on, which is near enough only for a robot that has been there and turns.
    let there = position(&drive.robot.pose());
    let goal = [there.x, there.y + 0.08];
    assert_eq!(drive.go_to(goal, None), Progress::Arrived);
    assert!((position(&drive.robot.pose()) - Vector2::from(goal)).norm() < 0.06);
    // Stopped at full speed, it starts from rest. `tick` checks how much faster it gets.
    drive.guide.go_to([5.5, 8.0].into(), None).unwrap();
    while drive.speeds.forward < config().speed * 0.99 {
        drive.tick();
    }
    drive.guide.stop();
    while drive.tick().is_none() {}
    assert_eq!(drive.speeds, Speeds::default());
    assert_eq!(drive.go_to([5.5, 8.0], None), Progress::Arrived);
}

#[test]
fn a_heading_that_is_not_a_number_is_refused() {
    let mut drive = Drive::new(office(), 5);
    for radians in [f64::NAN, f64::INFINITY] {
        let refused = drive
            .guide
            .go_to([5.5, 3.0].into(), Some(Angle::new::<radian>(radians)));
        assert!(matches!(refused, Err(RouteError::Number(_))), "{refused:?}");
    }
    assert_eq!(drive.guide.go_to([5.5, 3.0].into(), None).ok(), Some(()));
}

#[test]
fn a_goal_in_a_wall_is_refused_and_the_old_one_stays() {
    let mut drive = Drive::new(office(), 5);
    drive.guide.go_to([5.5, 3.0].into(), None).unwrap();
    let refused = drive.guide.go_to([4.6, 5.0].into(), None);
    assert!(matches!(refused, Err(RouteError::GoalTaken)), "{refused:?}");
    let arrived = (0..3_000).any(|_| drive.tick() == Some(Progress::Arrived));
    assert!(arrived);
}

#[test]
fn settings_that_make_no_sense_are_refused() {
    for wrong in [
        GuideConfig {
            shape: Length::default().into(),
            ..config()
        },
        GuideConfig {
            speed: Velocity::default() / 0.0,
            ..config()
        },
        GuideConfig {
            speeds_tried: 2,
            ..config()
        },
        GuideConfig {
            turns_tried: 101,
            ..config()
        },
        GuideConfig {
            look_ahead: Time::default(),
            ..config()
        },
    ] {
        assert!(matches!(Guide::new(&OFFICE, wrong), Err(RouteError::Number(_))));
    }
}

#[test]
fn the_way_that_it_has_in_mind_leads_to_the_goal_and_keeps_clear_of_the_walls() {
    let mut drive = Drive::new(office(), 7);
    let start = position(&drive.robot.pose());
    assert_eq!(
        drive.guide.way_from(start),
        Vec::<Vector2<f64>>::new(),
        "it has no goal"
    );
    let goal = Vector2::from(ROOMS[4]);
    drive.guide.go_to(goal, None).unwrap();
    let way = drive.guide.way_from(start);
    assert_eq!((way.first(), way.last()), (Some(&start), Some(&goal)));
    let office = LidarRobot::scene_among(office(), &Surroundings::default());
    let least = config().room + LidarRobot::radius() - Length::new::<meter>(0.1);
    for (from, to) in way.iter().zip(&way[1..]) {
        assert!((to - from).norm() < 0.25, "{from} to {to}");
        let there = PlanarPose {
            north: Length::new::<meter>(to.x),
            east: Length::new::<meter>(to.y),
            ..PlanarPose::default()
        };
        assert!(office.clearance(&there) > least, "{to}");
    }
    let outside = Vector2::new(-50.0, 0.0);
    assert_eq!(
        drive.guide.way_from(outside),
        Vec::<Vector2<f64>>::new(),
        "no way leads there"
    );
}

#[test]
fn a_robot_that_tries_fewer_ways_or_looks_farther_ahead_takes_longer() {
    let seconds_with = |change: fn(&mut GuideConfig)| {
        let mut drive = Drive::new(office(), 7);
        let mut settings = config();
        change(&mut settings);
        drive.guide = Guide::new(&OFFICE, settings).unwrap();
        assert_eq!(drive.go_to(ROOMS[4], None), Progress::Arrived);
        drive.robot.now().as_seconds()
    };
    let usual = seconds_with(|_| {});
    assert!(seconds_with(|settings| settings.turns_tried = 5) > usual + 0.2);
    assert!(seconds_with(|settings| settings.speeds_tried = 4) > usual + 0.2);
    assert!(seconds_with(|settings| settings.look_ahead = Time::new::<second>(3.0)) > usual + 4.0);
}

#[test]
fn a_robot_with_a_wider_margin_stays_farther_from_walls() {
    let nearest_with = |margin: Length| {
        let mut drive = Drive::new(office(), 7);
        drive.guide = Guide::new(&OFFICE, GuideConfig { margin, ..config() }).unwrap();
        drive.guide.go_to(ROOMS[4].into(), None).unwrap();
        let mut nearest = f64::INFINITY;
        let progress = drive.go_on(|robot| {
            let clearance = robot.scene().clearance(&robot.pose()) - LidarRobot::radius();
            nearest = nearest.min(clearance.get::<meter>());
        });
        assert_eq!(progress, Progress::Arrived, "with a margin of {margin:?}");
        nearest
    };
    // The door on its way leaves 38 cm to each side.
    let (usual, narrow) = (nearest_with(config().margin), nearest_with(Length::new::<meter>(0.25)));
    assert!(usual > 0.15 && usual > narrow + 0.03, "{usual} and {narrow} m");
}

/// Nothing here knows where the robot truly is: it maps the office, and then drives by its own map.
#[test]
fn it_drives_by_a_map_that_it_made_itself() {
    let plan = office();
    let start = plan.start();
    let mut robot = LidarRobot::new(plan.clone(), LidarConfig::small(), Seed::single(8)).unwrap();
    let mut wheels = navigator(PlanarPose::default()).unwrap();
    let mut history = PoseHistory::new(Micros(500_000));
    let mut mapper = Mapper::new(&start, MapperConfig::default()).unwrap();
    let mut take = |mapper: &mut Mapper, seen: Seen| match seen {
        Seen::Sensor(event) => {
            wheels.handle(&event, &mut |_| {}).unwrap();
            history.push(event.available_at, wheels.pose()).unwrap();
            None
        }
        Seen::Scan(scan) => {
            let pose_at = |time| history.at(time).unwrap();
            mapper.step(&scan.view(), pose_at).unwrap();
            Some(points_of(&scan, pose_at))
        }
    };
    let mut seen = robot.wait(20).unwrap();
    for place in plan.way() {
        seen.extend(robot.drive_to(*place).unwrap());
    }
    for seen in seen {
        take(&mut mapper, seen);
    }
    let mut guide = Guide::new(mapper.map().unwrap(), config()).unwrap();
    let mut speeds = Speeds::default();
    for room in ROOMS {
        guide.go_to(room.into(), None).unwrap();
        let mut progress = Progress::Waiting;
        while progress != Progress::Arrived {
            let corrections = mapper.corrections();
            for seen in robot.go(speeds.forward, speeds.turn_rate).unwrap() {
                let Some(points) = take(&mut mapper, seen) else {
                    continue;
                };
                if mapper.corrections() != corrections {
                    guide.renew_map(mapper.map().unwrap()).unwrap();
                }
                progress = guide.step(&points, &mapper.pose()).unwrap();
                assert!(!matches!(progress, Progress::GaveUp(_)), "{progress:?}");
                speeds = progress.speeds();
            }
            assert!(!robot.is_at_a_wall().unwrap());
            assert!(robot.now() < Micros(600_000_000), "at {:?}", robot.pose());
        }
        let off = (position(&robot.pose()) - Vector2::from(room)).norm();
        assert!(off < 0.12, "{off} m off");
    }
}

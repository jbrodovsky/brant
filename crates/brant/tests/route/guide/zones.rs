//! Places where the robot isn't welcome, or has to be slow.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use brant::route::{Attempt, Guide, Job, JobProgress, Layer, Progress, Reason, RouteError, Rule, Stop, Zone};
use brant::world::{LidarRobot, position};
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::f64::{Length, Velocity};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::velocity::meter_per_second;

use super::{Drive, OFFICE, config, office};

/// The part of the corridor between two places to the east. It is 1.8 m wide, from 4.6 to 6.4 m north.
fn corridor(south: f64, north: f64, west: f64, east: f64, rule: Rule) -> Zone {
    let corners = [[south, west], [south, east], [north, east], [north, west]];
    Zone::new(corners.map(Vector2::from).to_vec(), rule).unwrap()
}

fn drive(zone: Zone) -> Drive {
    let mut drive = Drive::new(office(), 1);
    drive.guide = Guide::new(&OFFICE, config()).unwrap().with_layers(vec![Arc::new(zone)]);
    drive
}

/// Drives to the other end of the corridor, and calls `check` with where the robot is all the time.
fn drive_along(drive: &mut Drive, mut check: impl FnMut(&LidarRobot, Vector2<f64>)) -> Progress {
    drive.guide.go_to([5.5, 9.0].into(), None).unwrap();
    for _ in 0..10_000 {
        if let Some(progress @ (Progress::Arrived | Progress::GaveUp(_))) = drive.tick() {
            return progress;
        }
        check(&drive.robot, position(&drive.robot.pose()));
    }
    panic!("still driving, at {:?}", drive.robot.pose());
}

#[test]
fn no_part_of_the_robot_gets_into_a_closed_zone() {
    // First the one half of the corridor, then the other.
    for (south, north) in [(4.0, 5.5), (5.3, 7.0)] {
        let mut drive = drive(corridor(south, north, 4.0, 5.0, Rule::Closed));
        let mut nearest = f64::INFINITY;
        let progress = drive_along(&mut drive, |_, place| {
            let off = [south - place.x, place.x - north, 4.0 - place.y, place.y - 5.0].map(|off| off.max(0.0));
            let off = Vector2::new(off[0].max(off[1]), off[2].max(off[3])).norm();
            nearest = nearest.min(off);
        });
        assert_eq!(progress, Progress::Arrived);
        let radius = LidarRobot::radius().get::<meter>();
        assert!(nearest > radius, "{nearest}");
    }
}

#[test]
fn it_is_slow_where_it_has_to_be_and_only_there() {
    let slowly = Rule::AtMost(Velocity::new::<meter_per_second>(0.2));
    let mut drive = drive(corridor(4.0, 7.0, 4.0, 5.0, slowly));
    let (mut inside, mut outside) = (0.0_f64, 0.0_f64);
    let mut last = position(&drive.robot.pose());
    let progress = drive_along(&mut drive, |_, place| {
        let speed = (place - last).norm() / 0.01;
        last = place;
        // The map has cells of 5 cm, and the wheels take a moment to get slower.
        if (4.05..4.95).contains(&place.y) {
            inside = inside.max(speed);
        } else {
            outside = outside.max(speed);
        }
    });
    assert_eq!(progress, Progress::Arrived);
    assert!(inside < 0.215, "{inside} m/s");
    assert!(outside > 0.45, "{outside} m/s");
}

#[test]
fn a_goal_in_a_closed_zone_is_refused() {
    let mut drive = drive(corridor(4.0, 7.0, 4.0, 5.0, Rule::Closed));
    let refused = drive.guide.go_to([5.5, 4.5].into(), None);
    assert!(matches!(refused, Err(RouteError::GoalTaken)));
    // The zone closes the whole corridor.
    assert_eq!(drive.go_to([5.5, 9.0], None), Progress::GaveUp(Reason::NoWay));
}

/// Something that opens and closes the whole floor or a part of it.
#[derive(Debug)]
struct Gate {
    zone: Zone,
    is_open: AtomicBool,
}

impl Layer for Gate {
    fn rule(&self, place: Vector2<f64>) -> Rule {
        if self.is_open.load(Ordering::Relaxed) {
            Rule::Free
        } else {
            self.zone.rule(place)
        }
    }

    fn rule_in(&self, middle: Vector2<f64>, side: f64) -> Rule {
        if self.is_open.load(Ordering::Relaxed) {
            Rule::Free
        } else {
            self.zone.rule_in(middle, side)
        }
    }
}

#[test]
fn a_layer_can_change_while_the_robot_drives() {
    let gate = Arc::new(Gate {
        zone: corridor(4.0, 7.0, 4.0, 5.0, Rule::Closed),
        is_open: AtomicBool::new(false),
    });
    let mut drive = Drive::new(office(), 1);
    drive.guide = Guide::new(&OFFICE, config()).unwrap().with_layers(vec![gate.clone()]);
    drive.guide.go_to([5.5, 9.0].into(), None).unwrap();
    for _ in 0..500 {
        drive.tick();
    }
    assert!(position(&drive.robot.pose()).y < 3.9);
    gate.is_open.store(true, Ordering::Relaxed);
    // Until it is in the middle of it.
    for _ in 0..1000 {
        if position(&drive.robot.pose()).y > 4.5 {
            break;
        }
        drive.tick();
    }
    assert!(position(&drive.robot.pose()).y > 4.5);
    gate.is_open.store(false, Ordering::Relaxed);
    for _ in 0..200 {
        drive.tick();
    }
    let place = position(&drive.robot.pose());
    assert!(place.y < 5.0, "{place:?}");
    assert_eq!(drive.speeds, brant::route::Speeds::default());
    gate.is_open.store(true, Ordering::Relaxed);
    assert_eq!(drive.go_to([5.5, 9.0], None), Progress::Arrived);
}

/// It starts 1 m east, and backs up when it is stuck.
#[test]
fn it_does_not_back_up_into_a_closed_zone() {
    let west = corridor(4.0, 7.0, 0.0, 0.8, Rule::Closed);
    let ahead = corridor(4.0, 7.0, 1.4, 5.0, Rule::Closed);
    let guide = Guide::new(&OFFICE, config())
        .unwrap()
        .with_layers(vec![Arc::new(west), Arc::new(ahead)]);
    let mut drive = Drive::new(office(), 1);
    let stop = Stop {
        place: Vector2::new(5.5, 9.0),
        heading: None,
    };
    let back = Attempt::BackUp(Length::new::<meter>(0.5));
    let mut job = Job::new(guide, vec![stop]).unwrap().with_attempts(vec![back]).unwrap();
    for _ in 0..5_000 {
        let speeds = drive.speeds;
        for seen in drive.robot.go(speeds.forward, speeds.turn_rate).unwrap() {
            let brant::world::Seen::Scan(scan) = seen else { continue };
            let points = super::points_of(&scan, |time| drive.robot.pose_at(time));
            let progress = job.step(&points, &drive.robot.pose_at(points.taken_at())).unwrap();
            drive.speeds = progress.speeds();
            if matches!(progress, JobProgress::GaveUp(..)) {
                return;
            }
        }
        let east = position(&drive.robot.pose()).y;
        assert!(east > 0.8 + LidarRobot::radius().get::<meter>(), "{east}");
    }
    panic!("it never gave up");
}

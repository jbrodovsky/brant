//! How well scans say how a robot moves.
// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::num::NonZeroUsize;

use brant::map::{Beam, LaserScan, PoseHistory, ScanMotion, ScanOdometry, ScanOdometryConfig};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Scan, Seen, navigator, seen_from};
use strapdown::nalgebra::{Vector2, Vector3};
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;
use strapdown::{Estimator, Micros, NavError, PlanarNavigator, PlanarPose};
use strapdown_physics::Seed;

fn odometry() -> ScanOdometry {
    ScanOdometry::new(ScanOdometryConfig::default()).unwrap()
}

/// Forward, right and heading, in metres and radians.
fn numbers(pose: &PlanarPose) -> Vector3<f64> {
    let heading = pose.heading.value;
    Vector3::new(pose.north.value, pose.east.value, heading.sin().atan2(heading.cos()))
}

/// One way through a building, seen by the wheels and by the scans.
struct Drive {
    /// Where the robot was at the end of the first and of the last scan.
    ends: [PlanarPose; 2],
    wheels: PlanarNavigator,
    scans: ScanOdometry,
    /// The errors of each motion of `scans`, each divided by its deviation, and the motion.
    motions: Vec<(Vector3<f64>, ScanMotion)>,
}

impl Drive {
    fn new(plan: &FloorPlan, seed: u64) -> Self {
        let mut robot = LidarRobot::new(plan.clone(), LidarConfig::small(), Seed::single(seed)).unwrap();
        let start = robot.pose();
        let mut drive = Self {
            ends: [start; 2],
            wheels: navigator(start).unwrap(),
            scans: odometry(),
            motions: Vec::new(),
        };
        let mut history = PoseHistory::new(Micros(500_000));
        for place in plan.way() {
            for seen in robot.drive_to(*place).unwrap() {
                match seen {
                    Seen::Sensor(event) => {
                        drive.wheels.handle(&event, &mut |_| {}).unwrap();
                        history.push(event.available_at, drive.wheels.pose()).unwrap();
                    }
                    Seen::Scan(scan) => {
                        let motion = drive
                            .scans
                            .step(&scan.view(), |time| history.at(time).unwrap())
                            .unwrap();
                        let end = robot.pose_at(scan.view().beams().last().unwrap().time);
                        drive.ends[1] = end;
                        match motion {
                            None => drive.ends[0] = end,
                            Some(motion) => drive.check(&robot, motion),
                        }
                    }
                }
            }
        }
        drive
    }

    fn check(&mut self, robot: &LidarRobot, motion: ScanMotion) {
        let truth = seen_from(&robot.pose_at(motion.from), &robot.pose_at(motion.to));
        let error = numbers(&motion.moved) - numbers(&truth);
        let deviations = motion.covariance.diagonal().map(f64::sqrt);
        self.motions.push((error.component_div(&deviations), motion));
    }

    /// How far off the end is, in metres and radians.
    fn error_of(&self, odometry: &ScanOdometry) -> (f64, f64) {
        let error = numbers(&odometry.pose()) - numbers(&seen_from(&self.ends[0], &self.ends[1]));
        (error.xy().norm(), error.z.abs())
    }

    fn error_of_wheels(&self) -> f64 {
        numbers(&seen_from(&self.ends[1], &self.wheels.pose())).xy().norm()
    }

    /// The mean squares of the errors by their deviations. They are 1 if the deviations are right, and less if these are too
    /// careful.
    fn squares(&self) -> Vector3<f64> {
        let squares = self.motions.iter().map(|(error, _)| error.component_mul(error));
        squares.sum::<Vector3<f64>>() / self.motions.len() as f64
    }
}

/// 44 m through a building with corners.
#[test]
fn scans_drift_much_less_than_wheels() {
    for plan in [FloorPlan::office().unwrap(), FloorPlan::ring().unwrap()] {
        for seed in 0..3 {
            let drive = Drive::new(&plan, seed);
            let (position, heading) = drive.error_of(&drive.scans);
            assert!(position < 0.15 && heading < 0.015, "{seed}: {position} {heading}");
            let wheels = drive.error_of_wheels();
            assert!(wheels > 2.0 * position, "{seed}: {wheels} {position}");
            let squares = drive.squares();
            assert!(squares.max() < 1.5 && squares.min() > 0.05, "{squares}");
        }
    }
}

/// The corridor is 40 m long, and the lidar sees 12 m.
#[test]
fn in_a_corridor_it_says_that_it_does_not_know_the_way_along() {
    let plan = FloorPlan::corridor().unwrap();
    for seed in 0..3 {
        let drive = Drive::new(&plan, seed);
        // Which part of the motions is off by more than 5 cm for all it knows: forward, right, and heading.
        let unknown = |axis: usize| {
            let deviations = drive
                .motions
                .iter()
                .map(|(_, motion)| motion.covariance[(axis, axis)].sqrt());
            deviations.filter(|deviation| *deviation > 0.05).count()
        };
        // About 14 m of the way are farther than 12 m from both ends.
        assert!((200..450).contains(&unknown(0)), "{}", unknown(0));
        assert_eq!((unknown(1), unknown(2)), (0, 0));
        // Meanwhile, the wheels say how far it goes, and the scans keep the heading.
        let (position, heading) = drive.error_of(&drive.scans);
        assert!(position < 0.3 && heading < 0.015, "{seed}: {position} {heading}");
        assert!(drive.squares().max() < 1.5, "{}", drive.squares());
    }
}

/// The first scans of a robot that stands in the office.
fn standing(count: usize) -> Vec<Scan> {
    let mut robot = LidarRobot::new(FloorPlan::office().unwrap(), LidarConfig::small(), Seed::single(1)).unwrap();
    let mut scans = Vec::new();
    while scans.len() < count {
        let seen = robot.wait(1).unwrap();
        scans.extend(seen.into_iter().filter_map(|seen| match seen {
            Seen::Scan(scan) => Some(scan),
            Seen::Sensor(_) => None,
        }));
    }
    scans
}

fn still(_: Micros) -> PlanarPose {
    PlanarPose::default()
}

#[test]
fn a_robot_that_stands_still_does_not_drift() {
    let mut odometry = odometry();
    for scan in standing(300) {
        odometry.step(&scan.view(), still).unwrap();
    }
    let pose = numbers(&odometry.pose());
    assert!(pose.xy().norm() < 0.01 && pose.z.abs() < 0.003, "{pose}");
}

#[test]
fn a_scan_that_shows_nothing_begins_anew_and_one_from_the_past_is_refused() {
    let scans = standing(4);
    let mut odometry = odometry();
    assert_eq!(odometry.step(&scans[0].view(), still).unwrap(), None);
    assert!(odometry.step(&scans[1].view(), still).unwrap().is_some());
    let result = odometry.step(&scans[0].view(), still);
    assert!(matches!(result, Err(NavError::TimeMismatch { .. })), "{result:?}");
    let nothing = vec![None::<Length>; 360];
    let dark = LaserScan {
        ranges: &nothing,
        ..scans[2].view()
    };
    assert_eq!(odometry.step(&dark, still).unwrap(), None);
    assert_eq!(odometry.step(&scans[3].view(), still).unwrap(), None);
}

/// How far a beam goes, to the first of what it hits anyhow and somebody who walks along with the robot.
fn beside(beam: &Beam) -> Option<Length> {
    let time = beam.time.as_seconds();
    // An arm's length to the right, now a little ahead and now a little behind.
    let middle = Vector2::new(0.3 * (1.3 * time).sin(), 0.8);
    let sight = Vector2::new(beam.angle.value.cos(), beam.angle.value.sin());
    let nearest = middle.dot(&sight);
    let half = 0.25_f64.powi(2) - (middle - sight * nearest).norm_squared();
    let is_hit = nearest > 0.0 && half > 0.0;
    let person = is_hit.then(|| Length::new::<meter>(nearest - half.sqrt()));
    [beam.range, person].into_iter().flatten().reduce(Length::min)
}

/// How far off the scans are at the end if somebody walks along, in metres, when each is compared with this many.
fn error_in_company(plan: &FloorPlan, seed: u64, compared_with: usize) -> f64 {
    let mut robot = LidarRobot::new(plan.clone(), LidarConfig::small(), Seed::single(seed)).unwrap();
    let mut wheels = navigator(robot.pose()).unwrap();
    let mut history = PoseHistory::new(Micros(500_000));
    let mut odometry = ScanOdometry::new(ScanOdometryConfig {
        compared_with: NonZeroUsize::new(compared_with).unwrap(),
        ..ScanOdometryConfig::default()
    })
    .unwrap();
    let mut ends = Vec::new();
    for seen in plan.way().iter().flat_map(|place| robot.drive_to(*place).unwrap()) {
        match seen {
            Seen::Sensor(event) => {
                wheels.handle(&event, &mut |_| {}).unwrap();
                history.push(event.available_at, wheels.pose()).unwrap();
            }
            Seen::Scan(scan) => {
                let ranges: Vec<_> = scan.view().beams().map(|beam| beside(&beam)).collect();
                let scan = LaserScan {
                    ranges: &ranges,
                    ..scan.view()
                };
                odometry.step(&scan, |time| history.at(time).unwrap()).unwrap();
                ends.push(scan.beams().last().unwrap().time);
            }
        }
    }
    let [first, last] = [ends.first(), ends.last()].map(|time| robot.pose_at(*time.unwrap()));
    (numbers(&odometry.pose()) - numbers(&seen_from(&first, &last)))
        .xy()
        .norm()
}

#[test]
fn who_walks_along_does_not_drag_the_robot() {
    let plan = FloorPlan::office().unwrap();
    for seed in 0..3 {
        let [one, ten] = [1, 10].map(|compared_with| error_in_company(&plan, seed, compared_with));
        assert!(ten < 0.03 && ten < one / 2.0, "{seed}: {one} {ten}");
    }
}

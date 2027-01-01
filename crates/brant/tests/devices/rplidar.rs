//! The driver of the RPLIDAR against the simulated one.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use brant::devices::{BadLine, Faults, Rplidar as Device, Sent};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Scan, Seen};
use brant_drivers::LinkState;
use brant_drivers::lidar::{LidarPoint, Turns};
use brant_drivers::rplidar::{C1_BAUD_RATE, Rplidar};
use strapdown::Micros;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::length::meter;
use strapdown_physics::Seed;

/// What a robot's lidar sees on a drive of a few seconds.
fn drive() -> Vec<Scan> {
    let config = LidarConfig::rplidar_c1();
    let mut robot = LidarRobot::new(FloorPlan::office().unwrap(), config, Seed::single(3)).unwrap();
    let seen = robot.drive_to(Vector2::new(5.5, 3.0)).unwrap();
    seen.into_iter()
        .filter_map(|seen| match seen {
            Seen::Scan(scan) => Some(scan),
            Seen::Sensor(_) => None,
        })
        .collect()
}

/// Lets the driver talk to the device until `until`, some times a millisecond.
fn talk(lidar: &mut Rplidar, device: &mut Device, from: Micros, until: Micros) {
    for now in (from.0..until.0).step_by(500).map(Micros) {
        let mut requests = Vec::new();
        lidar.set_up(now, &mut requests);
        for byte in device.receive(&requests, now) {
            assert_eq!(lidar.receive(byte, now), None);
        }
    }
}

/// Sends the scans over the line to a driver that has started the lidar, and gives its points.
fn read(scans: &[Scan], line: &mut BadLine) -> (Vec<LidarPoint>, Rplidar) {
    let (mut lidar, mut device) = (Rplidar::new(C1_BAUD_RATE), Device::new());
    // Before the first turn, so that this one is read too.
    talk(&mut lidar, &mut device, Micros(0), Micros(100_000));
    assert!(device.is_measuring());
    let mut points = Vec::new();
    for sent in scans.iter().flat_map(|scan| device.see(&scan.view())) {
        let came: Sent = line.pass(&sent);
        for byte in came.bytes {
            points.extend(lidar.receive(byte, came.at).into_iter().flatten());
        }
    }
    (points, lidar)
}

/// How many points are right, and how many are wrong. All angles have to be right, and all times up to some microseconds.
fn compare(points: &[LidarPoint], scans: &[Scan], largest_time_error: u64) -> (usize, usize) {
    let truth: Vec<_> = scans
        .iter()
        .flat_map(|scan| scan.view().beams().collect::<Vec<_>>())
        .collect();
    let (mut right, mut wrong) = (0_usize, 0_usize);
    for point in points {
        // The beam nearest in time among those with this angle.
        let angle = point.angle.get::<degree>();
        let is_near = |other: f64| (other - angle + 180.0).rem_euclid(360.0) - 180.0;
        let near = truth.partition_point(|beam| beam.time.0.saturating_add(30_000) < point.measured_at.0);
        let beam = truth[near..]
            .iter()
            .take(300)
            .min_by(|a, b| {
                let off = |beam: &brant::map::Beam| is_near(beam.angle.get::<degree>()).abs();
                off(a).total_cmp(&off(b))
            })
            .unwrap();
        assert!(
            is_near(beam.angle.get::<degree>()).abs() < 0.03,
            "a point is at the wrong angle"
        );
        let off = beam.time.0.abs_diff(point.measured_at.0);
        assert!(off <= largest_time_error, "a point is {off} us off");
        let is_right = match (point.range, beam.range) {
            (Some(found), Some(range)) => (found - range).get::<meter>().abs() < 0.000_501,
            (found, range) => found.is_none() && range.is_none(),
        };
        let count = if is_right { &mut right } else { &mut wrong };
        *count = count.saturating_add(1);
    }
    (right, wrong)
}

#[test]
fn the_driver_starts_the_lidar_and_reads_what_it_saw() {
    let scans = drive();
    let (points, lidar) = read(&scans, &mut BadLine::new(Faults::default(), Seed::single(1)));
    assert_eq!(lidar.broken_packets(), 0);
    // The last packet waits for the next one.
    assert!(points.len() + 80 > scans.len() * 500);
    assert_eq!(compare(&points, &scans, 20), (points.len(), 0));
    let mut turns = Turns::new();
    let sizes: Vec<usize> = points
        .iter()
        .filter_map(|point| turns.add(point).map(|turn| turn.ranges.len()))
        .collect();
    assert!(sizes.len() + 2 >= scans.len());
    assert!(sizes.iter().all(|size| *size == 500), "{sizes:?}");
}

#[test]
fn a_bad_line_leaves_holes_and_no_wrong_ranges() {
    let scans = drive();
    let faults = Faults {
        flipped: 5e-4,
        lost: 5e-4,
        longest_delay: Micros(6_000),
    };
    let (points, lidar) = read(&scans, &mut BadLine::new(faults, Seed::single(1)));
    assert!(lidar.broken_packets() > 20);
    // The delays of the line are known after a second.
    let settled = Micros(scans[10].view().started_at.0);
    let (early, late) = points.split_at(points.partition_point(|point| point.measured_at < settled));
    let (early, late) = (compare(early, &scans, 12_000), compare(late, &scans, 1_000));
    let (right, wrong) = (early.0 + late.0, early.1 + late.1);
    println!("{right} right and {wrong} wrong of {}", scans.len() * 500);
    assert_eq!(wrong, 0);
    assert!(right > scans.len() * 500 * 8 / 10);
}

/// As from an adapter whose buffer runs over. No byte of a lost packet comes, so only the angles show it.
#[test]
fn whole_packets_that_are_lost_leave_no_wrong_points() {
    let scans = drive();
    let (mut lidar, mut device) = (Rplidar::new(C1_BAUD_RATE), Device::new());
    talk(&mut lidar, &mut device, Micros(0), Micros(100_000));
    let mut line = BadLine::new(Faults::default(), Seed::single(1));
    let mut points = Vec::new();
    for (number, sent) in scans.iter().flat_map(|scan| device.see(&scan.view())).enumerate() {
        if number % 10 == 7 {
            continue;
        }
        let came = line.pass(&sent);
        points.extend(
            came.bytes
                .iter()
                .filter_map(|byte| lidar.receive(*byte, came.at))
                .flatten(),
        );
    }
    assert!(lidar.broken_packets() > 20);
    // The points of each packet before a lost one are there as well.
    assert!(points.len() > scans.len() * 500 * 8 / 10);
    assert_eq!(compare(&points, &scans, 20), (points.len(), 0));
}

#[test]
fn a_lidar_that_lost_its_power_is_started_again() {
    let scans = drive();
    let (_, mut lidar) = read(&scans, &mut BadLine::new(Faults::default(), Seed::single(1)));
    let last = scans.last().unwrap().view();
    let end = Micros(last.started_at.0 + last.duration.0);
    // A new one, as after a loss of power.
    let mut device = Device::new();
    let silent_at = Micros(end.0 + 600_000);
    assert!(matches!(lidar.state(silent_at), LinkState::Silent { .. }));
    talk(&mut lidar, &mut device, end, Micros(end.0 + 700_000));
    assert!(device.is_measuring());
}

/// Over a serial port of Linux, whose cable is pulled and plugged in again.
#[cfg(target_os = "linux")]
mod over_a_serial_port {
    use super::drive;
    use brant::devices::{PseudoTerminal, Rplidar as Device};
    use brant_drivers::LinkState;
    use brant_drivers::rplidar::{C1_BAUD_RATE, Rplidar};
    use brant_drivers::serial::{Clock, SerialLine};
    use strapdown::Micros;

    #[test]
    fn a_pulled_cable_is_noticed_and_goes_on_when_it_is_back() {
        let path = std::env::temp_dir().join(format!("brant-rplidar-{}", std::process::id()));
        let mut port = PseudoTerminal::new(&path).unwrap();
        let mut line = SerialLine::new(&path, C1_BAUD_RATE);
        let mut lidar = Rplidar::new(C1_BAUD_RATE);
        let clock = Clock::start();
        let scan = drive().remove(0);

        // Until so many points came, or for five seconds.
        let mut measure = |port: &mut PseudoTerminal, device: &mut Device, enough: usize| {
            let (mut buffer, mut points) = ([0; 256], 0);
            let give_up = Micros(clock.now().0 + 5_000_000);
            while points < enough && clock.now() < give_up {
                let mut requests = Vec::new();
                lidar.set_up(clock.now(), &mut requests);
                line.write(&requests);
                let answers = device.receive(&port.receive().unwrap(), clock.now());
                port.send(&answers).unwrap();
                for sent in device.see(&scan.view()) {
                    port.send(&sent.bytes).unwrap();
                }
                let bytes = line.read(&mut buffer);
                let now = clock.now();
                points += bytes
                    .iter()
                    .filter_map(|byte| lidar.receive(*byte, now))
                    .flatten()
                    .count();
            }
            (points, lidar.state(clock.now()), line.problem().is_some())
        };
        let (points, state, has_problem) = measure(&mut port, &mut Device::new(), 2_000);
        assert!(points >= 2_000 && state == LinkState::Working && !has_problem);

        port.unplug().unwrap();
        let (points, state, has_problem) = measure(&mut port, &mut Device::new(), 2_000);
        assert!(points < 2_000 && matches!(state, LinkState::Silent { .. }) && has_problem);

        // The lidar had its power from the same cable, so it stands still.
        port.plug_in().unwrap();
        let (points, state, has_problem) = measure(&mut port, &mut Device::new(), 2_000);
        assert!(points >= 2_000 && state == LinkState::Working && !has_problem);
    }
}

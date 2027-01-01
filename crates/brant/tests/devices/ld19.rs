//! The driver of the LD19 against the simulated one.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use brant::devices::{BadLine, Faults, Ld19 as Device, Sent};
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Seen};
use brant_drivers::LinkState;
use brant_drivers::ld19::Ld19;
use brant_drivers::lidar::Turns;
use strapdown::Micros;
use strapdown::nalgebra::Vector2;
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::Length;
use strapdown::uom::si::length::meter;
use strapdown_physics::Seed;

/// A turn: when it started, how long it took, where it began and its ranges.
struct Turn {
    started_at: Micros,
    duration: Micros,
    first_angle: f64,
    angle_step: f64,
    ranges: Vec<Option<Length>>,
}

/// What a robot's lidar sees on a drive of a few seconds, and the packets in which an LD19 sends it.
fn drive() -> (Vec<Turn>, Vec<Sent>) {
    let mut robot = LidarRobot::new(FloorPlan::office().unwrap(), LidarConfig::ld19(), Seed::single(3)).unwrap();
    let mut device = Device::new();
    let (mut turns, mut sent) = (Vec::new(), Vec::new());
    for seen in robot.drive_to(Vector2::new(5.5, 3.0)).unwrap() {
        if let Seen::Scan(scan) = seen {
            let view = scan.view();
            sent.extend(device.see(&view));
            turns.push(Turn {
                started_at: view.started_at,
                duration: view.duration,
                first_angle: view.first_angle.get::<degree>(),
                angle_step: view.angle_step.get::<degree>(),
                ranges: view.ranges.to_vec(),
            });
        }
    }
    (turns, sent)
}

fn read(sent: &[Sent]) -> (Vec<Turn>, Ld19) {
    let mut lidar = Ld19::new();
    let mut turns = Turns::new();
    let mut found = Vec::new();
    for sent in sent {
        for byte in &sent.bytes {
            for point in lidar.receive(*byte, sent.at).iter().flat_map(|packet| &packet.points) {
                found.extend(turns.add(point).map(|turn| Turn {
                    started_at: turn.started_at,
                    duration: turn.duration,
                    first_angle: turn.first_angle.get::<degree>(),
                    angle_step: turn.angle_step.get::<degree>(),
                    ranges: turn.ranges.to_vec(),
                }));
            }
        }
    }
    (found, lidar)
}

/// How far each beam is from the true one that is nearest to it in angle, or `None` for a hole.
fn compare(found: &Turn, truth: &Turn) -> Vec<Option<f64>> {
    assert!(
        found.started_at.0.abs_diff(truth.started_at.0) < 3_000,
        "a turn started at the wrong time"
    );
    assert!(
        found.duration.0.abs_diff(truth.duration.0) < 2_000,
        "a turn took the wrong time"
    );
    let beam = |index: usize| {
        let angle = found.first_angle + found.angle_step * index as f64 - truth.first_angle;
        let nearest = (angle / truth.angle_step).round();
        assert!(
            (angle - nearest * truth.angle_step).abs() < 0.03,
            "beam {index} points somewhere else"
        );
        (0..truth.ranges.len()).find(|index| (*index as f64 - nearest).abs() < 0.5)
    };
    let ranges = found.ranges.iter().enumerate();
    ranges
        .map(|(index, range)| {
            let expected = truth.ranges[beam(index)?]?;
            Some((range.as_ref()?.get::<meter>() - expected.get::<meter>()).abs())
        })
        .collect()
}

#[test]
fn the_driver_reads_what_the_lidar_saw() {
    let (truth, sent) = drive();
    let (found, lidar) = read(&sent);
    assert_eq!(lidar.broken_packets(), 0);
    // The first turn is only known to begin with the second, and the last is still going on.
    assert!(found.len() + 2 >= truth.len() && found.len() > 30);
    for turn in &found {
        let truth = truth
            .iter()
            .min_by_key(|truth| truth.started_at.0.abs_diff(turn.started_at.0))
            .unwrap();
        assert_eq!(turn.ranges.len(), 450);
        let holes = |turn: &Turn| turn.ranges.iter().filter(|range| range.is_none()).count();
        assert_eq!(holes(turn), holes(truth));
        // The lidar sends whole millimetres.
        assert!(compare(turn, truth).iter().flatten().all(|error| *error <= 0.000_501));
    }
}

#[test]
fn a_bad_line_leaves_holes_and_no_wrong_ranges() {
    let (truth, sent) = drive();
    let faults = Faults {
        flipped: 1e-3,
        lost: 1e-3,
        longest_delay: Micros(0),
    };
    let mut line = BadLine::new(faults, Seed::single(1));
    let came: Vec<Sent> = sent.iter().map(|sent| line.pass(sent)).collect();
    let (found, lidar) = read(&came);
    assert!(lidar.broken_packets() > 20);
    let mut wrong = 0;
    let mut right = 0;
    for turn in &found {
        let truth = truth
            .iter()
            .min_by_key(|truth| truth.started_at.0.abs_diff(turn.started_at.0))
            .unwrap();
        for error in compare(turn, truth).iter().flatten() {
            if *error > 0.002 { wrong += 1 } else { right += 1 }
        }
    }
    println!("{} of {} turns, {right} right, {wrong} wrong", found.len(), truth.len());
    // One packet in 11 is broken.
    assert_eq!(wrong, 0);
    assert!(right > 12 * sent.len() * 8 / 10);
}

#[test]
fn the_state_shows_a_lidar_that_stops() {
    let (_, sent) = drive();
    let (_, lidar) = read(&sent);
    let last = sent.last().unwrap().at;
    assert_eq!(lidar.state(last), LinkState::Working);
    assert_eq!(lidar.state(Micros(last.0 + 600_000)), LinkState::Silent { since: last });
}

/// Over a serial port of Linux, whose cable is pulled and plugged in again.
#[cfg(target_os = "linux")]
mod over_a_serial_port {
    use super::drive;
    use brant::devices::PseudoTerminal;
    use brant_drivers::LinkState;
    use brant_drivers::ld19::{BAUD_RATE, Ld19};
    use brant_drivers::serial::{Clock, SerialLine};
    use strapdown::Micros;
    use strapdown::uom::si::f64::Length;

    /// Sends some packets, and gives the ranges that come out of the driver.
    fn exchange(
        port: &mut PseudoTerminal,
        line: &mut SerialLine,
        lidar: &mut Ld19,
        clock: &Clock,
    ) -> Vec<Option<Length>> {
        let mut buffer = [0; 256];
        let mut ranges = Vec::new();
        // So that the port is open before the bytes come.
        line.read(&mut buffer);
        for sent in drive().1.iter().take(50) {
            port.send(&sent.bytes).unwrap();
            loop {
                let bytes = line.read(&mut buffer);
                if bytes.is_empty() {
                    break;
                }
                let now = clock.now();
                let packets = bytes.iter().filter_map(|byte| lidar.receive(*byte, now));
                ranges.extend(packets.flat_map(|packet| packet.points.map(|point| point.range)));
            }
        }
        ranges
    }

    #[test]
    fn a_pulled_cable_is_noticed_and_goes_on_when_it_is_back() {
        let path = std::env::temp_dir().join(format!("brant-ld19-{}", std::process::id()));
        let mut port = PseudoTerminal::new(&path).unwrap();
        let mut line = SerialLine::new(&path, BAUD_RATE);
        let mut lidar = Ld19::new();
        let clock = Clock::start();
        let before = exchange(&mut port, &mut line, &mut lidar, &clock);
        assert_eq!(before.len(), 600);
        // Bytes that wait and have no place to go are no pulled cable.
        port.send(b"?").unwrap();
        assert_eq!(line.read(&mut []), b"");
        assert_eq!(line.problem(), None);

        port.unplug().unwrap();
        let mut buffer = [0; 256];
        let pulled_at = clock.now();
        while clock.now() < Micros(pulled_at.0 + 700_000) {
            assert_eq!(line.read(&mut buffer), b"");
        }
        assert!(line.problem().is_some());
        assert!(matches!(lidar.state(clock.now()), LinkState::Silent { .. }));

        port.plug_in().unwrap();
        while line.problem().is_some() {
            line.read(&mut buffer);
            assert!(clock.now() < Micros(pulled_at.0 + 5_000_000), "{:?}", line.problem());
        }
        let after = exchange(&mut port, &mut line, &mut lidar, &clock);
        assert_eq!(after, before);
        assert_eq!(lidar.state(clock.now()), LinkState::Working);
    }
}

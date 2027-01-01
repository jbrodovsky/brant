//! The driver of OptiTrack's motion capture against the simulated one.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::net::{Ipv4Addr, SocketAddrV4, UdpSocket};
use std::thread;
use std::time::Duration;

use brant::devices::{OptiTrack as Device, OptiTrackConfig, Truth, UpAxis};
use brant_drivers::opti_track::{Config, Connection, Hall, NoPose, OptiTrack, Pose, Report, Up};
use brant_drivers::{Clock, LinkState};
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::{meter, millimeter};
use strapdown::{
    Geodetic, LatitudeLongitude, Ltp, Micros, RollPitchHeading, Rot, SensorSample, SourceId, TangentPlane, Vec3,
};
use strapdown_physics::Seed;

const LATENCY: Micros = Micros(9_000);
const INTERVAL: u64 = 10_000;
const VEHICLE: i32 = 7;

fn origin() -> Geodetic {
    let place = LatitudeLongitude {
        latitude: Angle::new::<degree>(-33.0),
        longitude: Angle::new::<degree>(151.0),
    };
    Geodetic::new(place, Length::new::<meter>(40.0)).unwrap()
}

/// A vehicle that rolls, pitches, turns round and round and goes everywhere in a hall.
fn truth(time: Micros) -> Truth {
    let seconds = time.as_seconds();
    let place = Vec3::north_east_down::<meter>(5.0 * seconds.sin(), 4.0 * (0.7 * seconds).cos(), -2.0 - seconds.cos());
    let angles = RollPitchHeading {
        roll: Angle::new::<degree>(30.0 * (1.3 * seconds).sin()),
        pitch: Angle::new::<degree>(40.0 * (0.9 * seconds).sin()),
        heading: Angle::new::<degree>(60.0 * seconds),
    };
    Truth {
        place,
        attitude: Rot::from_roll_pitch_heading(angles),
    }
}

/// How the device is set, without noise.
fn settings(up: UpAxis, x_axis: f64, version: (u8, u8)) -> OptiTrackConfig {
    OptiTrackConfig {
        rigid_body: VEHICLE,
        up,
        x_axis: Angle::new::<degree>(x_axis),
        version,
        group: None,
        latency: LATENCY,
        noise: Length::default(),
        turn_noise: Angle::default(),
    }
}

/// What the driver knows of it.
fn config(settings: &OptiTrackConfig) -> Config {
    let up = match settings.up {
        UpAxis::Y => Up::Y,
        UpAxis::Z => Up::Z,
    };
    Config {
        rigid_body: VEHICLE,
        source: SourceId(3),
        hall: Hall::new(origin(), settings.x_axis, up),
        lever_arm: Vec3::zeros(),
        position_sigma: Length::new::<millimeter>(2.0),
        heading_sigma: Angle::new::<degree>(0.5),
    }
}

/// The device, the driver and a network that takes `late` from one to the other.
struct Bench {
    device: Device,
    driver: OptiTrack,
    late: fn(u64) -> u64,
}

impl Bench {
    fn new(settings: OptiTrackConfig) -> Self {
        Self {
            device: Device::new(settings, Seed::single(1)),
            driver: OptiTrack::new(config(&settings)),
            late: |_| 0,
        }
    }

    /// One frame each 10 ms, and what the driver says of it.
    fn run(&mut self, from: u64, to: u64, see: impl Fn(Micros) -> Option<Truth>) -> Vec<Report> {
        let mut reports = Vec::new();
        for number in from..to {
            let now = Micros(number.saturating_mul(INTERVAL));
            if let Some(request) = self.driver.to_send(now)
                && let Some(answer) = self.device.receive(&request, now)
            {
                assert_eq!(self.driver.receive(&answer, now), None);
            }
            if let Some(sent) = self.device.see(now, see(now).as_ref()) {
                let arrived_at = Micros(sent.at.0.saturating_add((self.late)(number)));
                reports.extend(self.driver.receive(&sent.bytes, arrived_at));
            }
        }
        reports
    }
}

/// How far a pose is off, in metres and in degrees.
fn errors(pose: &Pose, truth: &Truth) -> (f64, f64) {
    let place = (pose.place - truth.place).norm().get::<meter>();
    (place, pose.attitude.raw().angle_to(truth.attitude.raw()).to_degrees())
}

fn assert_right(report: &Report) {
    let truth = truth(report.measured_at);
    let pose = report.pose.unwrap();
    let (place, turn) = errors(&pose, &truth);
    // A single-precision number has 7 digits.
    assert!(place < 2e-5 && turn < 1e-3, "{place} m and {turn} degrees off");
    let on_earth = TangentPlane::new(origin()).to_local(&pose.position.position);
    assert!((on_earth - truth.place).norm().get::<meter>() < 2e-5);
    let heading: Rot<_, Ltp> = truth.attitude;
    let expected = heading.roll_pitch_heading().heading.get::<degree>();
    let off = pose.heading.unwrap().heading.get::<degree>() - expected;
    assert!((off - 360.0 * (off / 360.0).round()).abs() < 1e-3, "{off} degrees off");
}

#[test]
fn poses_come_back_as_they_were_whichever_way_the_axes_lie() {
    for version in [(3, 0), (3, 1), (4, 0), (4, 1)] {
        for up in [UpAxis::Y, UpAxis::Z] {
            for x_axis in [0.0, 90.0, 217.0] {
                let mut bench = Bench::new(settings(up, x_axis, version));
                let reports = bench.run(1, 1_000, |now| Some(truth(now)));
                assert_eq!(reports.len(), 999, "{version:?} {up:?} {x_axis}");
                for (number, report) in (1..).zip(&reports) {
                    assert_eq!(report.measured_at, Micros(number * INTERVAL));
                    assert_eq!(report.arrived_at, Micros(number * INTERVAL + LATENCY.0));
                    assert_right(report);
                }
                assert_eq!(bench.driver.broken_datagrams(), 0);
            }
        }
    }
}

#[test]
fn an_estimator_gets_a_position_and_a_heading() {
    let mut bench = Bench::new(settings(UpAxis::Y, 0.0, (4, 1)));
    let reports = bench.run(1, 3, |now| Some(truth(now)));
    let events: Vec<_> = reports[1].events().collect();
    assert!(events.iter().all(|event| event.measured_at == Micros(20_000)));
    assert!(events.iter().all(|event| event.available_at == Micros(29_000)));
    assert!(matches!(
        events[..],
        [first, second] if matches!((first.sample, second.sample), (SensorSample::Position(_), SensorSample::Heading(_)))
    ));
}

#[test]
fn a_network_that_is_late_now_and_then_does_not_change_the_times() {
    let mut bench = Bench::new(settings(UpAxis::Y, 30.0, (4, 1)));
    // Up to 7 ms, and none once in eight times.
    bench.late = |number| (number % 8) * 1_000;
    let reports = bench.run(1, 2_000, |now| Some(truth(now)));
    for (number, report) in (1..).zip(&reports).skip(8) {
        assert!(
            report.measured_at.0.abs_diff(number * INTERVAL) <= 1,
            "{number}: {:?}",
            report.measured_at
        );
    }
}

/// UDP keeps no order, and can deliver a datagram twice.
#[test]
fn a_frame_that_was_overtaken_or_comes_twice_is_left_out() {
    let mut bench = Bench::new(settings(UpAxis::Y, 0.0, (4, 1)));
    bench.run(1, 100, |now| Some(truth(now)));
    let mut frames: Vec<_> = (100..200)
        .map(|number| {
            let now = Micros(number * INTERVAL);
            // Motive sends only to those that keep asking.
            if let Some(request) = bench.driver.to_send(now) {
                let _answer = bench.device.receive(&request, now);
            }
            (number, bench.device.see(now, Some(&truth(now))).unwrap())
        })
        .collect();
    for ten in frames.as_chunks_mut::<10>().0 {
        ten.swap(4, 5);
    }
    let mut numbers = Vec::new();
    let mut last = Micros(0);
    for (place, (number, sent)) in (100..).zip(&frames) {
        let arrived_at = Micros((place * INTERVAL).max(sent.at.0));
        for _ in 0..2 {
            if let Some(report) = bench.driver.receive(&sent.bytes, arrived_at) {
                assert!(
                    report.measured_at.0.abs_diff(number * INTERVAL) <= 1,
                    "{number}: {report:?}"
                );
                assert!(report.measured_at > last);
                last = report.measured_at;
                numbers.push(*number);
            }
        }
    }
    let expected: Vec<_> = (100..200).filter(|number| number % 10 != 4).collect();
    assert_eq!(numbers, expected);
}

#[test]
fn a_vehicle_that_is_not_seen_has_no_pose() {
    let mut bench = Bench::new(settings(UpAxis::Y, 0.0, (4, 1)));
    let hidden = |now: Micros| (now.0 < 500_000 || now.0 >= 700_000).then(|| truth(now));
    let reports = bench.run(1, 100, hidden);
    let not_seen = reports.iter().filter(|report| report.pose == Err(NoPose::NotSeen));
    assert_eq!(not_seen.clone().count(), 20);
    assert!(not_seen.clone().all(|report| report.events().count() == 0));
    assert_eq!(bench.driver.state(Micros(1_000_000)), LinkState::Working);

    let mut other = config(&settings(UpAxis::Y, 0.0, (4, 1)));
    other.rigid_body = 8;
    bench.driver = OptiTrack::new(other);
    let reports = bench.run(100, 110, |now| Some(truth(now)));
    assert!(reports.iter().all(|report| report.pose == Err(NoPose::NotSent)));
}

#[test]
fn it_goes_on_after_motive_was_started_anew() {
    let settings = settings(UpAxis::Y, 0.0, (4, 1));
    let mut bench = Bench::new(settings);
    assert_eq!(bench.run(1, 200, |now| Some(truth(now))).len(), 199);
    // It has forgotten who listens.
    bench.device = Device::new(settings, Seed::single(2));
    let reports = bench.run(200, 500, |now| Some(truth(now)));
    assert!(reports.len() > 240, "{}", reports.len());
    reports.iter().for_each(assert_right);
}

#[test]
fn a_newer_motive_is_asked_for_an_older_version() {
    let mut bench = Bench::new(settings(UpAxis::Y, 0.0, (4, 3)));
    let reports = bench.run(1, 300, |now| Some(truth(now)));
    assert!(reports.len() > 180, "{}", reports.len());
    reports.iter().for_each(assert_right);
    assert_eq!(bench.driver.too_new(), None);

    // One that sends to everybody doesn't change that for one of them.
    let to_all = OptiTrackConfig {
        group: Some([239, 255, 42, 99]),
        ..settings(UpAxis::Y, 0.0, (4, 3))
    };
    let mut bench = Bench::new(to_all);
    assert_eq!(bench.run(1, 300, |now| Some(truth(now))), []);
    assert_eq!(bench.driver.too_new(), Some((4, 3)));
}

/// Whatever comes over the network, the driver neither fails nor believes it.
#[test]
fn a_broken_datagram_gives_no_wrong_pose() {
    let mut bench = Bench::new(settings(UpAxis::Y, 0.0, (4, 1)));
    bench.run(1, 10, |now| Some(truth(now)));
    let now = Micros(10 * INTERVAL);
    let good = bench.device.see(now, Some(&truth(now))).unwrap();
    for length in 0..good.bytes.len() {
        assert_eq!(bench.driver.receive(&good.bytes[..length], good.at), None, "{length}");
    }
    assert!(bench.driver.receive(&good.bytes, good.at).is_some());
    assert!(bench.driver.broken_datagrams() > 0);
}

/// Over real sockets of this computer. The device sends to whoever asked.
#[test]
fn the_connection_finds_motive_and_finds_it_again() {
    let settings = settings(UpAxis::Z, 45.0, (4, 1));
    let this_computer = Ipv4Addr::LOCALHOST;
    let port = UdpSocket::bind((this_computer, 0)).unwrap();
    port.set_nonblocking(true).unwrap();
    let address = SocketAddrV4::new(this_computer, port.local_addr().unwrap().port());
    let mut connection = Connection::open_at(this_computer, address, config(&settings)).unwrap();
    let clock = Clock::start();
    let still = truth(Micros(0));
    for run in 0..2 {
        // The second time it has been started anew.
        let mut device = Device::new(settings, Seed::single(run));
        let (mut listener, mut seen) = (None, 0);
        let started_at = clock.now();
        while seen < 20 {
            assert!(
                clock.now().0 - started_at.0 < 10_000_000,
                "run {run}: only {seen} poses"
            );
            let mut buffer = [0; 1_000];
            while let Ok((length, from)) = port.recv_from(&mut buffer) {
                listener = Some(from);
                if let Some(answer) = device.receive(&buffer[..length], clock.now()) {
                    port.send_to(&answer, from).unwrap();
                }
            }
            if let Some(sent) = device.see(clock.now(), Some(&still))
                && let Some(listener) = listener
            {
                port.send_to(&sent.bytes, listener).unwrap();
            }
            while let Some(report) = connection.receive(clock.now()) {
                let (place, turn) = errors(&report.pose.unwrap(), &still);
                assert!(place < 2e-5 && turn < 1e-3, "{place} m and {turn} degrees off");
                seen += 1;
            }
            thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(connection.state(clock.now()), LinkState::Working);
        assert_eq!(connection.problem(), None);
        // Long enough to notice that it is gone.
        thread::sleep(Duration::from_millis(600));
    }
}

#[test]
fn a_hall_that_is_nowhere_on_the_earth_gives_places_from_its_origin() {
    let settings = settings(UpAxis::Y, 30.0, (4, 1));
    let mut bench = Bench::new(settings);
    let on_earth = config(&settings);
    bench.driver = OptiTrack::new(Config {
        hall: Hall::local(settings.x_axis, Up::Y),
        ..on_earth
    });
    let reports = bench.run(1, 100, |now| Some(truth(now)));
    assert_eq!(reports.len(), 99);
    for report in reports {
        let pose = report.pose.unwrap();
        assert_eq!(pose.position.position.si(), pose.place.si());
        let (place, turn) = errors(&pose, &truth(report.measured_at));
        assert!(place < 2e-5 && turn < 1e-3, "{place} m and {turn} degrees off");
    }
}

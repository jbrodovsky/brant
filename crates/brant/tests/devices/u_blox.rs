//! The driver of u-blox receivers against the simulated one.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use brant::devices::{BadLine, Faults, UBlox as Device};
use brant_drivers::LinkState;
use brant_drivers::u_blox::{Config, FixQuality, Port, Report, SetUp, UBlox};
use strapdown::uom::si::angle::degree;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::length::meter;
use strapdown::uom::si::velocity::meter_per_second;
use strapdown::{Covariance, FixVelocity, Geodetic, GnssFix, LatitudeLongitude, Micros, SensorSample, Vec3};
use strapdown_physics::Seed;

const BAUD_RATE: u32 = 38_400;
const LATENCY: Micros = Micros(40_000);
const INTERVAL: Micros = Micros(200_000);

/// A fix of a vehicle that has been flying north-west and down for this long.
fn fix(latitude: f64, longitude: f64, seconds: f64) -> GnssFix {
    let place = LatitudeLongitude {
        latitude: Angle::new::<degree>(latitude + 1e-4 * seconds),
        longitude: Angle::new::<degree>(longitude - 1e-4 * seconds),
    };
    let place = Geodetic::new(place, Length::new::<meter>(-20.0 - seconds)).unwrap();
    let velocity = Vec3::north_east_down::<meter_per_second>(11.1, -8.5, 1.0);
    GnssFix {
        position: place.to_ecef(),
        position_covariance: Covariance::from_standard_deviations::<meter>([1.5, 1.5, 3.0]),
        has_height: true,
        velocity: FixVelocity::Full {
            velocity: place.ned_to_ecef() * velocity,
            covariance: Covariance::from_standard_deviations::<meter_per_second>([0.1; 3]),
        },
    }
}

/// A receiver, its driver and the line between them.
struct Bench {
    device: Device,
    driver: UBlox,
    line: BadLine,
}

impl Bench {
    fn new(faults: Faults) -> Self {
        Self {
            device: Device::new(BAUD_RATE, LATENCY),
            driver: UBlox::new(Config {
                port: Port::Serial { baud_rate: BAUD_RATE },
                interval: INTERVAL,
                latency: LATENCY,
            }),
            line: BadLine::new(faults, Seed::single(1)),
        }
    }

    /// Measures once, 10 times a second, and gives the reports.
    fn run(&mut self, from: u64, to: u64, fix: impl Fn(f64) -> Option<GnssFix>) -> Vec<Report> {
        let mut reports = Vec::new();
        for now in (from..to).filter_map(|tick| tick.checked_mul(100_000)).map(Micros) {
            if self.driver.needs_set_up(now) {
                let mut command = Vec::new();
                self.driver.set_up(now, &mut command);
                for byte in self.device.receive(&command) {
                    assert_eq!(self.driver.receive(byte, now), None);
                }
            }
            if let Some(sent) = self.device.measure(now, fix(now.as_seconds()).as_ref()) {
                let came = self.line.pass(&sent);
                let reported = came.bytes.iter().filter_map(|byte| self.driver.receive(*byte, came.at));
                reports.extend(reported);
            }
        }
        reports
    }
}

/// How far the position, the height included, and the velocity are off.
fn errors(found: &GnssFix, truth: &GnssFix) -> (f64, f64) {
    let velocity = |fix: &GnssFix| match fix.velocity {
        FixVelocity::Full { velocity, .. } => *velocity.si(),
        _ => panic!("no velocity"),
    };
    let position = (found.position.si() - truth.position.si()).norm();
    (position, (velocity(found) - velocity(truth)).norm())
}

#[test]
fn fixes_come_back_as_they_were_sent() {
    // In each quarter of the Earth.
    for (latitude, longitude) in [(40.0, -75.0), (-33.0, 151.0), (52.0, 13.0), (-34.0, -58.0)] {
        let mut bench = Bench::new(Faults::default());
        let reports = bench.run(0, 100, |seconds| Some(fix(latitude, longitude, seconds)));
        assert_eq!(bench.driver.set_up_state(), SetUp::Accepted);
        assert!(reports.len() > 45);
        for report in reports {
            assert_eq!((report.quality, report.satellites), (FixQuality::Standard, 14));
            // The receiver counts milliseconds.
            let sent_at = report.measured_at.0 as f64 / 1e5;
            assert!(
                (sent_at - sent_at.round()).abs() < 0.006,
                "measured at {:?}",
                report.measured_at
            );
            let truth = fix(latitude, longitude, sent_at.round() / 10.0);
            let found = report.fix.unwrap();
            let (position, velocity) = errors(&found, &truth);
            // A ten-millionth of a degree is a centimetre.
            assert!(position < 0.01 && velocity < 0.001, "{position} m, {velocity} m/s");
            let deviations = found.position_covariance.standard_deviations::<meter>();
            assert!(
                deviations
                    .iter()
                    .zip([1.5, 1.5, 3.0])
                    .all(|(found, sent)| (found - sent).abs() < 0.001)
            );
            let event = report.event().unwrap();
            assert!(matches!(event.sample, SensorSample::Gnss(_)));
            // 40 ms to calculate, and 100 bytes at 38400 bits per second.
            let took = event.available_at.since(event.measured_at).unwrap();
            assert!((65_500..=66_100).contains(&took.0), "{took:?}");
        }
    }
}

#[test]
fn a_fix_from_few_satellites_has_no_height() {
    let mut bench = Bench::new(Faults::default());
    let flat = |seconds| GnssFix {
        has_height: seconds < 5.0,
        ..fix(40.0, -75.0, seconds)
    };
    let reports = bench.run(0, 100, |seconds| Some(flat(seconds)));
    assert!(reports.len() > 45);
    for report in reports {
        let has_height = report.measured_at < Micros(4_950_000);
        assert_eq!(report.quality, FixQuality::Standard);
        assert_eq!(report.fix.unwrap().has_height, has_height);
        assert!(report.event().is_some());
    }
}

#[test]
fn a_lost_sky_is_not_a_lost_receiver() {
    let mut bench = Bench::new(Faults::default());
    let reports = bench.run(0, 200, |seconds| (seconds < 10.0).then(|| fix(40.0, -75.0, seconds)));
    let (with, without): (Vec<&Report>, Vec<&Report>) = reports
        .iter()
        .partition(|report| report.measured_at < Micros(9_950_000));
    assert!(with.len() > 40 && with.iter().all(|report| report.fix.is_some()));
    assert_eq!(without.len(), 50);
    assert!(
        without
            .iter()
            .all(|report| report.quality == FixQuality::None && report.event().is_none())
    );
    assert_eq!(bench.driver.state(Micros(20_000_000)), LinkState::Working);
}

#[test]
fn a_receiver_that_lost_its_power_is_set_up_again() {
    let mut bench = Bench::new(Faults::default());
    assert!(bench.run(0, 100, |seconds| Some(fix(40.0, -75.0, seconds))).len() > 40);
    bench.device.restart();
    let after = bench.run(100, 200, |seconds| Some(fix(40.0, -75.0, seconds)));
    // It takes a second until the driver sees that only NMEA comes.
    assert!(after.first().unwrap().measured_at < Micros(12_500_000));
    assert!(after.len() > 35);
}

#[test]
fn a_receiver_that_sends_other_messages_is_set_up_again() {
    let mut bench = Bench::new(Faults::default());
    assert!(bench.run(0, 100, |seconds| Some(fix(40.0, -75.0, seconds))).len() > 40);
    // UBX-NAV-EOE, which ends the messages of one moment. A receiver can be set to send that and nothing else.
    let other = [0xB5, 0x62, 0x01, 0x61, 0x04, 0x00, 0, 0, 0, 0, 0x66, 0xC7];
    for time in (10_200_000..13_000_000).step_by(200_000) {
        for byte in other {
            assert_eq!(bench.driver.receive(byte, Micros(time)), None);
        }
    }
    assert_eq!(bench.driver.broken_messages(), 0);
    let now = Micros(12_800_000);
    assert!(matches!(bench.driver.state(now), LinkState::Garbled { .. }));
    assert!(bench.driver.needs_set_up(now));
}

#[test]
fn a_bad_line_costs_fixes_and_changes_none() {
    let faults = Faults {
        flipped: 1e-3,
        lost: 1e-3,
        longest_delay: Micros(16_000),
    };
    let mut bench = Bench::new(faults);
    let reports = bench.run(0, 10_000, |seconds| Some(fix(40.0, -75.0, seconds)));
    // One in five is hit, and now and then the next one, too.
    assert!((3_000..4_500).contains(&reports.len()), "{} fixes", reports.len());
    assert!(bench.driver.broken_messages() > 500);
    for report in &reports[50..] {
        let ticks = report.measured_at.0 as f64 / 1e5;
        // The time is right to 10 ms, although the bytes are held back for up to 16.
        assert!(
            (ticks - ticks.round()).abs() < 0.1,
            "measured at {:?}",
            report.measured_at
        );
        let (position, velocity) = errors(&report.fix.unwrap(), &fix(40.0, -75.0, ticks.round() / 10.0));
        assert!(position < 0.01 && velocity < 0.001, "{position} m, {velocity} m/s");
    }
}

#[test]
fn an_old_receiver_refuses() {
    let mut bench = Bench::new(Faults::default());
    bench.driver.set_up(Micros(0), &mut Vec::new());
    for byte in [0xB5, 0x62, 0x05, 0x00, 0x02, 0x00, 0x06, 0x8A, 0x97, 0xBC] {
        bench.driver.receive(byte, Micros(30_000));
    }
    assert_eq!(bench.driver.set_up_state(), SetUp::Refused);
}

#[test]
fn nonsense_is_reported() {
    let mut bench = Bench::new(Faults::default());
    for step in 0_u32..300_000 {
        let [.., byte] = step.wrapping_mul(2_654_435_761).to_le_bytes();
        // Often enough the beginning of a message.
        let byte = match step % 11 {
            0 => 0xB5,
            1 => 0x62,
            _ => byte,
        };
        assert_eq!(bench.driver.receive(byte, Micros(u64::from(step) * 260)), None);
    }
    assert!(matches!(
        bench.driver.state(Micros(78_000_000)),
        LinkState::Garbled { .. }
    ));
}

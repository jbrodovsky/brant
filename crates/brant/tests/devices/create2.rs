//! The driver of the Create 2 against the simulated one.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use brant::devices::{BadLine, Create2 as Device, Faults};
use brant_drivers::LinkState;
use brant_drivers::create2::{BaseReport, Bump, COMMAND_PATIENCE, Create2, TICKS_PER_TURN, wheel_radius};
use strapdown::uom::si::angular_velocity::radian_per_second;
use strapdown::uom::si::f64::{AngularVelocity, Length, Velocity};
use strapdown::uom::si::length::millimeter;
use strapdown::uom::si::velocity::{meter_per_second, millimeter_per_second};
use strapdown::{DifferentialDrive, Micros, WheelRates, WheelTicks};
use strapdown_physics::Seed;

/// How often the program that uses the driver looks at the line.
const TICK: u64 = 5_000;

fn wheels() -> DifferentialDrive {
    DifferentialDrive::new(wheel_radius(), Length::new::<millimeter>(235.0)).unwrap()
}

/// A driver and a base at the two ends of a line.
struct Pair {
    driver: Create2,
    device: Device,
    line: BadLine,
    now: Micros,
    is_plugged_in: bool,
    /// Messages that the line holds back.
    coming: Vec<brant::devices::Sent>,
    reports: Vec<BaseReport>,
    /// How far each wheel truly went, in millimetres.
    way: [f64; 2],
    /// How long the wheels take to reach a new speed, in seconds. Zero is at once.
    lag: f64,
    /// How fast they turn now, in millimetres per second.
    turning: [f64; 2],
}

impl Pair {
    fn new(faults: Faults) -> Self {
        Self {
            driver: Create2::new(wheels()),
            device: Device::new(),
            line: BadLine::new(faults, Seed::single(1)),
            now: Micros(1_000_000),
            is_plugged_in: true,
            coming: Vec::new(),
            reports: Vec::new(),
            way: [0.0; 2],
            lag: 0.0,
            turning: [0.0; 2],
        }
    }

    /// Goes on for `seconds`, and asks for this speed all the time if there is one.
    fn run(&mut self, seconds: f64, speed: Option<(f64, f64)>) {
        let until = self.now.0.saturating_add(Micros::from_seconds(seconds).unwrap().0);
        while self.now.0 < until {
            self.now.0 = self.now.0.saturating_add(TICK);
            let mut requests = Vec::new();
            self.driver.keep_up(self.now, &mut requests);
            if let Some((forward, turn_rate)) = speed {
                let forward = Velocity::new::<meter_per_second>(forward);
                let turn_rate = AngularVelocity::new::<radian_per_second>(turn_rate);
                self.driver.drive(forward, turn_rate, self.now, &mut requests);
            }
            self.exchange(&requests);
        }
    }

    fn exchange(&mut self, requests: &[u8]) {
        if self.is_plugged_in {
            self.device.receive(requests);
        }
        let step = TICK as f64 / 1e6;
        let nearer = if self.lag > 0.0 { step / self.lag } else { 1.0 };
        let wanted = self.speeds();
        for ((way, turning), wanted) in self.way.iter_mut().zip(&mut self.turning).zip(wanted) {
            *turning += (wanted - *turning) * nearer;
            *way += *turning * step;
        }
        let [left, right] = self
            .turning
            .map(|speed| AngularVelocity::new::<radian_per_second>(speed / 36.0));
        let rates = WheelRates { left, right };
        let sent = self.device.advance(self.now, rates);
        if self.is_plugged_in {
            self.coming.extend(sent.iter().map(|sent| self.line.pass(sent)));
        }
        while self.coming.first().is_some_and(|sent| sent.at <= self.now) {
            let sent = self.coming.remove(0);
            let reports = sent
                .bytes
                .iter()
                .filter_map(|byte| self.driver.receive(*byte, self.now));
            self.reports.extend(reports);
        }
    }

    fn last(&self) -> BaseReport {
        *self.reports.last().unwrap()
    }

    /// How fast the wheels want to go now, the left one first, in millimetres per second.
    fn speeds(&self) -> [f64; 2] {
        let rates = self.device.wheel_rates();
        [rates.left, rates.right].map(|rate| (rate.get::<radian_per_second>() * 36.0).round())
    }
}

/// How far a wheel went by the counts, in millimetres.
fn by_counts(ticks: i32) -> f64 {
    f64::from(ticks) / f64::from(TICKS_PER_TURN) * std::f64::consts::TAU * wheel_radius().get::<millimeter>()
}

fn assert_right_way(pair: &Pair, ticks: WheelTicks, tolerance: f64) {
    for (way, ticks) in pair.way.iter().zip([ticks.left, ticks.right]) {
        assert!(
            (by_counts(ticks) - way).abs() < tolerance,
            "{} and {way}",
            by_counts(ticks)
        );
    }
}

#[test]
fn it_drives_a_curve_and_counts_it() {
    let mut pair = Pair::new(Faults::default());
    pair.run(0.5, None);
    assert!(pair.driver.is_ready());
    pair.run(100.0, Some((0.3, 0.5)));
    // To the right, so the left wheel is the faster one: 300 + 0.5 * 117.5 mm/s.
    assert_eq!(pair.speeds(), [359.0, 241.0]);
    // Over 14.5 m, so the counters of the base went over their end.
    assert!(pair.way[0] > 30_000.0);
    // Less than what it drives between two messages.
    assert_right_way(&pair, pair.last().ticks, 12.0);
    assert_eq!(pair.driver.broken_messages(), 0);
    assert!(pair.reports.iter().skip(1).all(|report| !report.is_new_count));
}

#[test]
fn it_goes_back_and_turns_on_the_spot() {
    let mut pair = Pair::new(Faults::default());
    pair.run(0.5, None);
    pair.run(5.0, Some((-0.2, 0.0)));
    pair.run(5.0, Some((0.0, -1.0)));
    assert!(pair.way[0] < -1_500.0 && pair.way[1] < -400.0);
    assert_right_way(&pair, pair.last().ticks, 8.0);
}

/// The encoders count the way that was asked for, so without a remedy it would be over a metre off after this drive.
#[test]
fn a_wheel_that_rolls_on_is_counted_the_right_way() {
    let mut pair = Pair::new(Faults::default());
    pair.lag = 0.1;
    pair.run(0.5, None);
    for _ in 0..20 {
        pair.run(1.0, Some((0.2, 0.0)));
        pair.run(1.0, Some((-0.2, 0.0)));
        pair.run(1.0, Some((0.0, 1.0)));
        pair.run(1.0, Some((0.0, 0.0)));
    }
    pair.run(1.0, Some((0.0, 0.0)));
    // Some 3 mm for each of the 40 times that a wheel was told to turn the other way.
    assert_right_way(&pair, pair.last().ticks, 130.0);
}

#[test]
fn a_speed_that_is_too_high_keeps_its_curve() {
    let mut pair = Pair::new(Faults::default());
    pair.run(0.5, None);
    pair.run(0.1, Some((1.0, 1.0)));
    let [left, right] = pair.speeds();
    assert_eq!(left, 500.0);
    // The two wheels at 1117.5 and 882.5 mm/s.
    assert!((right / left - 882.5 / 1117.5).abs() < 2e-3);
    pair.run(0.1, Some((f64::NAN, 0.0)));
    assert_eq!(pair.speeds(), [0.0, 0.0]);
}

#[test]
fn it_stops_when_nobody_asks_for_a_speed_any_more() {
    let mut pair = Pair::new(Faults::default());
    pair.run(0.5, None);
    pair.run(1.0, Some((0.3, 0.0)));
    pair.run(COMMAND_PATIENCE.as_seconds() - 0.02, None);
    assert_eq!(pair.speeds(), [300.0, 300.0]);
    pair.run(0.04, None);
    assert_eq!(pair.speeds(), [0.0, 0.0]);
    pair.run(0.02, Some((0.3, 0.0)));
    assert_eq!(pair.speeds(), [300.0, 300.0]);
}

#[test]
fn a_bad_line_gives_no_wrong_counts() {
    let mut pair = Pair::new(Faults {
        flipped: 3e-3,
        lost: 3e-3,
        longest_delay: Micros(16_000),
    });
    pair.run(0.5, None);
    pair.run(60.0, Some((0.3, 0.2)));
    assert!(pair.driver.broken_messages() > 50);
    // Of 4,000 messages, nearly one in ten is broken.
    assert!(pair.reports.len() > 3_400, "{}", pair.reports.len());
    let pairs = pair.reports.iter().zip(pair.reports.iter().skip(1));
    let mut without_a_time = 0;
    for (before, after) in pairs {
        let step = after.ticks.left - before.ticks.left;
        assert!((0..100).contains(&step), "{step}");
        assert!(after.measured_at >= before.measured_at);
        without_a_time += usize::from(after.measured_at == before.measured_at);
    }
    // The line holds messages back for longer than the time between two. Those that come at once can have the time of the one
    // before, which is less than 2 % of them.
    assert!(without_a_time * 40 < pair.reports.len(), "{without_a_time}");
    // 30 ms more than on a good line.
    assert_right_way(&pair, pair.last().ticks, 25.0);
}

#[test]
fn the_time_is_that_of_the_counts() {
    let mut pair = Pair::new(Faults {
        longest_delay: Micros(10_000),
        ..Faults::default()
    });
    pair.run(0.5, None);
    pair.run(10.0, Some((0.4, 0.0)));
    let last = pair.last();
    let earlier = pair.reports[pair.reports.len() - 401];
    let passed = last.measured_at.since(earlier.measured_at).unwrap();
    // 400 messages of 15 ms.
    assert!(passed.0.abs_diff(6_000_000) < 1_500, "{passed:?}");
}

#[test]
fn it_says_what_the_bumpers_feel() {
    let mut pair = Pair::new(Faults::default());
    pair.run(0.5, None);
    pair.device.bump(true, false);
    pair.run(0.1, Some((0.1, 0.0)));
    assert_eq!(pair.last().bump, Some(Bump::Left));
    assert!(!pair.last().is_lifted);
    // It is for the program to back away.
    assert_eq!(pair.speeds(), [100.0, 100.0]);
}

#[test]
fn a_base_that_stopped_itself_waits_until_it_may_drive_again() {
    let mut pair = Pair::new(Faults::default());
    pair.run(0.5, None);
    pair.run(1.0, Some((0.2, 0.0)));
    pair.device.lift(true);
    pair.run(3.0, Some((0.2, 0.0)));
    assert!(pair.last().is_lifted && pair.last().has_stopped_itself);
    assert!(!pair.driver.is_ready());
    pair.device.lift(false);
    pair.run(3.0, Some((0.2, 0.0)));
    assert_eq!(pair.speeds(), [0.0, 0.0]);

    let mut requests = Vec::new();
    pair.driver.resume(pair.now, &mut requests);
    pair.exchange(&requests);
    pair.run(0.2, None);
    assert_eq!(pair.speeds(), [0.0, 0.0]);
    pair.run(0.2, Some((0.2, 0.0)));
    assert_eq!(pair.speeds(), [200.0, 200.0]);
    assert!(!pair.last().has_stopped_itself);
}

#[test]
fn resuming_in_the_air_changes_nothing() {
    let mut pair = Pair::new(Faults::default());
    pair.run(0.5, None);
    pair.device.lift(true);
    pair.run(0.1, None);
    let mut requests = Vec::new();
    pair.driver.resume(pair.now, &mut requests);
    pair.exchange(&requests);
    pair.run(1.5, Some((0.2, 0.0)));
    assert!(pair.last().has_stopped_itself);
    pair.device.lift(false);
    pair.run(3.0, Some((0.2, 0.0)));
    assert_eq!(pair.speeds(), [0.0, 0.0]);
}

#[test]
fn a_base_that_lost_its_power_is_started_again() {
    let mut pair = Pair::new(Faults::default());
    pair.run(0.5, None);
    pair.run(2.0, Some((0.2, 0.0)));
    let before = pair.reports.len();
    pair.device.restart();
    pair.run(2.0, Some((0.2, 0.0)));
    assert!(pair.driver.is_ready());
    assert_eq!(pair.speeds(), [200.0, 200.0]);
    assert!(pair.reports[before].is_new_count);
    assert!(!pair.last().is_new_count);
}

/// The base itself doesn't notice, as the module says. It stands still as soon as the driver reaches it again.
#[test]
fn a_pulled_cable_is_noticed_and_the_base_stops_when_it_is_back() {
    let mut pair = Pair::new(Faults::default());
    pair.run(0.5, None);
    pair.run(1.0, Some((0.2, 0.0)));
    pair.is_plugged_in = false;
    pair.run(3.0, None);
    assert!(matches!(pair.driver.state(pair.now), LinkState::Silent { .. }));
    assert_eq!(pair.speeds(), [200.0, 200.0]);
    pair.is_plugged_in = true;
    pair.run(0.1, None);
    assert_eq!(pair.speeds(), [0.0, 0.0]);
    assert!(pair.driver.is_ready());
    let speed = Velocity::new::<millimeter_per_second>(100.0);
    let mut requests = Vec::new();
    pair.driver
        .drive(speed, AngularVelocity::default(), pair.now, &mut requests);
    assert_eq!(requests, [145, 0, 100, 0, 100]);
}

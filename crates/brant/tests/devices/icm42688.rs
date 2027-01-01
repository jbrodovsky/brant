//! The driver of the ICM-42688-P reads what the simulated one measures.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use std::cell::RefCell;
use std::rc::Rc;

use brant::devices::{Icm42688, ImuBus, ImuMotion};
use brant_drivers::LinkState;
use brant_drivers::icm42688::{Direction, Error, SampleRate, mounting};
use embedded_hal::delay::DelayNs;
use strapdown::nalgebra::Vector3;
use strapdown::{Micros, SensorEvent, SensorSample};

type Driver = brant_drivers::icm42688::Icm42688<ImuBus>;

/// A chip with its print on top and its x-axis to the front, and its driver.
struct Bench {
    chip: Rc<RefCell<Icm42688>>,
    driver: Driver,
}

/// Turns to and fro around all axes, and shakes.
fn shaking(seconds: f64) -> ImuMotion {
    let wave = |hertz: f64| (std::f64::consts::TAU * hertz * seconds).sin();
    ImuMotion {
        turn_rate: Vector3::new(2.0 * wave(3.0), -wave(5.0), 0.5 + wave(2.0)),
        specific_force: Vector3::new(3.0 * wave(4.0), 2.0 * wave(7.0), 9.8 + wave(6.0)),
    }
}

/// The integral of the turn rate of [`shaking`] from the beginning, in forward, right and down.
fn shaken_angle(seconds: f64) -> Vector3<f64> {
    let wave = |hertz: f64| {
        let turns = std::f64::consts::TAU * hertz;
        (1.0 - (turns * seconds).cos()) / turns
    };
    Vector3::new(2.0 * wave(3.0), wave(5.0), -0.5 * seconds - wave(2.0))
}

impl Bench {
    fn new(clock_error: f64, rate: SampleRate) -> Self {
        let chip = Rc::new(RefCell::new(Icm42688::new(clock_error)));
        let mut bus = ImuBus::new(Rc::clone(&chip));
        chip.borrow_mut().run(Micros(100_000), shaking);
        let axes = mounting(Direction::Forward, Direction::Left).unwrap();
        let mut driver = Driver::new(bus.clone(), axes, rate);
        driver.set_up(&mut bus).unwrap();
        Self { chip, driver }
    }

    fn now(&self) -> Micros {
        self.chip.borrow().now()
    }

    /// Lets some time go by, and reads.
    fn read_after(&mut self, microseconds: u64) -> Vec<SensorEvent> {
        let until = Micros(self.now().0.saturating_add(microseconds));
        self.chip.borrow_mut().run(until, shaking);
        self.driver.read(until).unwrap().events().collect()
    }

    /// Reads `times` times, every 4 ms and up to 2 ms late.
    fn read_often(&mut self, times: u64) -> Vec<SensorEvent> {
        (0..times)
            .flat_map(|time| self.read_after((time.wrapping_mul(7_919) % 2_000).saturating_add(4_000)))
            .collect()
    }
}

/// All angles together, and when they began and ended.
fn sum(events: &[SensorEvent]) -> (Vector3<f64>, f64, f64) {
    let mut angle = Vector3::zeros();
    let mut end = None;
    let mut start = 0.0;
    for event in events {
        let SensorSample::Imu(increment) = event.sample else {
            panic!("{event:?}");
        };
        let begin = Micros(event.measured_at.0.saturating_sub(increment.interval.0));
        assert_eq!(*end.get_or_insert(begin), begin, "each begins where the last one ended");
        if angle == Vector3::zeros() {
            start = begin.as_seconds();
        }
        end = Some(event.measured_at);
        angle += increment.angle.si();
    }
    (angle, start, end.unwrap().as_seconds())
}

#[test]
fn angles_are_right_although_the_clock_of_the_chip_is_wrong() {
    let rates = [
        SampleRate::Hz500,
        SampleRate::Hz1000,
        SampleRate::Hz2000,
        SampleRate::Hz4000,
    ];
    for (rate, clock_error) in rates.into_iter().zip([-0.02, 0.01, 0.0, 0.02]) {
        let mut bench = Bench::new(clock_error, rate);
        let events = bench.read_often(12_000);
        let (angle, start, end) = sum(&events);
        assert!(end - start > 59.0);
        let off = (angle - (shaken_angle(end) - shaken_angle(start))).norm();
        assert!(off < 0.01, "{off} rad off after {end} s with {rate:?}");
        assert_eq!(bench.chip.borrow().mistakes(), [""; 0]);
        assert_eq!(bench.driver.state(bench.now()), LinkState::Working);
    }
}

#[test]
fn a_chip_at_rest_feels_the_ground_push_it_up() {
    let mut bench = Bench::new(0.0, SampleRate::Hz1000);
    let until = Micros(bench.now().0 + 10_000);
    let at_rest = ImuMotion {
        specific_force: Vector3::new(0.0, 0.0, 9.806_65),
        ..ImuMotion::default()
    };
    bench.chip.borrow_mut().run(until, |_| at_rest);
    for event in bench.driver.read(until).unwrap().events() {
        let SensorSample::Imu(increment) = event.sample else {
            panic!("{event:?}");
        };
        let force = increment.velocity.si() / increment.interval.as_seconds();
        assert!((force - Vector3::new(0.0, 0.0, -9.806_65)).norm() < 1e-9, "{force}");
    }
}

#[test]
fn an_autopilot_that_was_late_loses_nothing_until_the_memory_is_full() {
    let mut bench = Bench::new(0.01, SampleRate::Hz1000);
    let mut events = bench.read_often(500);
    events.extend(bench.read_after(120_000));
    events.extend(bench.read_often(10));
    sum(&events);
    let late = bench.read_after(300_000);
    let SensorSample::ImuGap { until } = late[0].sample else {
        panic!("{:?}", late[0]);
    };
    assert_eq!(Some(late[0].measured_at), events.last().map(|event| event.measured_at));
    let missing = until.since(late[0].measured_at).unwrap();
    assert!((172_000..175_000).contains(&missing.0), "{missing:?}");
    let (angle, start, end) = sum(&late[1..]);
    assert!((angle - (shaken_angle(end) - shaken_angle(start))).norm() < 0.01);
}

#[test]
fn a_chip_that_lost_its_power_is_silent_until_it_is_set_up_again() {
    let mut bench = Bench::new(0.0, SampleRate::Hz1000);
    let before = bench.read_often(10);
    bench.chip.borrow_mut().restart();
    assert_eq!(bench.read_often(10), []);
    assert!(matches!(bench.driver.state(bench.now()), LinkState::Silent { .. }));
    let mut bus = ImuBus::new(Rc::clone(&bench.chip));
    bench.driver.set_up(&mut bus).unwrap();
    let after = bench.read_often(10);
    assert_eq!(after[0].measured_at, before.last().unwrap().measured_at);
    assert!(matches!(after[0].sample, SensorSample::ImuGap { .. }));
    sum(&after[1..]);
    assert_eq!(bench.driver.state(bench.now()), LinkState::Working);
}

/// Looks at the state before each read, and sets the chip up again if it is silent. Returns how often it did.
/// It reads right after that, when the chip has nothing yet, and then waits for 4 ms.
fn watch(bench: &mut Bench, times: usize) -> usize {
    let mut bus = ImuBus::new(Rc::clone(&bench.chip));
    let was_silent = |_: &usize| {
        let is_silent = matches!(bench.driver.state(bench.now()), LinkState::Silent { .. });
        if is_silent {
            bench.driver.set_up(&mut bus).unwrap();
        }
        bench.read_after(0);
        bus.delay_ms(4);
        is_silent
    };
    (0..times).filter(was_silent).count()
}

#[test]
fn one_set_up_is_enough_if_the_state_is_asked_before_the_read() {
    let mut bench = Bench::new(0.0, SampleRate::Hz1000);
    bench.read_often(10);
    bench.chip.borrow_mut().restart();
    assert_eq!(watch(&mut bench, 100), 1);
    assert_eq!(bench.driver.state(bench.now()), LinkState::Working);
}

#[test]
fn a_chip_that_goes_silent_right_after_its_set_up_is_noticed() {
    let mut bench = Bench::new(0.0, SampleRate::Hz1000);
    bench.chip.borrow_mut().restart();
    assert_eq!(bench.driver.state(bench.now()), LinkState::Waiting);
    assert_eq!(watch(&mut bench, 100), 1);
    assert_eq!(bench.driver.state(bench.now()), LinkState::Working);
}

#[test]
fn a_broken_line_gives_no_numbers() {
    let mut bench = Bench::new(0.0, SampleRate::Hz1000);
    bench.read_often(10);
    bench.chip.borrow_mut().connect(false);
    assert_eq!(bench.read_often(20), []);
    assert!(matches!(bench.driver.state(bench.now()), LinkState::Garbled { .. }));
    let mut bus = ImuBus::new(Rc::clone(&bench.chip));
    assert_eq!(bench.driver.set_up(&mut bus), Err(Error::WrongChip { found: 0xFF }));
}

#[test]
fn a_turn_that_is_too_fast_is_reported() {
    let mut bench = Bench::new(0.0, SampleRate::Hz1000);
    for (degrees_per_second, is_clipped) in [(1_990.0_f64, false), (2_100.0, true)] {
        let until = Micros(bench.now().0 + 10_000);
        let turning = ImuMotion {
            turn_rate: Vector3::new(0.0, 0.0, -degrees_per_second.to_radians()),
            ..ImuMotion::default()
        };
        bench.chip.borrow_mut().run(until, |_| turning);
        assert_eq!(bench.driver.read(until).unwrap().is_clipped(), is_clipped);
    }
}

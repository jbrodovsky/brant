//! Adds up the turns that an IMU chip measures, although its clock is wrong.

use std::cell::RefCell;
use std::io::{Write, stdout};
use std::rc::Rc;

use brant::devices::{ImuBus, ImuMotion};
use brant_drivers::icm42688::{Direction, Icm42688, SampleRate, mounting};
use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::{ExampleResult, wants_figure};
use strapdown::nalgebra::Vector3;
use strapdown::{Micros, SensorSample};

/// How fast the chip turns to the right, in degrees per second. It is a whole number of the chip's steps, so that rounding
/// doesn't show.
const TURN_RATE: f64 = 93.75;

fn main() -> ExampleResult {
    // The clock of this chip runs 1 % too fast.
    let chip = Rc::new(RefCell::new(brant::devices::Icm42688::new(0.01)));
    let turning = ImuMotion {
        // In the axes of the chip, z is up.
        turn_rate: Vector3::new(0.0, 0.0, -TURN_RATE.to_radians()),
        specific_force: Vector3::new(0.0, 0.0, 9.806_65),
    };
    // --8<-- [start:set_up]
    // With the print on top, and the x-axis to the front.
    let axes = mounting(Direction::Forward, Direction::Left).ok_or("the axes are along the same line")?;
    let mut bus = ImuBus::new(Rc::clone(&chip));
    let mut imu = Icm42688::new(bus.clone(), axes, SampleRate::Hz1000);
    imu.set_up(&mut bus)?;
    // --8<-- [end:set_up]
    let start = chip.borrow().now();
    let (mut angle, mut angle_by_the_manual) = (0.0, 0.0);
    let (mut errors, mut errors_by_the_manual) = (Vec::new(), Vec::new());
    // The autopilot comes every 4 ms, and up to 1 ms late.
    for (step, on_time) in (1_u64..=15_000).zip((start.0..).step_by(4_000).skip(1)) {
        let now = Micros(on_time.saturating_add(step.wrapping_mul(7_919) % 1_000));
        chip.borrow_mut().run(now, |_| turning);
        // --8<-- [start:read]
        for event in imu.read(now)?.events() {
            let SensorSample::Imu(increment) = event.sample else {
                continue;
            };
            angle += increment.angle.si().z.to_degrees();
            // As if each sample took 1 ms, which is what the manual says.
            angle_by_the_manual += (increment.angle / increment.interval.as_seconds() * 1e-3)
                .si()
                .z
                .to_degrees();
        }
        // --8<-- [end:read]
        let time = now.as_seconds() - start.as_seconds();
        errors.push((time, angle - TURN_RATE * time));
        errors_by_the_manual.push((time, angle_by_the_manual - TURN_RATE * time));
    }
    let mut out = stdout().lock();
    writeln!(out, "How far off the angle was after a minute, in degrees:")?;
    for (name, errors) in [
        ("with 1 ms for each sample", &errors_by_the_manual),
        ("from the driver", &errors),
    ] {
        writeln!(out, "{name:>27}{:>7.1}", errors.last().map_or(0.0, |error| error.1))?;
    }
    if wants_figure() {
        let figure = Figure::new("time (s)", "off by (degrees)")
            .legend(Corner::UpperLeft)
            .line("with 1 ms for each sample", Color::Orange, errors_by_the_manual)
            .line("from the driver", Color::Blue, errors);
        writeln!(out, "wrote {}", figure.save("imu_driver")?.display())?;
    }
    Ok(())
}

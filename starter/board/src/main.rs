//! The program for the microcontroller. So far it flies the simulated flight, on the chip: the autopilot and the world
//! both run there, and nothing has to be connected. On this computer, it flies the same and prints the same.
//!
//! On a vehicle, your drivers take the place of the world: they make the sensor events, and a clock calls
//! `Commander::step` 250 times a second.

#![cfg_attr(target_os = "none", no_std)]
#![cfg_attr(target_os = "none", no_main)]

use core::fmt::Write;

use vehicle::autopilot::navigation;
use vehicle::flight::fly;
use vehicle::numbers::VELOCITY_TIME_S;

/// One of this many steps is printed, which is one each second.
const STEPS_PER_ROW: u32 = 250;

/// Flies, and prints where the vehicle truly is and how it went, with every digit. So if one bit differs from another
/// computer's, it shows.
fn report(out: &mut impl Write) -> Result<(), &'static str> {
    let mut step = 0_u32;
    let mut is_written = true;
    let flown = fly(1, VELOCITY_TIME_S, navigation, |moment| {
        if step.is_multiple_of(STEPS_PER_ROW) {
            let [north, east, up] = moment.place;
            is_written &= writeln!(out, "{} {north:?} {east:?} {up:?}", step / STEPS_PER_ROW).is_ok();
        }
        step += 1;
    });
    match flown {
        Ok(summary) => is_written &= writeln!(out, "{summary:?}").is_ok(),
        Err(error) => {
            writeln!(out, "error: {error}").ok();
            return Err("the vehicle hasn't landed");
        }
    }
    if is_written { Ok(()) } else { Err("the output is gone") }
}

#[cfg(target_os = "none")]
mod chip {
    use cortex_m::asm::wfi;
    use cortex_m_rt::entry;
    use cortex_m_semihosting::{debug, hio};
    use panic_semihosting as _;

    #[entry]
    fn main() -> ! {
        let status = if run().is_ok() {
            debug::EXIT_SUCCESS
        } else {
            debug::EXIT_FAILURE
        };
        debug::exit(status);
        loop {
            wfi();
        }
    }

    /// Prints to the debugger. **Without a debugger, the first line stops the chip.**
    fn run() -> Result<(), &'static str> {
        let mut out = hio::hstdout().map_err(|()| "no debugger")?;
        super::report(&mut out)
    }
}

#[cfg(not(target_os = "none"))]
fn main() -> Result<(), &'static str> {
    let mut text = String::new();
    let flown = report(&mut text);
    print!("{text}");
    flown
}

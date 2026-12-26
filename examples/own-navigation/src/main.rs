//! Flies a mission on navigation of one's own, with and without GNSS, and prints how it went.

use std::error::Error;
use std::io::{Write, stdout};

use brant_examples::x500::navigation_config;
use brant_flight::strapdown::Micros;
use own_navigation::beacons::{Radio, WithBeacons};
use own_navigation::flight::{Flight, Losses, fly};
use own_navigation::observer::Observer;

const SEED: u64 = 1;
/// Shortly after the take-off.
const LOSS: Micros = Micros(30_000_000);

fn main() -> Result<(), Box<dyn Error>> {
    let radio = Radio::default();
    let field = navigation_config()
        .magnetic_field
        .ok_or("the INS uses no magnetometer")?;
    let without_gnss = Losses {
        gnss: LOSS,
        ..Losses::NONE
    };
    let without_both = Losses {
        gnss: LOSS,
        beacons: LOSS,
    };

    // --8<-- [start:swap]
    let observer = |losses| fly(SEED, losses, &radio, |start| Ok(Observer::new(start, field)));
    let beacons = |losses| fly(SEED, losses, &radio, |start| WithBeacons::new(start, &radio));
    // --8<-- [end:swap]

    let mut out = stdout().lock();
    show(&mut out, "fixed gains", &observer(Losses::NONE)?)?;
    show(&mut out, "fixed gains, GNSS lost", &observer(without_gnss)?)?;
    show(&mut out, "beacons, GNSS lost", &beacons(without_gnss)?)?;
    show(&mut out, "beacons, both lost", &beacons(without_both)?)?;
    Ok(())
}

fn show(out: &mut impl Write, name: &str, flight: &Flight) -> Result<(), Box<dyn Error>> {
    let duration = flight.landed_at.as_seconds() - flight.armed_at.as_seconds();
    writeln!(
        out,
        "{name}: down after {duration:.0} s, {:.1} m from the start, at most {:.1} m off while it trusted its position",
        flight.landed_off, flight.largest_error
    )?;
    if let Some((at, failsafe)) = &flight.failsafe {
        writeln!(out, "  at {:.0} s: {failsafe}", at.as_seconds())?;
    }
    Ok(())
}

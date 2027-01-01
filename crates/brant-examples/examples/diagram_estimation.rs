//! Finds out where a boat is and how the water moves, also while there is no GNSS.

use std::fs;
use std::io::{Write, stdout};

use brant::blocks::{Block, StateBlock};
use brant::strapdown::estimate::nalgebra::Vector2;
use brant_examples::boat::{Boat, FIX_NOISE, Navigation, NavigationInput, STEP, navigation};
use brant_examples::figure::{Color, Corner, Figure, save_panels};
use brant_examples::{ExampleResult, wants_figure};
use rand_chacha::ChaCha12Rng;
use rand_core::SeedableRng;
use rand_distr::{Distribution, StandardNormal};

const STEPS: u32 = 1_800;
/// The steps without GNSS: from 90 to 150 s.
const OUTAGE: std::ops::Range<u32> = 900..1_500;

/// Where the receiver says that the boat is.
fn measured(position: Vector2<f64>, random: &mut ChaCha12Rng) -> Vector2<f64> {
    position + Vector2::from_fn(|_, _| FIX_NOISE * Distribution::<f64>::sample(&StandardNormal, random))
}

/// What a figure of the run needs, all over time.
#[derive(Default)]
struct Record {
    fix_errors: Vec<(f64, f64)>,
    errors: Vec<(f64, f64)>,
    north: Vec<(f64, f64)>,
    east: Vec<(f64, f64)>,
}

fn sail(current: Vector2<f64>) -> Result<Record, Box<dyn std::error::Error>> {
    let mut boat = Boat::in_current(current).simulated([0.0; 4]);
    let mut navigation = navigation(Vector2::zeros())?;
    let mut random = ChaCha12Rng::seed_from_u64(11);
    let mut record = Record::default();
    for step in 0..STEPS {
        let time = f64::from(step) * STEP;
        let motion = boat.output();
        // --8<-- [start:step]
        // One fix a second, and none during the outage.
        let has_fix = step.is_multiple_of(10) && !OUTAGE.contains(&step);
        let fix = has_fix.then(|| measured(motion.position, &mut random));
        let input = NavigationInput {
            heading: motion.heading,
            fix,
        };
        let estimate = navigation.step(input, STEP)?;
        // --8<-- [end:step]
        if let Some(fix) = fix {
            record.fix_errors.push((time, (fix - motion.position).norm()));
        }
        record.errors.push((time, (estimate.position - motion.position).norm()));
        record.north.push((time, estimate.current.x));
        record.east.push((time, estimate.current.y));
        // A little rudder, so that it sails in a wide circle.
        boat.update(0.05, STEP)?;
    }
    Ok(record)
}

/// The root of the mean square of what was between these times.
fn rms(errors: &[(f64, f64)], from: f64, to: f64) -> f64 {
    let squares: Vec<_> = errors
        .iter()
        .filter(|(time, _)| (from..to).contains(time))
        .map(|(_, error)| error * error)
        .collect();
    (squares.iter().sum::<f64>() / squares.len() as f64).sqrt()
}

fn main() -> ExampleResult {
    let current = Vector2::new(0.4, -0.7);
    let record = sail(current)?;
    let at_end_of_outage = record
        .errors
        .iter()
        .rev()
        .find(|(time, _)| *time < 149.95)
        .map_or(f64::NAN, |(_, error)| *error);

    let mut out = stdout().lock();
    writeln!(out, "error of the position from 30 to 90 s, RMS")?;
    writeln!(out, "  GNSS fixes: {:.2} m", rms(&record.fix_errors, 30.0, 90.0))?;
    writeln!(out, "  estimate:   {:.2} m", rms(&record.errors, 30.0, 90.0))?;
    writeln!(out, "after 60 s without GNSS: {at_end_of_outage:.2} m")?;
    writeln!(
        out,
        "the current alone moves the boat {:.0} m in that time",
        60.0 * current.norm()
    )?;

    if wants_figure() {
        let end = f64::from(STEPS) * STEP;
        let position = Figure::new("time (s)", "position error (m)")
            .legend(Corner::UpperRight)
            .band("no GNSS", Color::Grey, [(90.0, 0.0, 5.0), (150.0, 0.0, 5.0)])
            .small_dots("fix", Color::Grey, record.fix_errors)
            .line("estimate", Color::Blue, record.errors);
        let drift = Figure::new("time (s)", "current (m/s)")
            .legend(Corner::MiddleRight)
            .line("north", Color::Blue, record.north)
            .line("east", Color::Orange, record.east)
            .dashed("truth", Color::Black, [(0.0, current.x), (end, current.x)])
            .dashed("", Color::Black, [(0.0, current.y), (end, current.y)]);
        let path = save_panels("diagram_estimation", &[position, drift])?;
        writeln!(out, "wrote {}", path.display())?;
        fs::write(path.with_extension("mmd"), Navigation::MERMAID)?;
    }
    Ok(())
}

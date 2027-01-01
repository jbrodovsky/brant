//! The smallest useful diagram: a feedback loop that turns a boat to a heading.

use std::fs;
use std::io::{Write, stdout};

// --8<-- [start:loop]
use brant::blocks::elements::{Difference, Gain, Integrator};
use brant::blocks::{Block, diagram};

diagram! {
    /// Turns to a heading, faster the further there is to go.
    struct Turn {
        input wanted: f64;
        output heading: f64;

        block error: Difference<f64>;
        block gain: Gain<f64>;
        state angle: Integrator;

        wire wanted -> error.plus;
        wire angle -> error.minus;
        wire error -> gain -> angle -> heading;
    }
}
// --8<-- [end:loop]
use brant::blocks::elements::Limit;
use brant_examples::figure::{Color, Corner, Figure, save_panels};
use brant_examples::{ExampleResult, wants_figure};

// --8<-- [start:limited]
diagram! {
    /// The same loop, for a boat that can't turn as fast as it likes.
    struct LimitedTurn {
        input wanted: f64;
        output heading: f64;

        block error: Difference<f64>;
        block gain: Gain<f64>;
        block fastest: Limit<f64>;
        state angle: Integrator;

        wire wanted -> error.plus;
        wire angle -> error.minus;
        wire error -> gain -> fastest -> angle -> heading;
    }
}
// --8<-- [end:limited]

/// In seconds.
const STEP: f64 = 0.1;
const STEPS: u32 = 100;
/// In degrees.
const WANTED: f64 = 60.0;

// --8<-- [start:run]
/// The heading over time, in degrees.
fn turn() -> Result<Vec<(f64, f64)>, TurnError> {
    let mut diagram = Turn::new(TurnBlocks {
        error: Difference::new(),
        gain: Gain::new(0.8),
        angle: Integrator::new(0.0),
    });
    (0..STEPS)
        .map(|step| Ok((f64::from(step) * STEP, diagram.step(WANTED, STEP)?)))
        .collect()
}
// --8<-- [end:run]

// --8<-- [start:by_hand]
/// The same loop without the macro.
fn turn_by_hand() -> Vec<(f64, f64)> {
    let mut angle = 0.0;
    (0..STEPS)
        .map(|step| {
            let heading = angle;
            let error = WANTED - heading;
            let rate = error * 0.8;
            angle += rate * STEP;
            (f64::from(step) * STEP, heading)
        })
        .collect()
}
// --8<-- [end:by_hand]

/// The heading and the turn rate over time, in degrees.
type Turned = (Vec<(f64, f64)>, Vec<(f64, f64)>);

fn limited_turn() -> Result<Turned, Box<dyn std::error::Error>> {
    let mut diagram = LimitedTurn::new(LimitedTurnBlocks {
        error: Difference::new(),
        gain: Gain::new(0.8),
        fastest: Limit::new(-15.0, 15.0)?,
        angle: Integrator::new(0.0),
    });
    let mut headings = Vec::new();
    let mut rates = Vec::new();
    for step in 0..STEPS {
        let time = f64::from(step) * STEP;
        // --8<-- [start:signals]
        let (heading, signals) = diagram.step_with_signals(WANTED, STEP)?;
        headings.push((time, heading));
        rates.push((time, signals.fastest));
        // --8<-- [end:signals]
    }
    Ok((headings, rates))
}

/// When the heading is within 5 % of the wanted one.
fn settled(headings: &[(f64, f64)]) -> f64 {
    headings
        .iter()
        .find(|(_, heading)| *heading > 0.95 * WANTED)
        .map_or(f64::NAN, |(time, _)| *time)
}

fn main() -> ExampleResult {
    let headings = turn()?;
    let (limited, rates) = limited_turn()?;
    let same = headings
        .iter()
        .zip(turn_by_hand())
        .filter(|(diagram, by_hand)| *diagram == by_hand)
        .count();

    let mut out = stdout().lock();
    writeln!(out, "within 5 % of the heading after")?;
    writeln!(out, "  without a limit: {:.1} s", settled(&headings))?;
    writeln!(out, "  with 15 deg/s:   {:.1} s", settled(&limited))?;
    writeln!(out, "steps with the same bits as by hand: {same} of {STEPS}")?;

    if wants_figure() {
        let end = f64::from(STEPS) * STEP;
        // The gain turns what is left of the way into the rate.
        let free_rates: Vec<_> = headings
            .iter()
            .map(|(time, heading)| (*time, 0.8 * (WANTED - heading)))
            .collect();
        let heading = Figure::new("time (s)", "heading (deg)")
            .legend(Corner::LowerRight)
            .line("wanted", Color::Grey, [(0.0, WANTED), (end, WANTED)])
            .line("Turn", Color::Blue, headings)
            .line("LimitedTurn", Color::Orange, limited);
        let rate = Figure::new("time (s)", "turn rate (deg/s)")
            .legend(Corner::UpperRight)
            .line("Turn", Color::Blue, free_rates)
            .line("LimitedTurn", Color::Orange, rates);
        let path = save_panels("diagram_first_loop", &[heading, rate])?;
        writeln!(out, "wrote {}", path.display())?;
        fs::write(path.with_extension("mmd"), Turn::MERMAID)?;
        fs::write(path.with_file_name("diagram_limited_loop.mmd"), LimitedTurn::MERMAID)?;
    }
    Ok(())
}

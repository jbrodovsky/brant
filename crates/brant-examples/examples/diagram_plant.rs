//! Tries out a simulated boat with a zigzag, the test that shipyards sail with a real one.

use std::fs;
use std::io::{Write, stdout};

use brant_blocks::estimate::nalgebra::Vector2;
use brant_examples::boat::{Boat, RudderServo, STEP, rudder_servo};
use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::{ExampleResult, wants_figure};
// --8<-- [start:zigzag]
use brant_blocks::control::Simulated;
use brant_blocks::diagram;
use brant_blocks::elements::{Relay, Switch};

diagram! {
    /// Rudder to the right until the heading has changed by so much, then to the left, and so on.
    struct ZigZag {
        output heading: f64;
        output rudder: f64;

        /// In rad.
        parameter to_right: f64;
        /// In rad.
        parameter to_left: f64;

        block has_turned: Relay;
        block side: Switch<f64>;
        block servo: RudderServo;
        state boat: Simulated<Boat, [f64; 4]>;

        wire boat.heading -> has_turned -> side.condition;
        wire to_left -> side.when_true;
        wire to_right -> side.when_false;
        wire side -> servo -> boat;
        wire boat.heading -> heading;
        wire servo -> rudder;
    }
}
// --8<-- [end:zigzag]

const STEPS: u32 = 600;

fn main() -> ExampleResult {
    // --8<-- [start:run]
    // The 10/10 zigzag: 10 degrees of rudder, and 10 degrees of heading.
    let ten = 10_f64.to_radians();
    let mut test = ZigZag::new(ZigZagBlocks {
        to_right: ten,
        to_left: -ten,
        has_turned: Relay::new(-ten, ten)?,
        side: Switch::new(),
        servo: rudder_servo()?,
        boat: Boat::in_current(Vector2::zeros()).simulated([0.0; 4]),
    });
    let mut headings = Vec::new();
    let mut rudders = Vec::new();
    for step in 0..STEPS {
        let time = f64::from(step) * STEP;
        let (output, _) = test.step_with_signals((), STEP)?;
        headings.push((time, output.heading.to_degrees()));
        rudders.push((time, output.rudder.to_degrees()));
    }
    // --8<-- [end:run]
    let first_reversal = headings
        .iter()
        .find(|(_, heading)| *heading > 10.0)
        .map_or(f64::NAN, |(time, _)| *time);
    let highest = headings.iter().map(|(_, heading)| *heading).fold(0.0, f64::max);

    let mut out = stdout().lock();
    writeln!(out, "10 degrees to the right after {first_reversal:.1} s")?;
    writeln!(out, "it overshoots by {:.1} degrees", highest - 10.0)?;

    if wants_figure() {
        let end = f64::from(STEPS) * STEP;
        let path = Figure::new("time (s)", "angle (deg)")
            .legend(Corner::LowerLeft)
            .dashed("", Color::Red, [(0.0, 10.0), (end, 10.0)])
            .dashed("rudder turns over", Color::Red, [(0.0, -10.0), (end, -10.0)])
            .line("rudder", Color::Orange, rudders)
            .line("heading", Color::Blue, headings)
            .save("diagram_plant")?;
        writeln!(out, "wrote {}", path.display())?;
        fs::write(path.with_extension("mmd"), ZigZag::MERMAID)?;
        fs::write(path.with_file_name("diagram_rudder_servo.mmd"), RudderServo::MERMAID)?;
    }
    Ok(())
}

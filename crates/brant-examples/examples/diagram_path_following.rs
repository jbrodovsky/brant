//! Follows a line with three guidance laws in the same diagram, in a current that nobody told them about.

use std::fs;
use std::io::{Write, stdout};

use brant_blocks::diagram;
use brant_blocks::estimate::nalgebra::Vector2;
use brant_blocks::orientate::Guidance;
use brant_blocks::orientate::vehicle::path::{
    CourseSetpoint, IntegralLineOfSight, Line, LineOfSight, PathState, VectorField,
};
use brant_examples::boat::{HeadingHold, LineFollower, STEP, heading_hold, line_follower};
use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::{ExampleResult, wants_figure};
// --8<-- [start:test]
use brant_blocks::Block;
use brant_blocks::control::Simulated;
use brant_examples::boat::Boat;

diagram! {
    /// A boat that takes the course over the ground for a heading, and so forgets the current.
    struct InCurrent<L>
    where
        L: Guidance<Scalar = f64, State = PathState<f64>, Setpoint = CourseSetpoint<f64>>,
    {
        input line: Line<f64>;
        output position: Vector2<f64>;

        block follower: LineFollower<L>;
        block steering: HeadingHold;
        state boat: Simulated<Boat, [f64; 4]>;

        wire line -> follower.line;
        wire boat.position -> follower.position;
        wire boat.velocity -> follower.velocity;
        wire follower -> steering.wanted;
        wire boat.heading -> steering.heading;
        wire boat.yaw_rate -> steering.yaw_rate;
        wire steering -> boat;
        wire boat.position -> position;
    }
}
// --8<-- [end:test]

const STEPS: u32 = 1_500;

/// The track, as `(east, north)`.
type Track = Vec<(f64, f64)>;

// --8<-- [start:laws]
fn sail<L>(law: L, line: Line<f64>) -> Result<Track, Box<dyn std::error::Error>>
where
    L: Guidance<Scalar = f64, State = PathState<f64>, Setpoint = CourseSetpoint<f64>> + 'static,
{
    let mut diagram = InCurrent::new(InCurrentBlocks {
        follower: line_follower(law)?,
        steering: heading_hold()?,
        boat: Boat::in_current(Vector2::new(0.0, 0.8)).simulated([0.0, -30.0, 0.0, 0.0]),
    });
    let mut track = Track::new();
    for _ in 0..STEPS {
        let position = diagram.step(line, STEP)?;
        track.push((position.y, position.x));
    }
    Ok(track)
}
// --8<-- [end:laws]

/// How far the boat is beside the line at the end, in m.
fn miss(track: &Track) -> f64 {
    track.last().map_or(f64::NAN, |(east, _)| *east)
}

fn main() -> ExampleResult {
    // Straight to the north, 400 m.
    let line = Line::new(Vector2::zeros(), Vector2::new(400.0, 0.0))?;
    // --8<-- [start:three]
    let line_of_sight = sail(LineOfSight::new(15.0)?, line)?;
    let vector_field = sail(VectorField::new(1.0, 0.1)?, line)?;
    let integral = sail(IntegralLineOfSight::new(15.0, 0.4)?, line)?;
    // --8<-- [end:three]

    let mut out = stdout().lock();
    writeln!(out, "beside the line after {:.0} s", f64::from(STEPS) * STEP)?;
    writeln!(out, "  LineOfSight:         {:.2} m", miss(&line_of_sight))?;
    writeln!(out, "  VectorField:         {:.2} m", miss(&vector_field))?;
    writeln!(out, "  IntegralLineOfSight: {:.2} m", miss(&integral))?;

    if wants_figure() {
        // The track over the way along the line, so that the distance to it can be seen.
        let along = |track: Track| track.into_iter().map(|(east, north)| (north, east));
        let path = Figure::new("along the line (m)", "to the right of the line (m)")
            .legend(Corner::LowerRight)
            .line("line", Color::Grey, [(0.0, 0.0), (430.0, 0.0)])
            .line("LineOfSight", Color::Blue, along(line_of_sight))
            .line("VectorField", Color::Orange, along(vector_field))
            .line("IntegralLineOfSight", Color::Green, along(integral))
            .save("diagram_path_following")?;
        writeln!(out, "wrote {}", path.display())?;
        fs::write(path.with_extension("mmd"), InCurrent::<LineOfSight<f64>>::MERMAID)?;
        fs::write(
            path.with_file_name("diagram_line_follower.mmd"),
            LineFollower::<LineOfSight<f64>>::MERMAID,
        )?;
    }
    Ok(())
}

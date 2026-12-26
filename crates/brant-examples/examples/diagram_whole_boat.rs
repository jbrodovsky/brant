//! A boat that finds its way along three legs: sensors, estimation, guidance and control in one diagram, and the sea in
//! another.

use std::fs;
use std::io::{Write, stdout};

use brant_blocks::{Block, diagram};
use brant_examples::boat::{Boat, FIX_NOISE, RudderServo, STEP, line_follower, navigation, rudder_servo};
use brant_examples::figure::{Color, Corner, Figure};
use brant_examples::{ExampleResult, wants_figure};
use rand_chacha::ChaCha12Rng;
use rand_core::SeedableRng;
use rand_distr::{Distribution, StandardNormal};
// --8<-- [start:autopilot]
use brant_blocks::estimate::nalgebra::Vector2;
use brant_blocks::orientate::vehicle::path::{Line, LineOfSight};
use brant_examples::boat::{HeadingHold, LineFollower, Navigation, heading_hold};

diagram! {
    /// The autopilot of the boat: from its sensors to its rudder. This part goes onto the microcontroller.
    #[derive(Debug, Clone)]
    pub struct BoatAutopilot {
        rate guidance = every 5;

        input leg: Line<f64>;
        /// What the compass says, in rad.
        input heading: f64;
        /// What the gyro says, in rad/s.
        input yaw_rate: f64;
        /// `None` in a step without a GNSS fix.
        input fix: Option<Vector2<f64>>;
        /// In rad.
        output rudder: f64;
        /// Where the boat thinks that it is, in m.
        output position: Vector2<f64>;

        // Where am I?
        block navigation: Navigation;
        wire heading -> navigation.heading;
        wire fix -> navigation.fix;
        wire navigation.position -> position;

        // Where should I go?
        block follower: LineFollower<LineOfSight<f64>> @ guidance;
        wire leg -> sample -> follower.line;
        wire navigation.position -> sample -> follower.position;
        wire navigation.velocity -> sample -> follower.velocity;

        // How do I get there? The bow points into the current by as much as the boat drifts.
        function bow: against_drift(course: f64, heading: f64, velocity: Vector2<f64>) -> f64;
        block steering: HeadingHold;
        wire follower -> hold -> bow.course;
        wire heading -> bow.heading;
        wire navigation.velocity -> bow.velocity;
        wire bow -> steering.wanted;
        wire heading -> steering.heading;
        wire yaw_rate -> steering.yaw_rate;
        wire steering -> rudder;
    }
}

/// The heading that gives this course over the ground, if the boat goes on drifting as it does now.
fn against_drift(course: f64, heading: f64, velocity: Vector2<f64>) -> f64 {
    course - (velocity.y.atan2(velocity.x) - heading)
}
// --8<-- [end:autopilot]

// --8<-- [start:sea]
use brant_blocks::control::Simulated;

/// The errors of the sensors in one step.
#[derive(Debug, Clone, Copy)]
pub struct SensorErrors {
    /// In rad.
    compass: f64,
    /// In rad/s.
    gyro: f64,
    /// In m, or `None` in a step without a GNSS fix.
    fix: Option<Vector2<f64>>,
}

diagram! {
    /// The autopilot at sea. This part stays on the desktop.
    struct AtSea {
        input leg: Line<f64>;
        input errors: SensorErrors;
        output believed: Vector2<f64>;
        output truth: Vector2<f64>;

        state boat: Simulated<Boat, [f64; 4]>;
        function compass: add(value: f64, error: f64) -> f64;
        function gyro: add(value: f64, error: f64) -> f64;
        function receiver: receive(position: Vector2<f64>, error: Option<Vector2<f64>>) -> Option<Vector2<f64>>;
        wire boat.heading -> compass.value;
        wire errors.compass -> compass.error;
        wire boat.yaw_rate -> gyro.value;
        wire errors.gyro -> gyro.error;
        wire boat.position -> receiver.position;
        wire errors.fix -> receiver.error;

        block autopilot: BoatAutopilot;
        block servo: RudderServo;
        wire leg -> autopilot.leg;
        wire compass -> autopilot.heading;
        wire gyro -> autopilot.yaw_rate;
        wire receiver -> autopilot.fix;
        wire autopilot.rudder -> servo -> boat;

        wire autopilot.position -> believed;
        wire boat.position -> truth;
    }
}

fn add(value: f64, error: f64) -> f64 {
    value + error
}

/// No error means that there is no fix.
fn receive(position: Vector2<f64>, error: Option<Vector2<f64>>) -> Option<Vector2<f64>> {
    let error = error?;
    Some(position + error)
}
// --8<-- [end:sea]

const STEPS: u32 = 2_400;
/// The steps without GNSS: from 100 to 130 s, with the turn onto the third leg.
const OUTAGE: std::ops::Range<u32> = 1_000..1_300;

/// Errors with the sizes of cheap sensors: 1 degree, 0.3 deg/s and 1.5 m.
fn sensor_errors(step: u32, random: &mut ChaCha12Rng) -> SensorErrors {
    let mut noise = |size: f64| size * Distribution::<f64>::sample(&StandardNormal, random);
    let compass = noise(0.017);
    let gyro = noise(0.005);
    let has_fix = step.is_multiple_of(10) && !OUTAGE.contains(&step);
    let fix = has_fix.then(|| Vector2::from_fn(|_, _| noise(FIX_NOISE)));
    SensorErrors { compass, gyro, fix }
}

fn at_sea() -> Result<AtSea, Box<dyn std::error::Error>> {
    // --8<-- [start:blocks]
    let autopilot = BoatAutopilot::new(BoatAutopilotBlocks {
        navigation: navigation(Vector2::zeros())?,
        follower: line_follower(LineOfSight::new(15.0)?)?,
        steering: heading_hold()?,
    });
    // --8<-- [end:blocks]
    Ok(AtSea::new(AtSeaBlocks {
        boat: Boat::in_current(Vector2::new(0.5, 0.8)).simulated([0.0; 4]),
        autopilot,
        servo: rudder_servo()?,
    }))
}

/// How far a position is to the side of a leg, in m.
fn beside(leg: &Line<f64>, position: Vector2<f64>) -> f64 {
    (position - leg.start()).perp(leg.tangent()).abs()
}

/// `(east, north)`, as on a map.
fn on_map(position: Vector2<f64>) -> (f64, f64) {
    (position.y, position.x)
}

fn main() -> ExampleResult {
    let corners =
        [(0.0, 0.0), (220.0, 0.0), (220.0, 160.0), (20.0, 160.0)].map(|(north, east)| Vector2::new(north, east));
    let mut legs = corners.windows(2).filter_map(|ends| match ends {
        [start, end] => Some(Line::new(*start, *end)),
        _ => None,
    });
    let mut leg = legs.next().ok_or("no legs")??;
    let mut boat = at_sea()?;
    let mut random = ChaCha12Rng::seed_from_u64(3);
    let mut truth = Vec::new();
    let mut outage = Vec::new();
    let mut distances = Vec::new();
    for step in 0..STEPS {
        // --8<-- [start:step]
        let errors = sensor_errors(step, &mut random);
        let output = boat.step(AtSeaInput { leg, errors }, STEP)?;
        // --8<-- [end:step]
        truth.push(on_map(output.truth));
        if OUTAGE.contains(&step) {
            outage.push(on_map(output.truth));
        }
        distances.push(beside(&leg, output.truth));
        // The next leg begins 12 m before the corner, so that the boat has room to turn.
        if (leg.end() - output.believed).dot(leg.tangent()) < 12.0 {
            match legs.next() {
                Some(next) => leg = next?,
                None => break,
            }
        }
    }
    distances.sort_by(f64::total_cmp);
    let median = distances.get(distances.len() / 2).copied().unwrap_or(f64::NAN);

    let mut out = stdout().lock();
    writeln!(out, "three legs in {:.0} s", truth.len() as f64 * STEP)?;
    writeln!(out, "beside the leg, median: {median:.2} m")?;
    writeln!(out, "size on a 64-bit computer: {} bytes", size_of::<BoatAutopilot>())?;

    if wants_figure() {
        let path = Figure::new("east (m)", "north (m)")
            .equal_axes()
            .legend(Corner::Center)
            .line("legs", Color::Grey, corners.map(on_map))
            .line("boat", Color::Blue, truth)
            .line("without GNSS", Color::Orange, outage)
            .save("diagram_whole_boat")?;
        writeln!(out, "wrote {}", path.display())?;
        fs::write(path.with_extension("mmd"), BoatAutopilot::MERMAID)?;
        fs::write(path.with_file_name("diagram_at_sea.mmd"), AtSea::MERMAID)?;
        fs::write(path.with_file_name("diagram_heading_hold.mmd"), HeadingHold::MERMAID)?;
    }
    Ok(())
}

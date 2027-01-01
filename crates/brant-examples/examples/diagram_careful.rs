//! A cart that slows down when it isn't sure where it is.

use std::fs;
use std::io::{Write, stdout};

use brant::blocks::elements::Limit;
use brant::blocks::estimation::{Detailed, DetailedEstimator, EachOfTwo, Innovation, SensorFusion, TwoSensors};
use brant::blocks::{Kept, diagram, without_age};
use brant::strapdown::estimate::covariance::Dense;
use brant::strapdown::estimate::gaussian::Ekf;
use brant::strapdown::estimate::model::{LinearMeasurement, LinearProcess};
use brant::strapdown::estimate::nalgebra::{Const, Matrix1, Matrix1x2, Matrix2, Vector1, Vector2};
use brant_examples::figure::{Color, Corner, Figure, save_panels};
use brant_examples::{ExampleResult, wants_figure};
use rand_chacha::ChaCha12Rng;
use rand_core::SeedableRng;
use rand_distr::{Distribution, StandardNormal};

/// The time from one step to the next, in s.
const STEP: f64 = 0.02;
/// The filter runs in every fifth step.
const FILTER_STEP: f64 = 0.1;
/// The standard deviations of a fix in m, of a wheel's speed in m/s, and of how the speed changes in a step of the filter.
const FIX_NOISE: f64 = 0.5;
const WHEEL_NOISE: f64 = 0.2;
const SPEED_WALK: f64 = 0.05;
/// How many times this standard deviation the cart drives in a second, and how fast it is at most, in m/s.
const CARE: f64 = 0.4;
const FASTEST: f64 = 2.0;

// --8<-- [start:diagram]
/// The position and the speed, in m and m/s.
type Filter = Ekf<Vector2<f64>>;
type Motion = LinearProcess<f64, Const<2>, Const<1>>;
type Sensor = LinearMeasurement<f64, Const<1>, Const<2>>;
type Unexpected = Option<Innovation<Vector1<f64>, Matrix1<f64>>>;
type Known = Detailed<Vector2<f64>, Matrix2<f64>, EachOfTwo<Unexpected, Unexpected>>;

diagram! {
    /// Says how fast the cart may drive.
    struct Careful {
        rate slow = every 5;
        input fix: Option<Vector1<f64>>;
        input wheel: Option<Vector1<f64>>;
        output speed: f64;
        constant nothing: Vector1<f64> = Vector1::new(0.0);
        function last_fix: without_age(kept: Option<Kept<Vector1<f64>>>) -> Option<Vector1<f64>> @ slow;
        function last_wheel: without_age(kept: Option<Kept<Vector1<f64>>>) -> Option<Vector1<f64>> @ slow;
        block filter: DetailedEstimator<Filter, Motion, TwoSensors<Sensor, Sensor>> @ slow;
        function careful: careful_speed(known: Known) -> f64 @ slow;
        block limit: Limit<f64> @ slow;
        wire fix -> keep -> last_fix -> filter.first;
        wire wheel -> keep -> last_wheel -> filter.second;
        wire nothing -> filter.input;
        wire filter -> careful -> limit -> hold -> speed;
    }
}

/// The less sure it is of its position, the slower.
fn careful_speed(known: Known) -> f64 {
    CARE / known.covariance.m11.sqrt()
}
// --8<-- [end:diagram]

fn careful() -> Result<Careful, Box<dyn std::error::Error>> {
    let motion = LinearProcess::new(
        Matrix2::new(1.0, FILTER_STEP, 0.0, 1.0),
        Vector2::zeros(),
        Matrix2::from_diagonal(&Vector2::new(1e-6, SPEED_WALK.powi(2))),
    )?;
    let variance = |deviation: f64| Matrix1::new(deviation.powi(2));
    // --8<-- [start:sensors]
    let sensors = TwoSensors {
        first: LinearMeasurement::new(Matrix1x2::new(1.0, 0.0), variance(FIX_NOISE))?,
        second: LinearMeasurement::new(Matrix1x2::new(0.0, 1.0), variance(WHEEL_NOISE))?,
    };
    let filter = Ekf::new(Vector2::zeros(), Dense::new(Matrix2::identity())?)?;
    let filter = DetailedEstimator(SensorFusion::with_sensors(filter, motion, sensors));
    // --8<-- [end:sensors]
    let limit = Limit::new(0.0, FASTEST)?;
    Ok(Careful::new(CarefulBlocks { filter, limit }))
}

fn main() -> ExampleResult {
    let mut diagram = careful()?;
    let mut random = ChaCha12Rng::seed_from_u64(5);
    let mut noisy = |truth: f64, noise: f64| {
        let error: f64 = StandardNormal.sample(&mut random);
        Vector1::new(truth + noise * error)
    };
    let (mut position, mut speed, mut fixes) = (0.0, 0.0, 0_u32);
    let (mut speeds, mut errors, mut bounds) = (Vec::new(), Vec::new(), Vec::new());
    for step in 0..6_000_u32 {
        let time = f64::from(step) * STEP;
        // A fix once a second, in a step in which the filter doesn't run. There is none from 40 to 80 s.
        let has_fix = step % 50 == 4 && !(40.0..80.0).contains(&time);
        let input = CarefulInput {
            fix: has_fix.then(|| noisy(position, FIX_NOISE)),
            wheel: step.is_multiple_of(10).then(|| noisy(speed, WHEEL_NOISE)),
        };
        let (wanted, signals) = diagram.step_with_signals(input, STEP)?;
        let runs = step.is_multiple_of(5);
        fixes = fixes.saturating_add(u32::from(runs && signals.filter.innovation.first.is_some()));
        let deviation = signals.filter.covariance.m11.sqrt();
        speeds.push((time, wanted));
        errors.push((time, signals.filter.state.x - position));
        bounds.push((time, -2.0 * deviation, 2.0 * deviation));
        speed = wanted;
        position += speed * STEP;
    }

    let mut out = stdout().lock();
    writeln!(out, "the filter took in {fixes} fixes")?;
    let at = |seconds: f64| speeds.iter().rev().find(|(time, _)| *time <= seconds);
    for (seconds, what) in [
        (39.0, "with GNSS"),
        (79.0, "after 39 s without"),
        (119.0, "with it again"),
    ] {
        writeln!(
            out,
            "{:.2} m/s {what}",
            at(seconds).map_or(f64::NAN, |(_, speed)| *speed)
        )?;
    }
    if wants_figure() {
        let speed = Figure::new("time (s)", "speed (m/s)").line("speed", Color::Blue, speeds);
        let error = Figure::new("time (s)", "position error (m)")
            .legend(Corner::UpperRight)
            .band("two standard deviations", Color::Grey, bounds)
            .line("error", Color::Blue, errors);
        let path = save_panels("diagram_careful", &[speed, error])?;
        writeln!(out, "wrote {}", path.display())?;
        fs::write(path.with_extension("mmd"), Careful::MERMAID)?;
    }
    Ok(())
}

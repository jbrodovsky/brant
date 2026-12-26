//! Cleans up a gyro next to a vibrating engine, and says when the vibration is too strong.

use std::f64::consts::TAU;
use std::fs;
use std::io::{Write, stdout};

use brant_examples::figure::{Color, Corner, Figure, save_panels};
use brant_examples::{ExampleResult, wants_figure};
use rand_chacha::ChaCha12Rng;
use rand_core::SeedableRng;
use rand_distr::{Distribution, StandardNormal};
// --8<-- [start:diagram]
use brant_blocks::diagram;
use brant_blocks::elements::Relay;
use brant_blocks::regulate::compensator::{LowPass, Notch, SecondOrderLowPass};

diagram! {
    /// From a gyro at 1000 Hz to a turn rate at 100 Hz that a controller can use.
    #[derive(Debug, Clone)]
    pub struct GyroFilter {
        rate control = every 10;

        /// In rad/s.
        input gyro: f64;
        /// In rad/s.
        output turn_rate: f64;
        output shakes: bool;
        /// In s.
        output shakes_for: f64;

        // The notch takes out the engine, and the low-pass the noise.
        block engine: Notch<f64>;
        block noise: SecondOrderLowPass<f64>;
        block last: LowPass<f64> @ control;
        wire gyro -> engine -> noise -> sample -> last -> hold -> turn_rate;

        // What the filters took out, on average, is how much it shakes.
        function shaking: distance(raw: f64, clean: f64) -> f64;
        block average: LowPass<f64>;
        block alarm: Relay;
        wire gyro -> shaking.raw;
        wire noise -> shaking.clean;
        block how_long: HowLong;
        wire shaking -> average -> alarm -> shakes;
        wire alarm -> how_long -> shakes_for;
    }
}

/// How far the two are apart.
fn distance(raw: f64, clean: f64) -> f64 {
    (raw - clean).abs()
}
// --8<-- [end:diagram]

// --8<-- [start:own_block]
use brant_blocks::{Block, BlockError, is_time_step};

/// For how long its input has been true, in s.
#[derive(Debug, Clone, Default)]
pub struct HowLong(f64);

impl Block for HowLong {
    type Input = bool;
    type Output = f64;
    type Error = BlockError;

    fn step(&mut self, input: bool, time_step: f64) -> Result<f64, BlockError> {
        if !is_time_step(time_step) {
            return Err(BlockError::TimeStep);
        }
        self.0 = if input { self.0 + time_step } else { 0.0 };
        Ok(self.0)
    }

    fn reset(&mut self) {
        self.0 = 0.0;
    }
}
// --8<-- [end:own_block]

/// In seconds.
const STEP: f64 = 0.001;
const STEPS: u32 = 6_000;
/// How fast the engine shakes, in Hz.
const ENGINE: f64 = 80.0;

// --8<-- [start:blocks]
fn gyro_filter() -> Result<GyroFilter, Box<dyn std::error::Error>> {
    Ok(GyroFilter::new(GyroFilterBlocks {
        engine: Notch::new(TAU * ENGINE, 0.7, 0.0)?,
        noise: SecondOrderLowPass::new(TAU * 30.0, 0.7)?,
        last: LowPass::new(TAU * 10.0)?,
        average: LowPass::new(TAU * 0.5)?,
        // On above 0.1 rad/s, and off again below 0.05.
        alarm: Relay::new(0.05, 0.1)?,
        how_long: HowLong::default(),
    }))
}
// --8<-- [end:blocks]

/// The turn rate of the vehicle, in rad/s.
fn truth(time: f64) -> f64 {
    0.2 * (0.4 * TAU * time).sin()
}

/// How far the engine shakes the gyro, in rad/s: more after 2 s, and little again after 4 s.
const fn vibration(step: u32) -> f64 {
    match step {
        2_000..4_000 => 0.3,
        _ => 0.03,
    }
}

/// What the gyro says.
fn gyro(step: u32, random: &mut ChaCha12Rng) -> f64 {
    let time = f64::from(step) * STEP;
    let noise: f64 = StandardNormal.sample(random);
    truth(time) + vibration(step) * (TAU * ENGINE * time).sin() + 0.02 * noise
}

/// The root of the mean square.
fn rms(errors: &[f64]) -> f64 {
    let sum: f64 = errors.iter().map(|error| error * error).sum();
    (sum / errors.len() as f64).sqrt()
}

fn main() -> ExampleResult {
    let mut filter = gyro_filter()?;
    let mut random = ChaCha12Rng::seed_from_u64(7);
    let mut raw = Vec::new();
    let mut clean = Vec::new();
    let mut shaking = Vec::new();
    let mut raw_errors = Vec::new();
    let mut clean_errors = Vec::new();
    let mut alarms = Vec::new();
    let mut alarm = false;
    let mut longest = 0.0_f64;
    for step in 0..STEPS {
        let time = f64::from(step) * STEP;
        let measured = gyro(step, &mut random);
        // --8<-- [start:signals]
        let (output, signals) = filter.step_with_signals(measured, STEP)?;
        shaking.push((time, signals.average));
        // --8<-- [end:signals]
        raw.push((time, measured));
        clean.push((time, output.turn_rate));
        if (2_000..4_000).contains(&step) {
            raw_errors.push(measured - truth(time));
            clean_errors.push(output.turn_rate - truth(time));
        }
        longest = longest.max(output.shakes_for);
        if output.shakes != alarm {
            alarm = output.shakes;
            alarms.push((time, signals.average));
        }
    }

    let mut out = stdout().lock();
    writeln!(out, "error while it shakes, RMS")?;
    writeln!(out, "  gyro:       {:.3} rad/s", rms(&raw_errors))?;
    writeln!(out, "  turn_rate:  {:.3} rad/s", rms(&clean_errors))?;
    for (time, _) in &alarms {
        writeln!(out, "alarm changes at {time:.2} s")?;
    }
    writeln!(out, "it was on for {longest:.2} s")?;

    if wants_figure() {
        let truth: Vec<_> = clean.iter().map(|(time, _)| (*time, truth(*time))).collect();
        let end = f64::from(STEPS) * STEP;
        let rates = Figure::new("time (s)", "turn rate (rad/s)")
            .legend(Corner::LowerRight)
            .line("gyro", Color::Grey, raw)
            .line("turn_rate", Color::Blue, clean)
            .dashed("truth", Color::Black, truth);
        let level = Figure::new("time (s)", "average shaking (rad/s)")
            .legend(Corner::UpperRight)
            .dashed("alarm on, off", Color::Red, [(0.0, 0.1), (end, 0.1)])
            .dashed("", Color::Red, [(0.0, 0.05), (end, 0.05)])
            .line("average", Color::Orange, shaking)
            .dots("alarm changes", Color::Black, alarms);
        let path = save_panels("diagram_sensors", &[rates, level])?;
        writeln!(out, "wrote {}", path.display())?;
        fs::write(path.with_extension("mmd"), GyroFilter::MERMAID)?;
    }
    Ok(())
}

//! A block diagram of a motor and its speed controller, with a slow loop, a limit and a log of every wire.

use std::fs;
use std::io::{Write, stdout};

use brant_examples::figure::{Color, Corner, Figure, save_panels};
use brant_examples::{ExampleResult, wants_figure};
// --8<-- [start:diagram]
use brant_blocks::control::{Inhibited, Simulated};
use brant_blocks::diagram;
use brant_blocks::elements::{Delay, Limit};
use brant_blocks::regulate::OutputLimits;
use brant_blocks::regulate::limits::Saturation;
use brant_blocks::regulate::pid::{Gains, Pid};
use brant_blocks::regulate::plants::DcMotor;

diagram! {
    /// Turns a motor at the wanted speed. This part goes onto the microcontroller.
    #[derive(Debug, Clone)]
    pub struct SpeedControl {
        rate slow = every 20;

        /// In rad/s.
        input wanted: f64;
        /// In rad/s.
        input measured: f64;
        /// In V.
        output voltage: f64;

        block speed_loop: Inhibited<Pid<f64>> @ slow;
        block supply: Limit<f64>;
        function limited: saturation(wanted: f64, given: f64) -> Saturation;
        state last_limited: Delay<Saturation>;

        wire wanted -> sample -> speed_loop.setpoint;
        wire measured -> sample -> speed_loop.measurement;
        wire speed_loop -> hold -> supply -> voltage;

        // The integral stops while the supply gives less than the loop wants.
        wire speed_loop -> hold -> limited.wanted;
        wire supply -> limited.given;
        wire limited -> last_limited -> sample -> speed_loop.saturation;
    }
}

/// Which way the wanted voltage is beyond the one that the supply gives.
fn saturation(wanted: f64, given: f64) -> Saturation {
    Saturation::from_commands(wanted, given)
}
// --8<-- [end:diagram]

// --8<-- [start:closed]
diagram! {
    /// The controller with a simulated motor. This part stays on the desktop.
    #[derive(Debug, Clone)]
    pub struct TestBench {
        input wanted: f64;
        output speed: f64;

        block controller: SpeedControl;
        state motor: Simulated<DcMotor<f64>, [f64; 2]>;

        wire wanted -> controller.wanted;
        wire motor -> controller.measured;
        wire controller -> motor;
        wire motor -> speed;
    }
}
// --8<-- [end:closed]

/// In seconds.
const STEP: f64 = 0.001;
/// In V.
const SUPPLY: f64 = 12.0;

// --8<-- [start:blocks]
fn controller() -> Result<SpeedControl, Box<dyn std::error::Error>> {
    let gains = Gains::parallel(0.6, 3.0, 0.0)?;
    Ok(SpeedControl::new(SpeedControlBlocks {
        // Its own limit is far beyond that of the supply.
        speed_loop: Inhibited(Pid::new(gains, OutputLimits::symmetric(100.0)?)),
        supply: Limit::new(-SUPPLY, SUPPLY)?,
        last_limited: Delay::new(Saturation::Unsaturated),
    }))
}
// --8<-- [end:blocks]

fn motor() -> Result<Simulated<DcMotor<f64>, [f64; 2]>, Box<dyn std::error::Error>> {
    Ok(Simulated::new(DcMotor::new(0.01, 0.002, 0.1, 1.0, 0.01)?, [0.0; 2]))
}

/// The wanted speed in rad/s: one step that the supply can follow, and one that takes all it has.
const fn wanted(step: u32) -> f64 {
    match step {
        0..200 => 0.0,
        200..1_500 => 10.0,
        _ => 80.0,
    }
}

fn main() -> ExampleResult {
    let mut bench = TestBench::new(TestBenchBlocks {
        controller: controller()?,
        motor: motor()?,
    });
    let mut speeds = Vec::new();
    let mut voltages = Vec::new();
    let mut highest = 0.0_f64;
    for step in 0..4_000_u32 {
        let time = f64::from(step) * STEP;
        // --8<-- [start:signals]
        let (speed, signals) = bench.step_with_signals(wanted(step), STEP)?;
        speeds.push((time, speed));
        voltages.push((time, signals.controller));
        // --8<-- [end:signals]
        highest = highest.max(speed);
    }
    let (_, last) = speeds.last().copied().unwrap_or_default();

    let mut out = stdout().lock();
    writeln!(out, "speed after 4 s:  {last:.2} rad/s")?;
    writeln!(out, "highest speed:    {highest:.2} rad/s")?;
    writeln!(out, "size on a 64-bit computer: {} bytes", size_of::<SpeedControl>())?;

    if wants_figure() {
        let wanted: Vec<_> = (0..4_000).map(|step| (f64::from(step) * STEP, wanted(step))).collect();
        let speed = Figure::new("time (s)", "speed (rad/s)")
            .legend(Corner::LowerRight)
            .line("wanted", Color::Grey, wanted)
            .line("motor", Color::Blue, speeds);
        let voltage = Figure::new("time (s)", "voltage (V)")
            .legend(Corner::LowerRight)
            .dashed("supply", Color::Red, [(0.0, SUPPLY), (4.0, SUPPLY)])
            .line("controller", Color::Orange, voltages);
        let path = save_panels("block_diagram", &[speed, voltage])?;
        writeln!(out, "wrote {}", path.display())?;
        // --8<-- [start:mermaid]
        fs::write(path.with_extension("mmd"), SpeedControl::MERMAID)?;
        // --8<-- [end:mermaid]
        fs::write(path.with_file_name("block_diagram_bench.mmd"), TestBench::MERMAID)?;
    }
    Ok(())
}

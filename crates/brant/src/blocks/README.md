# brant::blocks

Block diagrams as plain Rust. You wire estimators, controllers and guidance laws together as in Simulink, and what comes
out is ordinary code that runs on a microcontroller as it is: `no_std`, without a heap, and without a code generator
between the model and the vehicle.

```rust
use brant::blocks::elements::{Difference, Gain, Integrator};
use brant::blocks::{Block, diagram};

diagram! {
    /// Fills a tank up to a level.
    pub struct Tank {
        input wanted: f64;
        output level: f64;

        block error: Difference<f64>;
        block valve: Gain<f64>;
        state water: Integrator;

        wire wanted -> error.plus;
        wire water -> error.minus;
        wire error -> valve -> water;
        wire water -> level;
    }
}

let mut tank = Tank::new(TankBlocks {
    error: Difference::new(),
    valve: Gain::new(2.0),
    water: Integrator::new(0.0),
});
let mut level = 0.0;
for _ in 0..500 {
    level = tank.step(3.0, 0.01)?;
}
assert!((level - 3.0).abs() < 1e-3);
# Ok::<(), TankError>(())
```

A diagram that is wired wrongly doesn't compile, and the error is at the wire: another unit or frame than the port takes,
a port without a wire, a loop in which every block waits for the next, or a change of rate that isn't written down.

## Blocks

| Module | Blocks |
|---|---|
| `elements` | the elementary ones: sums, gains, limits, switches, delays, integrators |
| `control` | the controllers, filters and plants of [`regulate`](https://crates.io/crates/regulate) |
| `guidance` | the guidance laws of [`orientate`](https://crates.io/crates/orientate) |
| `estimation` | the filters of [`estimate`](https://crates.io/crates/estimate) |

Your own blocks implement the trait `Block`, or `StateBlock` if their output doesn't depend on their input of the same
step. The three crates don't know these blocks. The module uses nothing else of `brant`: the
control loops of the autopilot are made with it, and you can use it without them.

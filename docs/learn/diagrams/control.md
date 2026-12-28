# Controllers

Build a two-rate motor speed controller with a PID, a supply voltage limit and anti-windup, then test it in a closed-loop
test bench diagram.

## Before you start

Complete [A first loop](first-loop.md). You need a source checkout of Brant with Rust installed to run the example with Cargo.

## Steps

### Wire the speed controller

This turns a motor at a wanted speed. The PID runs in every 20th step, and all else in each one:

```rust
--8<-- "crates/brant-examples/examples/block_diagram.rs:diagram"
```

```mermaid
--8<-- "docs/figures/block_diagram.mmd"
```

Three things are new:

- **Two rates.** `speed_loop` ends in `@ slow`, so it runs in every 20th step. Where a wire goes from one rate to another, you say how:
  `sample` takes the value of the moment, and `hold` keeps the last one until there is a new one.
- **A function as a block.** `saturation` is plain Rust, for what no block does. It gets its inputs by name.
- **Anti-windup.** `Inhibited` stops the integral while the supply gives less than the PID wants. The wire back closes a loop, so it goes
  through a `Delay`.

### Settings

They are separate from the wires. `new` takes the blocks by name, and `blocks_mut` changes them later:

```rust
--8<-- "crates/brant-examples/examples/block_diagram.rs:blocks"
```

### A test bench

**A diagram is a block.** So the test bench is another diagram, with the controller and a simulated motor in it:

```rust
--8<-- "crates/brant-examples/examples/block_diagram.rs:closed"
```

```mermaid
--8<-- "docs/figures/block_diagram_bench.mmd"
```

Only `SpeedControl` goes onto the microcontroller, just as it was tried out here. Run the example from the repository root:

```bash
cargo run --release -p brant-examples --example block_diagram
```

### Other controllers

These of [regulate](https://jbrodovsky.github.io/regulate/) are blocks as they are, with the ports `setpoint` and `measurement`:

| Block | What it is for |
|---|---|
| `Pid` | one number at a time |
| `StateFeedback`, `Lqi` | several states at once, such as an LQR, without and with an integral |
| `SlidingMode`, `Indi` | plants whose model is only roughly known |
| `AttitudeController`, `TranslationController`, `PoseController` | attitudes and positions in space |

`Control` goes around any other `Controller`, such as one of your own.

`Schedule` looks gains up in a table. It has one input, such as the airspeed, and its output is what the table says there.

## Check the result

The example prints the final speed, the peak speed and the size of the controller struct:

```text
speed after 4 s:  79.98 rad/s
highest speed:    80.63 rad/s
size on a 64-bit computer: 200 bytes
```

![The motor follows a small step at once. For a large one, the voltage stays at the 12 V of the supply for a second, and the speed goes only 0.6 rad/s too far.](../../figures/block_diagram.svg)

With anti-windup active while the supply is saturated at 12 V, the motor settles near 80 rad/s with only 0.63 rad/s of overshoot.

## Limits

The motor and 12 V supply are simulated on the desktop. The 200-byte size is measured on a 64-bit computer and can differ on
a 32-bit microcontroller. Running on real hardware also requires checking step timing and sensor/actuator drivers.

## Next

- [Sensors and filters](sensors.md): filter a noisy gyro signal and raise an alarm when vibration grows too large.
- [Block diagram reference](../../reference/diagrams.md): rate transitions (`sample`, `hold`, `keep`) and elementary blocks.
- [Diagram](../../guides/cli/diagram.md): check multi-rate wiring without compiling.

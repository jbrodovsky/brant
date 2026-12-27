# Sensors and filters

Filter a gyro signal sitting next to an 80 Hz vibrating engine to produce a clean 100 Hz turn rate, raise an alarm when
shaking grows too large, and write a custom block that times how long the alarm stays on.

## Before you start

Complete [Controllers](control.md). You need a source checkout of Brant with Rust installed to run the example with Cargo.

## Steps

### Filter the gyro and detect shaking

A gyro sits next to an engine that shakes at 80 Hz. The controller wants a clean turn rate 100 times a second, and you want to know if the
engine shakes too much:

```rust
--8<-- "crates/brant-examples/examples/diagram_sensors.rs:diagram"
```

```mermaid
--8<-- "docs/figures/diagram_sensors.mmd"
```

One signal can feed several wires: `gyro` goes to the first filter, and also to `shaking`. The function there compares it with what came
out of the filters. `Relay` turns the alarm on above one value and off below a lower one, so it doesn't flicker.

```rust
--8<-- "crates/brant-examples/examples/diagram_sensors.rs:blocks"
```

!!! tip "Filter before `sample`"
    `last` runs at 100 Hz, and what shakes at more than 50 Hz would look like something slow to it. So `engine` and `noise` run at the full
    rate, before the wire goes through `sample`.

### A block of your own

There is no ready block that says how long something has been going on. `how_long` in the diagram is this one:

```rust
--8<-- "crates/brant-examples/examples/diagram_sensors.rs:own_block"
```

`step` gets the input and the time step, and `reset` goes back to the start. A block that refuses its input returns an error, and stays as
it was. A function is enough for whatever remembers nothing, like `distance`. Where an output doesn't depend on the input of the same
step, implement `StateBlock` instead, so that it can close a loop.

### Run the example

From 2 to 4 s, the engine shakes ten times as much as before. Run the example from the repository root:

```bash
cargo run --release -p brant-examples --example diagram_sensors
```

### Blocks for signals

| Block | What it does |
|---|---|
| `LowPass`, `SecondOrderLowPass` | take out what is fast |
| `Notch` | takes out one frequency |
| `LeadLag` | shifts the phase |
| `FilteredDerivative` | how fast a signal changes, without its noise |
| `RateLimiter` | a signal that changes no faster than this |
| `DeadZone`, `Limit` | zero near zero, and no further than this |
| `Relay`, `Switch` | on or off, and one of two signals |

## Check the result

The example prints the RMS error before and after filtering, when the alarm switches, and how long it stayed on:

```text
error while it shakes, RMS
  gyro:       0.213 rad/s
  turn_rate:  0.011 rad/s
alarm changes at 2.20 s
alarm changes at 4.59 s
it was on for 2.39 s
```

![The gyro swings by 0.3 rad/s around the truth from 2 to 4 s, and the filtered turn rate stays on it. The average of the shaking crosses 0.1 at 2.2 s and falls below 0.05 at 4.6 s.](../../figures/diagram_sensors.svg)

**Filters cost time.** Most of the 0.011 rad/s that are left are delay and not noise. Give a controller only as much filter as it needs.

## Limits

The gyro signal, 80 Hz engine vibration and ten-fold shaking window (2 to 4 s) are simulated. Every filter adds phase delay,
and downsampling without filtering above half the slower rate (50 Hz for a 100 Hz block) aliases fast vibration into slow
signals.

## Next

- [Models of the vehicle](plants.md): build a rudder servo and a boat plant model, and run a zigzag test.
- [Block diagram reference](../../reference/diagrams.md): `Block`, `StateBlock` and elementary blocks.

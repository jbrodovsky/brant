# Block diagrams

You can wire a controller together from blocks, as in Simulink. **The diagram is the flight code**: the macro `diagram!`
turns it into the lines that you would write by hand, and nothing has to be generated, exported or integrated.

It comes from the crate `brant-blocks`, which works without the autopilot, too.

## A diagram

This turns a motor at a wanted speed. The PID runs in every 20th step, and all else in each one:

```rust
--8<-- "crates/brant-examples/examples/block_diagram.rs:diagram"
```

`SpeedControl::MERMAID` is a drawing of it, which GitHub and this guide show as a picture:

```mermaid
--8<-- "docs/figures/block_diagram.mmd"
```

[`brant diagram --watch`](../tool/diagram.md) shows this picture in your browser while you write, and marks the mistakes in it.

The settings are separate from the wires. `new` takes the blocks by name:

```rust
--8<-- "crates/brant-examples/examples/block_diagram.rs:blocks"
```

## Try it out

A diagram is a block. So the test bench is another diagram, with the controller and a simulated motor in it:

```rust
--8<-- "crates/brant-examples/examples/block_diagram.rs:closed"
```

`step` runs it, and `step_with_signals` also returns what was on every wire, by the names in the diagram:

```rust
--8<-- "crates/brant-examples/examples/block_diagram.rs:signals"
```

```bash
cargo run --release -p brant-examples --example block_diagram
```

```text
speed after 4 s:  79.98 rad/s
highest speed:    80.63 rad/s
size on a 64-bit computer: 200 bytes
```

![The motor follows a small step at once. For a large one, the voltage stays at the 12 V of the supply for a second, and the speed goes only 0.6 rad/s too far.](../figures/block_diagram.svg)

## What you know from Simulink

| Simulink | Here |
|---|---|
| Inport, Outport | `input`, `output` |
| Constant | `constant`, or `parameter` for a setting |
| Sum, Gain, Saturation, Dead Zone, Relay, Switch | `Sum` and `Difference`, `Gain`, `Limit`, `DeadZone`, `Relay`, `Switch` |
| Weighted Sample Time | `TimeStep` |
| Unit Delay, Discrete-Time Integrator | `Delay`, `Integrator`, both a `state` |
| PID Controller | `Pid` of [regulate](https://jbrodovsky.github.io/regulate/), and its other controllers and filters |
| 1-D Lookup Table | `Schedule` of regulate |
| Kalman Filter | `Estimator`, with a filter of [estimate](https://jbrodovsky.github.io/estimate/) |
| MATLAB Function | a Rust function, declared with `function` |
| S-Function | a type that implements `Block` |
| Subsystem | another diagram |
| Variant or masked subsystem | a diagram with [type parameters](#any-law-in-the-same-diagram) |
| Enabled Subsystem | `Enabled` around a block or a diagram |
| Rate Transition | `hold` or `sample` on the wire |
| Bus | a struct. `a.field` picks a part of it |
| Scope, signal logging | `step_with_signals` |
| Algebraic loop | an error that names the blocks |

There is no editor to draw in, nothing reads `.slx` files, and there is no Stateflow: write a chart as a `match` in a block
of your own.

## What the compiler finds

| Mistake | The error, at the wire or at the block |
|---|---|
| a wrong unit, frame or signal | ``expected `f64`, found `bool` `` |
| a port without a wire | ``missing field `measurement` `` |
| a loop without a `state` | `algebraic loop: a -> b -> a` |
| a change of rate that isn't written down | `` `outer` runs every 5 and `inner` every 1 steps, so write `outer -> hold -> inner` `` |

Units and frames are part of the check only where the signals have them in their types, such as those of `strapdown`. The
controllers of regulate take plain numbers.

[`brant diagram`](../tool/diagram.md) finds most of the last three without compiling.

## In the autopilot

These parts of the autopilot are diagrams themselves:

| Part | What the diagram does | Its drawing |
|---|---|---|
| `PathFollower` | from a place beside a leg to a course, a height and the way that is left | `PathFollower::<L>::DIAGRAM`, the same for every law `L` |
| `PidAttitude` | from a wanted attitude to a torque | `PidAttitude::DIAGRAM` |
| `PidSteering` | from a wanted heading and speed to a torque and a thrust, for boats and rovers | `PidSteering::DIAGRAM` |
| `Multirotor` | from a point of a trajectory to an attitude and a thrust | `Multirotor::DIAGRAM` |
| `FixedWing` | from a course, an airspeed and a height to an attitude and a thrust | `FixedWing::DIAGRAM`, and `FixedWing::ENERGY_DIAGRAM` for its energy control |

This is the code of `PidAttitude` that flies:

```rust
--8<-- "crates/brant-flight/src/attitude.rs:diagram"
```

```mermaid
--8<-- "docs/figures/pid_attitude.mmd"
```

And this is that of the `Multirotor`. The wind has a diagram of its own, which stands here as one block:

```mermaid
--8<-- "docs/figures/multirotor.mmd"
```

The `FixedWing` turns with one part, and shares the power of its motor between its height and its airspeed with another. That
is the block `energy`, a diagram of its own:

```mermaid
--8<-- "docs/figures/fixed_wing.mmd"
```

The rest is plain Rust: the INS, missions, modes and failsafes. So is the last step of both aircraft, from a
torque and a thrust to the motors and the control surfaces. It has no use for the time, so a function says it all.

`Autopilot` calls these parts one after the other, and that is plain Rust, too. When a part fails, the others go on with what it said
last, and each part has a clock of its own that tells how long ago it last worked. The vehicle is also there twice, once
before and once after the attitude law. A diagram would hide that rather than show it.

## Any law in the same diagram

A diagram can have type parameters. This one follows a leg with any path law, also with
[one of your own](../flight/paths.md):

```rust
--8<-- "crates/brant-flight/src/path.rs:diagram"
```

```mermaid
--8<-- "docs/figures/path_follower.mmd"
```

## A diagram of your own in the autopilot

An `AttitudeLaw` around a diagram takes it into the autopilot. This one has the wires of `PidAttitude`, and also logs them.
`Atomic` keeps the diagram as it was if a block fails, as the
autopilot asks of every law:

```rust
--8<-- "crates/brant-examples/examples/attitude_diagram.rs:law"
```

```bash
cargo run --release -p brant-examples --example attitude_diagram
```

A simulated x500 flies with it and once more with the `PidAttitude` of the autopilot, from the same start and with the same noise:

```text
steps with the same bits for all four rotors: 5000 of 5000
distance from the line after 20 s: 0.08 m
```

![The roll rate that the diagram asks for, and the measured one, which follows it about 0.1 s later](../figures/attitude_diagram.svg)

## What to look out for

- **A `hold` repeats.** A measurement that goes through one is there again in every step, and an estimator would take it in
  each time.
- **The longest step is one in which all rates are due.** They run one after the other, and not in threads.
- **A step that fails stops halfway.** The blocks before the one that failed have made their step. `Atomic` is for where
  that matters.
- **Time is in `f64`.** Controllers with `f32` don't fit in yet.

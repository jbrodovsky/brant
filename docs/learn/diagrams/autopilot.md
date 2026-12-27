# Diagrams in the autopilot

Inspect which parts of Brant's autopilot are `diagram!` blocks, then wrap an attitude diagram of your own into `Autopilot`
and verify that it flies a simulated x500 with the same rotor commands as `PidAttitude`.

## Before you start

Complete [A whole vehicle](whole-vehicle.md). You need a source checkout of Brant with Rust installed to run the example with Cargo.

## Steps

### Parts that are diagrams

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

### Any law in the same diagram

A diagram can have type parameters. This one follows a leg with any path law, also with
[one of your own](../flight/paths.md):

```rust
--8<-- "crates/brant-flight/src/path.rs:diagram"
```

```mermaid
--8<-- "docs/figures/path_follower.mmd"
```

### Fly your own

An `AttitudeLaw` around a diagram takes it into the autopilot. This one has the wires of `PidAttitude`, and also logs them.
`Atomic` keeps the diagram as it was if a block fails, as the
autopilot asks of every law:

```rust
--8<-- "crates/brant-examples/examples/attitude_diagram.rs:law"
```

Run the example from the repository root:

```bash
cargo run --release -p brant-examples --example attitude_diagram
```

## Check the result

A simulated x500 flies with it and once more with the `PidAttitude` of the autopilot, from the same start and with the same noise:

```text
steps with the same bits for all four rotors: 5000 of 5000
distance from the line after 20 s: 0.08 m
```

![The roll rate that the diagram asks for, and the measured one, which follows it about 0.1 s later](../../figures/attitude_diagram.svg)

All 5000 steps match bit for bit across all four rotors, and the vehicle stays within 0.08 m of the line after 20 s.

## Limits

This comparison flies a simulated x500 on the same machine, not a real aircraft. Only the control and path-following parts
listed above are diagrams; navigation, missions, modes, failsafes and actuator mixing are plain Rust.

## Next

- [Parts of your own](../../guides/extending/parts.md): implement custom guidance, attitude, vehicle or estimator traits.
- [Block diagram reference](../../reference/diagrams.md): declarations, elementary blocks and compiler diagnostics.
- [When a part fails](../../concepts/failures.md): how `Autopilot` handles a part that refuses its input.

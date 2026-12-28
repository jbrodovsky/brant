# Guidance

Wire a generic line-following diagram that accepts any guidance law as a type parameter, pair it with a heading controller,
and compare three guidance laws in a cross-current.

## Before you start

Complete [Estimation](estimation.md). You need a source checkout of Brant with Rust installed to run the example with Cargo.

## Steps

### Follow a line with any guidance law

The boat should follow a line on the map. A guidance law looks at where it is beside the line, and says on which course to go:

```rust
--8<-- "crates/brant-examples/src/boat.rs:follower"
```

```mermaid
--8<-- "docs/figures/diagram_line_follower.mmd"
```

- **Any law fits.** `L` is a type parameter, and `Guide` makes a block of the law that you put there. In Simulink, this would be a variant
  subsystem.
- **A function that can fail.** `place_beside` returns a `Result`. The wire carries the place, and an error stops the step.
- **A part of a signal.** `turning.course` is one field of what `turning` says.

### Steer to that course

A proportional part turns the boat, and the gyro damps it:

```rust
--8<-- "crates/brant-examples/src/boat.rs:heading"
```

```mermaid
--8<-- "docs/figures/diagram_heading_hold.mmd"
```

### Three laws in a current

This wires both to the [simulated boat](plants.md). It has a mistake that is easy to make: a law asks for a course over the ground, and
here it is taken for a heading.

```rust
--8<-- "crates/brant-examples/examples/diagram_path_following.rs:test"
```

```mermaid
--8<-- "docs/figures/diagram_path_following.mmd"
```

Now the same diagram sails with three laws of [orientate](https://jbrodovsky.github.io/orientate/), while the water moves to the east at 0.8 m/s:

```rust
--8<-- "crates/brant-examples/examples/diagram_path_following.rs:three"
```

Run the example from the repository root:

```bash
cargo run --release -p brant-examples --example diagram_path_following
```

### Other laws

| Block | What it is for |
|---|---|
| `LineOfSight`, `IntegralLineOfSight`, `VectorField`, `PurePursuit` | lines and circles |
| `Loiter` | circles, until so many turns or so much time |
| `LeaderFollower`, `CourseLeaderFollower` | a place beside another vehicle |
| `PureProportionalNavigation` and its relatives | meeting something that moves |

`Guide` goes around any other `Guidance`: a `Sampler` that plays back a trajectory, a `Sequencer` of waypoints, or
[a law of your own](../../guides/extending/parts.md#example-a-path-law).

## Check the result

The example prints how far beside the line each law sits after 150 s in the 0.8 m/s cross-current:

```text
beside the line after 150 s
  LineOfSight:         4.15 m
  VectorField:         4.51 m
  IntegralLineOfSight: 0.14 m
```

![All three reach the line within 50 m. Two of them then stay 4 to 5 m to its right, and the one with an integral goes back to it.](../../figures/diagram_path_following.svg)

The two without an integral stay where the current pushes them. The integral learns to steer against it, and takes about 300 m for that.
[A whole vehicle](whole-vehicle.md) does better: it estimates the current and corrects the heading, and then the simplest law is enough.

## Limits

This exercise runs on a simulated boat in a constant 0.8 m/s east current and feeds the commanded course over ground directly as
a heading without drift correction.

## Next

- [A whole vehicle](whole-vehicle.md): combine navigation, guidance and heading hold into one boat autopilot.
- [Parts of your own](../../guides/extending/parts.md#example-a-path-law): write a custom path law.
- [Block diagram reference](../../reference/diagrams.md): type parameters and fallible functions.

# A whole vehicle

All of the pages before come together here. The autopilot of the boat has three blocks and one function, and each block is a diagram that
you have seen: [`Navigation`](estimation.md), [`LineFollower`](guidance.md) and [`HeadingHold`](guidance.md#steer-to-that-course).

```rust
--8<-- "crates/brant-examples/examples/diagram_whole_boat.rs:autopilot"
```

```mermaid
--8<-- "docs/figures/diagram_whole_boat.mmd"
```

`against_drift` uses the estimated velocity to point the bow into the current. So `LineOfSight` is enough here, although it stayed 4 m
beside the line [without that](guidance.md#three-laws-in-a-current).

```rust
--8<-- "crates/brant-examples/examples/diagram_whole_boat.rs:blocks"
```

## At sea

Around it goes the world: the [boat and its rudder](plants.md), and sensors with errors. The errors are an input, so the diagram itself has
no random numbers, and the same input gives the same run:

```rust
--8<-- "crates/brant-examples/examples/diagram_whole_boat.rs:sea"
```

```mermaid
--8<-- "docs/figures/diagram_at_sea.mmd"
```

Which leg comes next is a decision and not a signal, so plain Rust makes it, around the diagram:

```rust
--8<-- "crates/brant-examples/examples/diagram_whole_boat.rs:step"
```

## What it does

Three legs, a current of 0.9 m/s, and no GNSS from 100 to 130 s, while it turns onto the last leg:

```bash
cargo run --release -p brant-examples --example diagram_whole_boat
```

```text
three legs in 192 s
beside the leg, median: 0.71 m
size on a 64-bit computer: 864 bytes
```

![Seen from above: the boat follows three legs, swings out by some 10 m at each corner, and turns around the second corner without GNSS.](../figures/diagram_whole_boat.svg)

It swings out at the corners because the next leg begins only 12 m before each. It also weaves by 3 m on the first leg, until the filter
has found the current. It is one run with a simulated boat, and no real one has sailed with it.

## Onto the vehicle

`BoatAutopilot` is as large as it says above, and allocates nothing. Its functions take `sin`, `cos` and `atan2` from Rust's standard library.
Without an operating system, take them from `libm`. On a microcontroller, call `step` from a timer, with what the sensors say:

- **Every step should take the time that it says.** `Navigation` has models for 0.1 s, so the timer has to run at 10 Hz.
- **The longest step is one in which all rates are due.** They run one after the other, and not in threads. Measure that one.
- **An error is yours to handle.** `step` says which block refused its input, and the rudder needs a setting all the same, such as the last
  one. The [autopilot](autopilot.md) of Brant does this for you, and has missions and failsafes, too.

[Firmware and messages](../guides/extending/firmware.md) shows how a program on a board runs the autopilot.

# Design decisions

The architectural choices you will notice when using or extending Brant, and why they were made. Many are from
strapdown's
[design document](https://github.com/jbrodovsky/strapdown-rs/blob/main/docs/superpowers/specs/2026-12-21-strapdown-v2-design.md),
because the autopilot was part of strapdown until December 2026.

## Explanation

### Core choices

| Decision | Why |
|---|---|
| **One plain function for a step, without threads, a clock or I/O** | the same code runs in the simulator, on an emulated chip and in a firmware, and gives the same digits |
| **Parts are type parameters** | a swap is one line and costs nothing while the program runs, and a law for the wrong kind of vehicle doesn't compile |
| **[A step never fails](failures.md)** | an aircraft needs its actuators set whatever happens |
| **[A clock calls the step](failures.md#why-a-clock-drives-the-step), not the IMU** | if the IMU falls silent, nobody would notice |
| **[Only one source of positions leads](position-sources.md#which-source-goes-first)** | an estimator that uses two can't tell which of them is wrong |
| **You rank the sources, not their stated accuracy** | a receiver that is being deceived also says that it is good |
| **No estimator runs before arming** | one that stands for long grows sure of what nothing has measured |
| **[The second computer asks, and the vehicle decides](../guides/extending/firmware.md#with-a-second-computer)** | the vehicle flies on if the other computer falls silent |
| **[A multirotor gives up its heading first](multirotor.md#saturation-and-heading-priority)** | it flies well with its nose in any direction, but not upside down |
| **[A fixed-wing keeps its airspeed first](fixed-wing.md#height-and-airspeed-to-pitch-and-thrust)** | the wing carries it, and the surfaces turn it, only as long as it is fast enough |
| **[A block diagram is the code](../learn/diagrams/index.md)** | nothing has to be generated, exported or integrated |
| **General mathematics in other crates** | filters, controllers and guidance laws are of use without a vehicle |

### Not in Brant

- **A graphical editor for diagrams.** A diagram is written as code, and drawn from it.
- **Every setting as a parameter for a ground station.** Only those of `[guidance]` are, and they can be set only while the
  vehicle is disarmed. The others are in the config.
- **ROS.** Brant needs none. Maps are saved in files that ROS tools can read.
- **Dependencies under the GPL, LGPL or AGPL.** Brant itself is under MIT or Apache-2.0, as you like.

## Limits

These decisions have been exercised in simulation and on an emulated Cortex-M7, not on real flight hardware. Because
Brant is pre-release, crate interfaces and configuration formats can still change.

## Related pages

- [How the parts fit](parts.md): the loop, traits and crate layout that carry out these choices.
- [When a part fails](failures.md): failure semantics for a step that never fails.
- [Handle timing and driver failures](../guides/extending/failures.md): how to call `step` from a clock and report gaps from a driver.
- [Getting started](../learn/getting-started.md): try the simulator and swap a part.

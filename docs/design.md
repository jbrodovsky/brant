# Design decisions

These are the decisions that you will notice, with their reasons. Many are from strapdown's
[design document](https://github.com/jbrodovsky/strapdown-rs/blob/v2/docs/superpowers/specs/2026-12-21-strapdown-v2-design.md),
because the autopilot was part of strapdown until December 2026.

| Decision | Why |
|---|---|
| **One plain function for a step, without threads, a clock or I/O** | the same code runs in the simulator, on an emulated chip and in a firmware, and gives the same digits |
| **Parts are type parameters** | a swap is one line and costs nothing while the program runs, and a law for the wrong kind of vehicle doesn't compile |
| **[A step never fails](concepts/failures.md)** | an aircraft needs its actuators set whatever happens |
| **[A clock calls the step](concepts/failures.md#call-step-from-a-clock), not the IMU** | if the IMU falls silent, nobody would notice |
| **[Only one source of positions leads](concepts/position-sources.md#which-source-goes-first)** | an estimator that uses two can't tell which of them is wrong |
| **You rank the sources, not their stated accuracy** | a receiver that is being deceived also says that it is good |
| **No estimator runs before arming** | one that stands for long grows sure of what nothing has measured |
| **[The second computer asks, and the vehicle decides](guides/extending/firmware.md#with-a-second-computer)** | the vehicle flies on if the other computer falls silent |
| **[A multirotor gives up its heading first](concepts/multirotor.md#saturation-and-heading-priority)** | it flies well with its nose in any direction, but not upside down |
| **[A fixed-wing keeps its airspeed first](concepts/fixed-wing.md#height-and-airspeed-to-pitch-and-thrust)** | the wing carries it, and the surfaces turn it, only as long as it is fast enough |
| **[A block diagram is the code](learn/diagrams/index.md)** | nothing has to be generated, exported or integrated |
| **General mathematics in other crates** | filters, controllers and guidance laws are of use without a vehicle |

## Not in Brant

- **A graphical editor for diagrams.** A diagram is written as code, and drawn from it.
- **Parameters that a ground station can set.** The settings are in the config.
- **ROS.** Brant needs none. Maps are saved in files that ROS tools can read.
- **Dependencies under the GPL, LGPL or AGPL.** Brant itself is under MIT or Apache-2.0, as you like.

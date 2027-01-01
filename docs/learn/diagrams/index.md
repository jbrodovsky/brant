# Block diagrams

If you think in block diagrams, you can write one down and fly it. **The diagram is the flight code**: the macro `diagram!` turns
blocks and wires into the lines that you would write by hand. Nothing has to be generated, exported or integrated.

This is a whole autopilot for a boat. It finds its place, follows a line on the map and turns the rudder:

```mermaid
--8<-- "docs/figures/diagram_whole_boat.mmd"
```

That drawing comes from the code, so the two always agree. By the end of this course, you will have wired it together yourself.

[`brant diagram --watch`](../../guides/cli/diagram.md) shows such a drawing in your browser while you write, and marks the mistakes in it.

## The way there

You need little Rust for this. Follow the pages in order; each has a diagram as code, its drawing, and a plot of what it does.
Start with [A first loop](first-loop.md), and keep the [Block diagram reference](../../reference/diagrams.md) handy for declarations,
blocks and compiler errors.

| Page | What you build | New on this page |
|---|---|---|
| [**A first loop**](first-loop.md) | a turn to a heading, from three blocks | wires, loops, how to run and log a diagram |
| [**Controllers**](control.md) | a motor's speed, with a supply that has a limit | two rates, PID and anti-windup, a test bench |
| [**Sensors and filters**](sensors.md) | a clean turn rate from a gyro next to an engine | filters, functions, an alarm |
| [**Models of the vehicle**](plants.md) | a rudder and a boat, and a zigzag test for them | a plant of your own, diagrams in diagrams |
| [**Estimation**](estimation.md) | the position and the current, also without GNSS | a Kalman filter, measurements that come now and then |
| [**Guidance**](guidance.md) | a line on the map, with three laws | functions that can fail, type parameters |
| [**A whole vehicle**](whole-vehicle.md) | all of it, at sea | from sensors to rudder, in one diagram |
| [**In the autopilot**](autopilot.md) | an attitude diagram in Brant's autopilot | which parts of Brant are diagrams, and how to fly yours |

For a lookup of every declaration, elementary block, Simulink equivalent and compiler error, see the
[Block diagram reference](../../reference/diagrams.md).

## In a project of your own

It all comes from the module `blocks` of the crate `brant`. You can use it without the autopilot, on a microcontroller as on a desktop: it
needs no operating system and allocates no memory, and what you don't use doesn't get into your program. It isn't on crates.io yet, so take
it from the repository:

```toml
[dependencies]
brant = { git = "https://github.com/jbrodovsky/brant" }
```

The blocks of three other libraries are in it, and `brant` passes these on, so you need no other crate:

| Library | Blocks |
|---|---|
| `brant::regulate` | controllers, filters and plants of [regulate](https://jbrodovsky.github.io/regulate/) |
| `brant::orientate` | guidance laws of [orientate](https://jbrodovsky.github.io/orientate/) |
| `brant::strapdown::estimate` | Kalman filters and the others of [estimate](https://jbrodovsky.github.io/estimate/) |

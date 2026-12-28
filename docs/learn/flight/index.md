# Flight

An autopilot turns "fly along this line" into settings for motors and surfaces, several times a second. Brant does
it in steps, each with a part of its own:

```text
leg --path law--> setpoint --vehicle--> attitude and thrust --attitude law--> torque --vehicle--> actuators
        ^                       ^                                 ^
        '---------------- the navigation's solution --------------'
```

| Step | Part | Where to learn it |
|---|---|---|
| Where to go: a course, a speed and a height | `PathFollower` with a `CourseLaw` | [Path following](paths.md) |
| How to lean for that, and with how much thrust | `Vehicle` | [Multirotor](multirotor.md), [Fixed-wing](fixed-wing.md) |
| Which torque turns it there | `AttitudeLaw` | [Flight settings](../../reference/flight-settings.md#attitude-and-steering-laws) |
| Which actuators give that torque | `Vehicle` | [Multirotor](multirotor.md), [Fixed-wing](fixed-wing.md) |
| Which leg comes next, and what to do when something fails | `Commander` | [Missions and failsafes](../../concepts/missions.md) |

That is an aircraft. A boat or a rover takes a heading and a speed instead of an attitude and a thrust, and
[goes through the same steps](../../guides/extending/parts.md#vehicles-that-dont-fly). For a small robot, there are
[all parts](wheels.md), and it needs neither GNSS nor an IMU. So there are for a [boat](boats.md) with two propellers.

Two attitude laws are included. `AttitudeController`, from `regulate`, works on the rotation itself and knows the inertia.
`PidAttitude` has a PID for each axis, and cancels a steady torque over time. Both turn the shortest way. If the actuators
can't give the whole torque, the law hears about it, so that its integral doesn't run on.

## Tutorial order

Work through the tutorials in order, or jump to the vehicle you are building:

1. [Path following](paths.md): follow lines and orbits with a `PathFollower`.
2. [Multirotor](multirotor.md): fly a simulated quadrotor along lines and an orbit.
3. [Fixed-wing](fixed-wing.md): launch, orbit and land a fixed-wing aircraft through a GNSS outage.
4. [Robots on wheels](wheels.md): compare five sensor sets on a track and run an outdoor rover mission.
5. [Boats](boats.md): sail a two-propeller boat through a mission in a current.
6. [Many vehicles](many.md): run independent vehicles in one process and across threads.

For how a `Commander` runs a whole mission and reacts to faults, see [Missions and failsafes](../../concepts/missions.md).
For preset vehicle modules and Rust-API settings, see [Flight settings](../../reference/flight-settings.md).

## Example

From a source checkout with Rust installed, run the `autopilot` example:

```bash
cargo run --release -p brant-examples --example autopilot
```

It builds an autopilot for the simulated x500, a quadrotor of 2 kg, from its parts:

```rust
--8<-- "crates/brant-examples/examples/autopilot.rs:parts"
```

The program gives it a line and then an orbit, in a wind of 5 m/s:

```rust
--8<-- "crates/brant-examples/examples/autopilot.rs:loop"
```

```text
20.6 s: at the end of the line, 100.4 m north, -0.1 m east, 160.5 m high
58.3 s: at the end of the orbit, 100.3 m north, -0.0 m east, 159.5 m high
```

![A line to the north and a circle to the right. The flown track stays within about a metre of both.](../../figures/autopilot.svg)

The autopilot never sees the true state. It flies on what its own `Ins` makes of simulated sensors with noise.

!!! warning "Call `step` from a clock"
    Not only when an IMU sample comes. If the IMU falls silent and nothing calls `step`, nobody notices, and an x500 turns
    over within a tenth of a second.

## Next

- [Path following](paths.md): start with how legs and path laws work.
- [Fly](../../guides/cli/fly.md): run simulated flights from a config file without writing Rust.
- [Flight settings](../../reference/flight-settings.md): look up preset vehicle modules and API settings.

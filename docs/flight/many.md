# Many vehicles

A `Commander` is a plain value. It has no thread, no clock and no global state, so one process can fly as many vehicles as its processor
can carry. No vehicle needs a process of its own.

This is a simulated x500 with its autopilot:

```rust
--8<-- "crates/brant-examples/src/fleet.rs:vehicle"
```

It goes on by one sample of its IMU at a time, and only if you say so:

```rust
--8<-- "crates/brant-examples/src/fleet.rs:step"
```

## Two at once

Whoever plans for the vehicles is outside of the autopilot. It looks at the status of each one, gives it a mission and asks it to arm. **The
vehicle decides itself whether it does that.** Here, nobody may enter the strip from 40 m to 60 m east. The second vehicle starts
20 m east, and its first mission would lead 50 m further:

```rust
--8<-- "crates/brant-examples/examples/many_vehicles.rs:two"
```

```bash
cargo run --release -p brant-examples --example many_vehicles
```

```text
vehicle 2 refuses: item 2 of the mission leads across fence 1
 30 s: vehicle 1 is on its mission,  3.3 m north and  0.6 m east
 30 s: vehicle 2 is taking off,  0.9 m north and 20.4 m east
 40 s: vehicle 1 is returning, 50.4 m north and  0.1 m east
 40 s: vehicle 2 is on its mission, 46.0 m north and 29.8 m east
 50 s: vehicle 1 is returning,  2.2 m north and  0.4 m east
 50 s: vehicle 2 is returning,  9.0 m north and 22.7 m east
 60 s: vehicle 1 is landing,  0.4 m north and -0.2 m east
 60 s: vehicle 2 is landing, -0.8 m north and 19.9 m east
 70 s: vehicle 1 is disarmed,  0.2 m north and -0.3 m east
 70 s: vehicle 2 is disarmed, -0.3 m north and 20.4 m east
```

A mission counts from where its vehicle starts, and the fences stay in their place on the Earth.

## On many threads

The vehicles share nothing, so each thread can take some of them:

```rust
--8<-- "crates/brant-examples/src/fleet.rs:advance"
```

**The number of threads changes nothing but the time.** A test flies five vehicles on 1, 2, 3 and 16 threads, and all that can be told
of them is the same to the last digit.

With a number, the example flies so many vehicles for a minute, and says how fast that was:

```bash
cargo run --release -p brant-examples --example many_vehicles 50
```

```text
50 vehicles, 60 s: 10.2 s on 4 threads, 6 times as fast as real time
```

That is with an INS of 19 states in each vehicle and an IMU at 250 Hz, on a small virtual machine in the cloud.

## What is missing

- **They don't see each other.** Each has a world of its own, and nothing notices if two are in the same place.
- **A new mission has to wait until the vehicle is down.** In the air, it can be asked to hold, to go on, to return and to land.

# Many vehicles

Run multiple independent `Commander` instances in one process and across threads, and verify that thread count changes
only runtime, not the flight.

## Before you start

Have a source checkout with Rust installed and read [Flight](index.md) and
[Missions and failsafes](../../concepts/missions.md).

## Steps

### Build a simulated vehicle

A `Commander` is a plain value with no thread, no clock and no global state, so one process can fly as many vehicles as
its processor can carry. This is a simulated x500 with its autopilot:

```rust
--8<-- "crates/brant-examples/src/fleet.rs:vehicle"
```

It advances by one IMU sample at a time, and only when you call it:

```rust
--8<-- "crates/brant-examples/src/fleet.rs:step"
```

### Fly two at once

Whoever plans for the vehicles is outside the autopilot. It reads each vehicle's status, gives it a mission and asks it
to arm; **the vehicle decides itself whether it accepts**. Here, nobody may enter the strip from 40 m to 60 m east. The
second vehicle starts 20 m east, and its first mission would lead 50 m further:

```rust
--8<-- "crates/brant-examples/examples/many_vehicles.rs:two"
```

Run the two-vehicle example:

```bash
cargo run --release -p brant-examples --example many_vehicles
```

### Run on many threads

The vehicles share nothing, so each thread can advance a slice of them:

```rust
--8<-- "crates/brant-examples/src/fleet.rs:advance"
```

Pass a vehicle count to fly that many vehicles for a minute and report throughput:

```bash
cargo run --release -p brant-examples --example many_vehicles 50
```

## Check the result

In the two-vehicle run, vehicle 2 refuses the mission that crosses fence 1, accepts the second mission, and both vehicles
fly and land:

```text
vehicle 2 refuses: item 2 of the mission leads across fence 1
 30 s: vehicle 1 is on its mission,  8.7 m north and  0.6 m east
 30 s: vehicle 2 is on its mission,  7.2 m north and 21.9 m east
 40 s: vehicle 1 is returning, 47.4 m north and  0.1 m east
 40 s: vehicle 2 is returning, 49.1 m north and 30.3 m east
 50 s: vehicle 1 is landing,  0.7 m north and  0.4 m east
 50 s: vehicle 2 is returning,  0.5 m north and 20.9 m east
 60 s: vehicle 1 is landing,  0.4 m north and -0.2 m east
 60 s: vehicle 2 is landing, -0.9 m north and 19.9 m east
 70 s: vehicle 1 is disarmed,  0.3 m north and -0.2 m east
 70 s: vehicle 2 is disarmed, -0.5 m north and 20.5 m east
```

A mission counts from where its vehicle starts, while fences stay fixed on the Earth.

With 50 vehicles, the benchmark reports wall-clock time:

```text
50 vehicles, 60 s: 10.2 s on 4 threads, 6 times as fast as real time
```

That timing is with a 19-state INS in each vehicle and an IMU at 250 Hz, on a small virtual machine in the cloud.
**The number of threads changes nothing but the time:** a test flies five vehicles on 1, 2, 3 and 16 threads and checks
that all reported outputs match to the last digit.

## Limits

- **They don't see each other.** Each vehicle has a world of its own, and nothing notices if two occupy the same place.
- **A new mission has to wait until the vehicle is down.** In the air, it can be asked to hold, to go on, to return and
  to land.
- The flights and timing measurements above are simulated only.

## Next

- [Missions and failsafes](../../concepts/missions.md): mission lifecycle, requests and geofences.
- [Firmware and messages](../../guides/extending/firmware.md): sending missions and requests from a companion computer.
- [Rooms](../rooms/index.md): map, localize and drive a robot with a 2D lidar.

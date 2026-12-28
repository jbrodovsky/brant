# Rooms and a lidar

A robot that maps a building needs something to see. `brant-world` has rooms, seen from above, and a small robot on two wheels whose
2D lidar looks at their walls. In this exercise you drive the simulated robot through an office and inspect the lidar scans it produces.

## Before you start

Use a source checkout of Brant with Rust and Cargo installed (`cargo run --release -p brant-examples`). No hardware or external data is
needed. To use a real lidar instead of the simulator, see [Drivers](../../guides/extending/drivers.md).

## Steps

### Choose a floor plan

Drive the simulated robot along a plan's waypoints:

```rust
--8<-- "crates/brant-examples/examples/rooms.rs:drive"
```

Four floor plans come with `brant-world`. Each has a `way` that shows a robot all of it:

| Plan | What it is good for |
|---|---|
| `FloorPlan::office()` | six rooms with furniture along a corridor, 16 by 11 m |
| `FloorPlan::corridor()` | 40 m with smooth walls. In the middle, nothing that the lidar sees tells how far the robot has come |
| `FloorPlan::ring()` | a corridor of 44 m that ends where it begins |
| `FloorPlan::floor()` | corridors around two blocks, 40 by 24 m |

`FloorPlan::load` reads your own from a TOML file with the corners of the walls, in metres north and east of a point of your choice:

```toml
--8<-- "crates/brant-world/plans/corridor.toml"
```

To use a real lidar, see [Drivers](../../guides/extending/drivers.md).

### The robot

`LidarRobot` drives as it is told and hands over what its sensors saw: scans, and the odometry of its wheels. The wheels were
measured a little wrong, by about 0.5% in distance and 1% in turns, so odometry alone drifts.

`drive_to` steers by where the robot truly is. `go` and `steer` are for steering of your own. It drives on through a wall unless you
stop it, and `is_at_a_wall` tells you.

### The lidar

`LidarConfig::small()` is the kind that small robots have: 360 beams ten times a second, up to 12 m. Its numbers are round ones, and
not those of one datasheet. You can change each: the noise, how many returns are missing, the smallest and the largest range, where
it sits on the robot, which way it turns, and how late a scan comes.

**Each beam goes out from where the robot is at that moment**, so the scan of a robot that moves is smeared, as a real one is. A
`LaserScan` has the time of each beam, which is what one needs to straighten it.

For a robot of your own, `Lidar::observe` takes its pose after each step of the simulation, and `next_scan` hands over the scans.

### Run the example

Run the `rooms` example from the repository root:

```bash
cargo run --release -p brant-examples --example rooms
```

## Check the result

The example prints how many scans it collected, how many beams returned and how close the robot's centre came to a wall:

```text
1320 scans in 132 s
98.3% of the beams came back
its middle was never nearer to a wall than 0.46 m
```

![An office with the way of a robot through it, and two scans. The one at the start lies on the walls, and the one during a turn is turned away from them](../../figures/rooms.svg)

The points of each scan are drawn as if the robot had stood still during it. At the start it did, and they lie on the walls. While it
turns, the end of the scan is several degrees off.

**The same seed gives the same scans, bit for bit**, and one more wall changes only the beams that meet it.

## Limits

- **No height.** Everything is seen from above; a real lidar looks over a low box and under a table.
- **No optical materials.** Glass, mirrors, and walls that a beam only grazes are not modelled. Instead, a set part of all returns is missing at random.
- **Zero-width beams.** A real beam that meets an edge gives a range between the two sides.
- **No wheel slip.** Wheel errors come from scale calibration mismatch, not slipping.
- **Simulated sensor numbers.** `LidarConfig::small()` uses round numbers rather than a specific hardware datasheet.

## Next

- [Maps](maps.md): turn scans with known poses into an occupancy grid.
- [Drive](../../guides/cli/drive.md): run mapping and goal-driving from the command line.
- [Drivers](../../guides/extending/drivers.md): connect a real lidar instead of `brant-world`.
- [How the parts fit](../../concepts/parts.md): see how `brant-world`, `brant-map` and `brant-route` relate.

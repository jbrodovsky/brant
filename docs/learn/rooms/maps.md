# Maps

`brant::map` makes maps from the scans of a 2D lidar. It comes with the feature `map` of `brant`. It runs on a Linux computer, beside the autopilot or without one. The autopilot
never waits for it. In this exercise you build an occupancy grid from scans whose poses are known and save it as a map file.

## Before you start

Use a source checkout of Brant with Rust and Cargo installed. Complete [Rooms and a lidar](index.md) first.

## Steps

### Place scans into an occupancy grid

If something knows where the robot is, such as motion capture, a map is a matter of putting the scans in their places:

```rust
--8<-- "crates/brant-examples/examples/mapping.rs:map"
```

`robot.pose_at` asks the simulator here. On a real robot, ask your estimator.

- **`ScanPoints::straighten`** takes out how the robot moved while the lidar turned. A small lidar needs 0.1 s for a turn, in which a
  robot that turns with 1 rad/s turns by 6°.
- **`OccupancyGrid`** counts votes for each cell: a beam that ends there says that it is taken, and one that goes through says that it
  is free. It grows with the building.

### Run the example

Run the `mapping` example from the repository root:

```bash
cargo run --release -p brant-examples --example mapping
```

### Save the map

Write the grid to disk so other tools or a [`Localizer`](localize.md) can read it:

```rust
--8<-- "crates/brant-examples/examples/mapping.rs:save"
```

This writes `office.yaml` and `office.pgm`, which ROS tools and image editors can read. North is up in the image.

## Check the result

The example prints how many cells were marked free and occupied after driving through the office:

```text
after 132 s, the map has
 60164 cells that are free
  4360 cells that are taken
```

![The map of a simulated office lies on the walls of its plan.](../../figures/mapping.svg)

Cells have 5 cm. Every taken one lies less than that from a wall of the plan. Where a wall has none, the robot never saw it.

## Limits

- **The map is as good as the poses.** With poses that drift, walls get double. If nothing knows where the robot is, use a
  [`Mapper`](slam.md).
- **Something that has gone fades** once beams go through where it was: the default settings need 15 scans at most. A beam that
  doesn't come back says nothing, so in a hall that is longer than the lidar reaches, it stays until the robot is nearer.
- **Glass and black things** don't send beams back, so they are missing from the map.

## Next

- [Mapping an unknown building](slam.md): build a map when nothing tells the robot where it is.
- [Mapping and loop closure](../../concepts/mapping.md): how scan matching, loop closure and the local frame work.
- [Drive](../../guides/cli/drive.md): map and drive from the command line.

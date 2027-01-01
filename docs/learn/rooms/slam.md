# Mapping a building it doesn't know

`Mapper` makes a map while the robot drives through a building for the first time, and says where the robot is on it. This is SLAM:
simultaneous localization and mapping. In this exercise you feed scans and wheel odometry to `Mapper` on a simulated 24 m by 40 m floor
and compare its pose error against wheel odometry alone.

## Before you start

Use a source checkout of Brant with Rust and Cargo installed. Complete [Maps](maps.md) first.

## Steps

### Give it scans and a source of motion

Pass each lidar scan and wheel-odometry history to `Mapper`:

```rust
--8<-- "crates/brant-examples/examples/slam.rs:slam"
--8<-- "crates/brant-examples/examples/slam.rs:slam-end"
```

`mapper.map()` is the map as far as it goes, and `mapper.pose()` is where the robot is on it.

When the robot closes a loop, the map changes and `mapper.corrections()` goes up; plan anew when it does. To keep an autopilot from
jerking on a map correction, let it steer in the wheel frame and bring each goal into those axes with `mapper.from_map(&goal)` after
each scan. See [Mapping and loop closure](../../concepts/mapping.md) for why this works.

### Run the example

Run the `slam` example from the repository root:

```bash
cargo run --release -p brant-examples --example slam
```

## Check the result

The example prints the worst and final position errors in centimetres for wheel odometry alone, scan matching without loop closure, and
full loop closure:

```text
279 m in 569 s
How far off it was, in centimetres:
                           worst     end
                  wheels   359.7   230.8
        wheels and scans    14.5    12.9
       with closed loops     7.5     2.7
the map was corrected 3 times, with 361 loops
```

This is one run on a simulated floor of 24 m by 40 m, whose corridors are mostly bare.

![The map of the floor, and how far off the robot's pose on it was.](../../figures/slam.svg)

With loop closure, the map aligns with the floor walls and pose error stays within 7.5 cm at worst (2.7 cm at the end), compared to
359.7 cm at worst on wheel odometry alone.

## Limits

- **Drive in loops.** Without coming back to a place, the error grows with the way.
- **Bare corridors that are longer than the lidar reaches** are as long as the wheels say.
- **Rooms that look alike** stay apart as long as the robot sees walls on its way from one to the next. After a long way without any, it may leave
  a loop open, or [take a new place for an old one](../../concepts/mapping.md#limits).
- **It keeps every scan** that it needs for the map, so memory grows with the way.
  [Going on with a saved map](saved-map.md) says how to take out what is double.
- **One flat floor.** Ramps and stairs bend the map.

## Next

- [Finding itself on a saved map](localize.md): localize a robot on a map it already built.
- [Mapping and loop closure](../../concepts/mapping.md): how scan matching, loop closure and local-frame steering work.
- [Drive](../../guides/cli/drive.md): map and drive in one command with `brant drive`.

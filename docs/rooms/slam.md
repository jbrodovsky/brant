# Mapping a building it doesn't know

`Mapper` makes a map while the robot drives through a building for the first time, and says where the robot is on it. This is SLAM:
simultaneous localization and mapping.

```bash
cargo run --release -p brant-examples --example slam
```

```text
279 m in 569 s
How far off it was, in centimetres:
                           worst     end
                  wheels   359.7   230.8
        wheels and scans    19.1     2.8
       with closed loops     5.3     1.3
the map was corrected 4 times, with 360 loops
```

This is one run on a simulated floor of 24 m by 40 m, whose corridors are mostly bare.

![The map of the floor, and how far off the robot's pose on it was.](../figures/slam.svg)

## Give it scans and a source of motion

```rust
--8<-- "crates/brant-examples/examples/slam.rs:slam"
--8<-- "crates/brant-examples/examples/slam.rs:slam-end"
```

`mapper.map()` is the map as far as it goes, and `mapper.pose()` is where the robot is on it.

From scan to scan it lays each scan on an earlier one, so it drifts much less than the wheels. In a long bare corridor the walls don't
show how far the robot went. There it goes by the wheels.

## Closing loops

When the robot comes back to where it was before, it recognizes the walls, and spreads the error that has built up over the whole
way. So the map changes then, and `mapper.corrections()` goes up. Plan anew when it does.

A place that only looks like an earlier one must not bend the map. So a match counts only if it is clearly the best one, if the robot
can have got there, and if several in a row agree. If later ones contradict it, it is taken back.

## The autopilot sees no jump

A corrected map moves the robot's pose on it at once. An autopilot that steered by that would jerk. So let it steer by the wheels, whose
axes drift slowly but never jump, and bring each goal into them with `mapper.from_map(&goal)`. Ask again after each scan.

## What to look out for

- **Drive in loops.** Without coming back to a place, the error grows with the way.
- **Bare corridors that are longer than the lidar reaches** are as long as the wheels say.
- **It keeps every scan** that it needs for the map, so memory grows with the way.
- **One flat floor.** Ramps and stairs bend the map.

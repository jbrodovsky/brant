# Driving to a goal

`brant-route` brings a robot to a place on a map. It finds the way, drives around things that aren't on the map, and says so when it
can't get there.

```bash
cargo run --release -p brant-examples --example driving
```

```text
mapped the office in 132 s
 133 s: arrived, 4 cm from the goal, touched nothing
 154 s: arrived, 4 cm from the goal, touched nothing
 177 s: arrived, 3 cm from the goal, touched nothing
 191 s: arrived, 6 cm from the goal, touched nothing
 209 s: arrived, 5 cm from the goal, touched nothing
 232 s: arrived, 5 cm from the goal, touched nothing
```

![A robot drives from room to room of the office, and around two boxes that were put there after it made its map.](../figures/driving.svg)

First somebody steers the robot through the office once, and it [makes a map](slam.md). Then it drives to all six rooms by that map.
Nothing tells it where it is but its wheels and its lidar.

## A guide needs a map and a radius

```rust
--8<-- "crates/brant-examples/examples/driving.rs:guide"
```

Tell it where to go with `go_to`, and ask it after each scan what the wheels should do:

```rust
--8<-- "crates/brant-examples/examples/driving.rs:drive"
```

`eyes.see` gives what a sensor saw to the wheels' estimator or to the `Mapper`, as on [the page before](slam.md).

| `Progress` | What it means |
|---|---|
| `Driving` | The robot is on its way, with these speeds |
| `Waiting` | Something is in the way. It goes on by itself |
| `Arrived` | It is there, and points where it should |
| `GaveUp` | It hasn't come nearer for ten seconds. The reason says whether there is no way, or something blocks it |

`GuideConfig` says what the robot is like: its speeds, how fast it can stop, and how much room it wants. **Measure `braking` on your
floor.** The robot counts on it to stop in time.

## What to look out for

- **It isn't a safety device.** It knows what the lidar sees, at the height of the lidar: no table tops, stairs or glass.
  A [`CollisionGuard`](guard.md) checks its commands once more before they reach the motors.
- **It doesn't expect things to move.** It stops for whatever is in front of it, but not for something that comes towards it.
- **It is for round robots that can turn on the spot.** For another shape, take the radius of the circle around it.
- **A step takes longer when it plans.** Twice a second, it looks at the whole map, which takes longer for a larger one.

## How it works

The time to the goal spreads over the map like a wave that is slow where there is little room (the fast marching method,
[Sethian, 1996](https://doi.org/10.1073/pnas.93.4.1591)). So the robot knows the fastest way from everywhere, and leaving the way costs
nothing.

For each scan, it tries some 150 short arcs that it can drive from its present speed. It leaves out those on which it couldn't stop
before the next obstacle, and takes the one that ends nearest to the goal by that map of times (the dynamic window approach,
[Fox and others, 1997](https://doi.org/10.1109/100.580977)). Nothing is random, so the same scans give the same drive.

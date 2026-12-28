# A path for a car

A car can't turn on the spot. `CarPlanner` finds a path that it can drive, forward and in reverse, around everything on the map. In this
exercise you plan a parallel-parking manoeuvre and follow its legs with `orientate`.

## Before you start

Use a source checkout of Brant with Rust and Cargo installed. Complete [Driving to a goal](driving.md) first.

## Steps

### Plan

A car is a shape around the middle of its rear axle, and the smallest circle that this middle can drive:

```rust
--8<-- "crates/brant-examples/examples/parking.rs:plan"
```

**Give it a larger circle than the car needs.** Otherwise the wheels are at their stop on every curve, and the car can't steer back when it is
off the path. This one can turn at 80 cm, and plans with 90.

| `RouteError` | What it means |
|---|---|
| `StartTaken`, `GoalTaken` | The car doesn't fit there |
| `NoWay` | It has looked at everything that it can reach |
| `TooHard` | It has found nothing after `most_tries`. There may be a path, but it would take longer |

`most_tries` sets how long an answer takes at most. In the office of [Driving to a goal](driving.md), the 100 000 of the default took 3 s on a
2.1 GHz Xeon. The paths between its rooms took 2 s or less.

`with_layers` keeps the car out of [closed parts, and makes slow ones less attractive](driving.md#closed-parts-slow-parts-and-robots-that-arent-round).

### Follow

A `CarPath` is plain data: legs, forward and in reverse by turns, and each a list of lines and arcs. Each of these is a `Path` for the laws of
`orientate`:

```rust
--8<-- "crates/brant-examples/examples/parking.rs:follow"
```

The same law works in reverse, because a path says which way the car moves and not where it points.

### Run the example

Run the `parking` example from the repository root:

```bash
cargo run --release -p brant-examples --example parking
```

## Check the result

The example prints the length and direction of each leg and the final parking error:

```text
2.69 m forward
0.88 m in reverse
0.18 m forward
0.18 m in reverse
parked 1 mm off, touched nothing
```

![A car drives past a gap between two parked cars, backs into it, and straightens up](../../figures/parking.svg)

The car drives past the gap between the two parked cars, backs into it, and makes two short adjustments to end 1 mm from the target pose
without touching either obstacle.

## Limits

- **Nothing watches the way.** The planner knows the map alone. Keep something between the law and the wheels that stops for what the lidar
  sees.
- **The steering jumps between a line and an arc.** A real one takes time for that. Drive slowly, or stop there.
- **It never gets closer to anything than `room`, by the map.** If it starts closer than that, it may stay as close until it is away from there.
- **It only plans.** There is no simulated car with a lidar yet, and none of this has run on a real one.

## Next

- [Stopping before a collision](guard.md): place a last-line safety check between commands and motors.
- [Car paths](../../concepts/car-paths.md): how hybrid A*, Dubins curves and path shortening work.
- [Drive](../../guides/cli/drive.md): run the command-line room simulator.

# Stopping before a collision

A planner can have a mistake in it, and one that a neural network makes up can ask for anything. `CollisionGuard` is the last check before
the motors: it lets a command through only if the robot can still stop in time after it. In this exercise you put `CollisionGuard` between a
broken planner and the wheels and verify that the robot stops before every wall.

## Before you start

Use a source checkout of Brant with Rust and Cargo installed. Complete [Driving to a goal](driving.md) first.

## Steps

### Put it before the motors

It needs a lidar and what the wheels say, and no map, position or estimate. So a mistake in one of those doesn't end in a wall.

```rust
--8<-- "crates/brant-examples/examples/collision_guard.rs:guard"
```

Give it what the sensors say:

```rust
--8<-- "crates/brant-examples/examples/collision_guard.rs:sensors"
```

And give the motors what it makes of each command, at least every tenth of a second:

```rust
--8<-- "crates/brant-examples/examples/collision_guard.rs:check"
```

`speeds` is for the motors, and `reason` says why they aren't what the planner wanted:

| `GuardReason` | What it means |
|---|---|
| `Slowed` | The robot drives the same arc, but slower |
| `Blocked` | It stops, because something is too near on that arc. Another arc, or a turn on the spot, may still be free |
| `LidarQuiet`, `WheelsQuiet` | It stops, because it has heard nothing from that sensor for 0.35 s |
| `NotANumber` | It stops, because the planner asked for a speed that isn't a number |

It is in `brant-flight`, needs no heap, and takes about the same time for each command, so it can run on the microcontroller.
[`brant drive`](../../guides/cli/drive.md) has it between its own planner and the wheels, too.

### Set it up for your robot

| Setting | What to give |
|---|---|
| `shape` | `Round`, or `Box` with how far each side is from the middle of the driven wheels |
| `lidar` | Where the lidar sits on the robot |
| `smallest_range` | What the lidar's datasheet says. It sees nothing nearer than that |
| `braking`, `turn_braking` | **Measure them on your floor**, and give less. The guard counts on them |
| `reaction` | How long the wheels take to do what they are told, and the time between two commands |

### Run the example

Run the `collision_guard` example from the repository root:

```bash
cargo run --release -p brant-examples --example collision_guard
```

## Check the result

The example runs a planner that always asks for full speed ahead and turns a little now and then, first without the guard and then with it:

```text
without a guard: ran into a wall in 0.8 m
with a guard   : touched nothing in 37.7 m
```

![An office with two ways of a robot from the same start. Without a guard, the first one ends at a wall at once. With it, the robot stops before each wall, turns and drives on](../../figures/collision_guard.svg)

Without the guard, the robot hits a wall in 0.8 m. With it, the robot stops before each wall, turns and drives on for 37.7 m without touching
anything.

We gave a simulated robot three broken planners for two minutes at a time. One wants another random speed once a second, one does so
fourteen times a second, and one drives straight on at full speed and turns now and then. In 1,020 such runs, with two lidars and wheels
that are measured a little wrong, the robot touched nothing. Without the guard, at least four of five runs end at a wall. The
normal drives of `brant drive` take as long as they did without it.

## Limits

- **Nothing of this has driven a real robot yet.** All 1,020 broken-planner runs were in simulation.
- **It is no certified safety device.** It knows only what the lidar sees, at the height of the lidar: no table tops, stairs or glass.
- **It is for what stands still.** Somebody can still walk into the robot, or step in front of it too late.
- **It doesn't find a way out.** It stops the robot, and the planner has to think of something else.
- **The lidar has to see all around.** The guard doesn't know which part of the surroundings a lidar leaves out, and takes no answer
  for free space.

## Next

- [Exercises for a course](course.md): put lidar navigation to work in three graded lab tasks.
- [Drive](../../guides/cli/drive.md): run `brant drive` with the built-in collision guard.
- [Room routing](../../concepts/room-routing.md): how the planner and local arc selection work ahead of the guard.

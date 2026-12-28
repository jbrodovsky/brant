# Exercises for a course

Three tasks for a course or a lab: a small robot with a lidar has to get somewhere, and you write what steers it. Each task needs one
idea more than the one before, and a deterministic program counts the points.

## Before you start

Use a source checkout of Brant with Rust and Cargo installed. If you are building a teaching sequence, start from the
[Teach a course](../paths/teach-a-course.md) path; students should also read [Rooms and a lidar](index.md).

## Steps

### Review the three tasks

| Task | The floor | Time |
|---|---|---|
| An empty hall | 8 by 8 m, two goals | 60 s |
| Boxes in the way | the same with two boxes, two goals | 90 s |
| Twice round the block | a corridor 2 m wide around a block, 88 m to drive | 400 s |

### Run the supplied solutions

Run the `course` example from the repository root to score the four reference solutions:

```bash
cargo run --release -p brant-examples --example course
```

### Write a solution

A solution is a function from what the robot knows to what its wheels should do. It is asked ten times a second, after each turn of the
lidar. This one turns to the goal and drives there:

```rust
--8<-- "crates/brant-examples/examples/course.rs:straight"
```

This is what it gets:

| `View` | What it is |
|---|---|
| `goal` | Where to go, north and east in metres |
| `pose` | Where the robot is by its wheels. They are a little wrong, and the errors add up |
| `points` | What the lidar saw, ahead and to the right of the robot, in metres |
| `scan`, `history` | The same as it came from the lidar, and where the wheels were meanwhile. The `Mapper` takes these |
| `way_to_goal(pose)` | How far the goal is, and how far to the right of where the robot points |

Copy `crates/brant-examples/examples/course.rs` to a file of your own beside it, and run that with `--example`. If a solution needs to
remember something, make it a `struct` that implements `Steering`. An error in it stops the program and is shown.

??? tip "Task 2: go around the boxes"

    It isn't enough to stop. `careful` touches nothing, and never arrives. Look for a direction in which the way is free, and take
    the one that is nearest to the goal's:

    ```rust
    --8<-- "crates/brant-examples/examples/course.rs:gaps"
    ```

    Now and then this still gets no point: its wheels have led it to a place more than 25 cm from the goal.

??? tip "Task 3: know where you are"

    Over 88 m, the wheels are off by a metre or two. So let the robot find itself by what its lidar sees. The steering stays the
    same:

    ```rust
    --8<-- "crates/brant-examples/examples/course.rs:map"
    ```

    [Mapping an unknown building](slam.md) says how that works. To write that part yourself is a good last exercise.

### Make a task of your own

A `Task` has a floor plan, goals and a time, and `score` takes any. A plan is [a few lines of TOML](index.md). Try a door that is hardly
wider than the robot, or a dead end between the robot and its goal. There, looking for a free direction is no longer enough, and the
robot needs [a way on a map](driving.md).

## Check the result

The `course` example prints the score table for the four reference solutions across all three tasks:

```text
task                   solution     points  touched too late        time
an empty hall          straight         10        0        0        30 s
an empty hall          careful          10        0        0        30 s
an empty hall          round boxes      10        0        0        30 s
an empty hall          with a map       10        0        0        29 s
boxes in the way       straight          0       10        0           -
boxes in the way       careful           0        0       10           -
boxes in the way       round boxes       8        0        2        38 s
boxes in the way       with a map       10        0        0        37 s
twice round the block  straight          0        1        9           -
twice round the block  careful           0        0       10           -
twice round the block  round boxes       0        0       10           -
twice round the block  with a map       10        0        0       231 s
```

Each solution drives each task ten times, and each time the sensors have other errors. A run gives a point if the robot gets within
25 cm of all its goals, in time, and touches nothing. Where it truly is counts, not where it thinks it is. The same program always gets
the same points, on any day, so a teacher can check them.

## Limits

- **2D room simulation only.** All tasks inherit the simplifying assumptions of [Rooms and a lidar](index.md): no height, no wheel slip, and random missing returns instead of glass or mirrors.
- **Static environments.** Scoring checks goal arrival within 25 cm, time limit and zero wall contact across ten seeded runs; it does not test moving obstacles or real hardware.

## Next

- [Rooms and a lidar](index.md): introduce the simulated robot, lidar and floor-plan format.
- [Teach a course](../paths/teach-a-course.md): follow the full teaching path into mapping, driving and block diagrams.
- [Mapping and loop closure](../../concepts/mapping.md) and [Room routing](../../concepts/room-routing.md): background reading for lectures.

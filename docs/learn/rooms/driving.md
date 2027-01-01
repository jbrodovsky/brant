# Driving to a goal

`brant::route` brings a robot to a place on a map. It comes with the feature `route` of `brant`. It finds the way, drives around things that aren't on the map, and says so when it
can't get there. In this exercise you drive a robot to six rooms on a map it just built, run a multi-stop `Job` that recovers when
blocked, add closed and slow zones for a box-shaped robot, keep a robot to the right side of a corridor, sweep a whole room, and drive onto a charger.

## Before you start

Use a source checkout of Brant with Rust and Cargo installed. Complete [Mapping an unknown building](slam.md) and
[Finding itself on a saved map](localize.md) first.

## Steps

### A guide needs a map and a shape

Create a `Guide` from the map and the robot's configuration:

```rust
--8<-- "crates/brant-examples/examples/driving.rs:guide"
```

Tell it where to go with `go_to`, and ask it after each scan what the wheels should do:

```rust
--8<-- "crates/brant-examples/examples/driving.rs:drive"
```

`eyes.see` gives what a sensor saw to the wheels' estimator or to the `Mapper`, as in [Mapping an unknown building](slam.md).

| `Progress` | What it means |
|---|---|
| `Driving` | The robot is on its way, with these speeds |
| `Waiting` | Something is in the way. It goes on by itself |
| `Arrived` | It is there, and points where it should |
| `GaveUp` | It hasn't come nearer for ten seconds. The reason says whether there is no way, or something blocks it. A [`Job`](#many-places-and-when-it-is-stuck) tries more before that |

`GuideConfig` says what the robot is like: its speeds, how fast it can stop, and how much room it wants. **Measure `braking` on your
floor.** The robot counts on it to stop in time.

Run the `driving` example:

```bash
cargo run --release -p brant-examples --example driving
```

### Many places, and when it is stuck

A `Job` sends the robot to many places, one after the other. It also tries to get the robot unstuck, where a `Guide` alone would give up:

```rust
--8<-- "crates/brant-examples/examples/job.rs:job"
```

Ask it after each scan, as a guide. At each stop it waits until you say `carry_on`, so the robot can do there what it came for:

```rust
--8<-- "crates/brant-examples/examples/job.rs:step"
```

Run the `job` example, where a cart closes the corridor for a while and the door of the second room stays shut:

```bash
cargo run --release -p brant-examples --example job
```

```text
   0 s: drives
  10 s: stuck: forgets what it saw
  10 s: drives
  20 s: stuck: backs up
  22 s: drives
  32 s: stuck: looks around
  38 s: drives
  58 s: is at stop 1
  59 s: drives
  69 s: stuck: forgets what it saw
  69 s: drives
  83 s: stuck: backs up
  84 s: drives
  94 s: stuck: looks around
 101 s: drives
 111 s: stuck: waits 10 s
 121 s: drives
 131 s: stuck: waits 30 s
 161 s: drives
 171 s: leaves out stop 2: NoWay
 171 s: drives
 190 s: is at stop 3
 190 s: is done
```

![A robot in the office. It waits until a cart in the corridor is gone, goes to two of its three stops, and leaves out the one behind a shut door](../../figures/job.svg)

After each attempt, it sets out for the same stop again. `with_attempts` says what it tries, and in which order:

| `Attempt` | When it helps |
|---|---|
| `Forget` | Something is gone, but the robot can't see that from where it is |
| `BackUp` | Somebody wants to get past the robot, or the robot needs more room |
| `LookAround` | The lidar doesn't see all around |
| `Wait` | Somebody is in the way, and will be gone soon |

Each stop has all of them once. After the last, the job says `GaveUp` with the stop and the reason, and the robot stands still. You
decide if it carries on with the next one.

### Closed parts, slow parts, and robots that aren't round

A `Zone` is a part of the floor with a rule: closed, or a speed that the robot keeps to there. A `RobotShape::Box` is a robot with corners,
measured from the middle between its wheels:

```rust
--8<-- "crates/brant-examples/examples/zones.rs:guide"
```

Run the `zones` example:

```bash
cargo run --release -p brant-examples --example zones
```

```text
  10 s: arrived, touched nothing
  32 s: arrived, touched nothing
  61 s: arrived, touched nothing
  76 s: arrived, touched nothing
 102 s: arrived, touched nothing
 127 s: arrived, touched nothing
fastest in the slow zone: 0.21 m/s
fastest elsewhere: 0.50 m/s
```

![A robot drives to six rooms. In the corridor it keeps out of a closed part, and passes through one where it has to be slow](../../figures/zones.svg)

The robot is 70 cm long, 40 cm wide, and drives through doors of 1 m. The circle around it would be 98 cm wide. The guide checks its corners
wherever it drives, turns on the spot or backs up.

A zone is one kind of `Layer`. For a rule of your own, such as a door that is locked at night, implement that trait: it says for a place if it
is `Free`, `Closed`, or `AtMost` some speed. Layers never change the map. The guide asks them again whenever it plans, twice a second, so
a layer may change its mind. If the robot stands in a part that gets closed, it stays there and gives up with `NoWay`.

[`brant drive`](../../guides/cli/drive.md#close-a-part-of-the-floor) takes zones from its config file.

### Lanes, some of them one-way

A `Lane` is a line on the floor with a width, for one way or for both. The robot keeps to lanes where there are any, and drives as
before where there are none:

```rust
--8<-- "crates/brant-examples/examples/lanes.rs:guide"
```

Run the `lanes` example, which drives to the same six rooms with these lanes and without:

```bash
cargo run --release -p brant-examples --example lanes
```

```text
                 way (m)    right side of corridor   wrong side
  with lanes        66.0                      43.4          1.2
     without        63.4                      22.4         21.9
```

![A robot drives to six rooms. With lanes it keeps to the right side of the corridor, and without them it cuts across](../../figures/lanes.svg)

The robot enters and leaves a lane anywhere from the side, and turns where lanes cross. What is left on the wrong side is where it
crosses one lane between a door and the other. It leaves a lane to get around something, but it never plans a way against a one-way
lane. If that is the only way, it gives up with `NoWay`. A `Job` leaves out backing up where that would be against the lane.

Where two lanes overlap side by side, the nearer one counts. A one-way lane must not cross itself: make a figure of eight from two.

[`brant drive`](../../guides/cli/drive.md#keep-to-lanes) takes lanes from its config file.

### Over a whole floor

`Coverage` brings a tool over all of the floor that the robot can get to, such as a brush or a sensor that looks down. It needs the
guide, the width of the tool, and where the robot is:

```rust
--8<-- "crates/brant-examples/examples/cover.rs:stops"
```

Its `stops` are the ends of rows beside each other, for a `Job`:

```rust
--8<-- "crates/brant-examples/examples/cover.rs:round"
```

Tell it for each scan where the tool has been:

```rust
--8<-- "crates/brant-examples/examples/cover.rs:step"
```

Run the `cover` example, where a robot sweeps a room of 4 by 5 m with a brush of 20 cm, around a table and a cupboard:

```bash
cargo run --release -p brant-examples --example cover
```

```text
round   stops   given up    done     time
    1      84          0  97.5 %    517 s
    2      10          0  98.5 %    586 s
drove 119 m
```

![A robot drives in rows of 15 cm through a room, around a table and a cupboard. A few dots in corners are what its brush didn't reach](../../figures/cover.svg)

After a job, ask for the stops again: they lead only over what is left. That is how the robot gets to what it missed, where it gave a
stop up because something stood there, or where it drove a bend around a corner. It is over when `stops` gives none. `done` says how much
of the floor it has, and `left` where the rest is, with small bits that aren't worth a row.

Only a cell of the map that was under the brush as a whole counts. So a brush of 20 cm on cells of 5 cm gets rows 15 cm apart. That also
makes up for a robot that is a little beside its row.

A robot that only passes by keeps 50 cm from the furniture if it can. One that sweeps wants to get close, so the example sets
`margin` to 10 cm.

[`brant drive`](../../guides/cli/drive.md#sweep-the-floor) sweeps a room or a whole building.

### Onto a dock

A place on the map is good to a few centimetres, which is too far off for the contacts of a charger. `Docking` drives to a place 60 cm
before the dock, as a guide does, and turns to it. Then it drives the last stretch slowly, in a straight line, and steers by where it
sees the dock.

With a lidar, it sees the dock by its shape. A `DockShape` is the line that the lidar sees of the dock, as seen from the robot that
stands on it:

```rust
--8<-- "crates/brant-examples/examples/dock.rs:shape"
```

```rust
--8<-- "crates/brant-examples/examples/dock.rs:docking"
```

Ask it for each scan, as a guide:

```rust
--8<-- "crates/brant-examples/examples/dock.rs:step"
```

Run the `dock` example. Its robot thinks that it is 5 cm and 1.5° from where it truly is, as after a long drive:

```bash
cargo run --release -p brant-examples --example dock
```

```text
     by its shape:  0.0 cm beside the middle of the charger
 by the map alone:  4.5 cm beside the middle of the charger
```

![A robot drives onto a charger twice. By the shape of the charger it comes onto its middle line and ends there. By its place on the map alone it drives beside that line, and ends 4.5 cm off](../../figures/dock.svg)

| `DockProgress` | What it means |
|---|---|
| `Approaching` | The robot is on its way to the place before the dock |
| `Docking` | It is on the last stretch |
| `Waiting` | Something is in the way. It goes on by itself, and gives up after the patience of its guide |
| `Missed` | It ended more than 1 cm beside the middle or more than 2° askew, and drives back out to try again |
| `Docked` | It is on the dock |
| `GaveUp` | It didn't get before the dock, or it missed three times |

`DockWay::BackIn` backs the robot into the dock instead. Then the shape is behind it, with negative numbers ahead.

If something else sees the dock, such as a camera that [finds a tag](../../guides/extending/tags.md) on it, call `step_seeing` with the pose that the robot
will have on the dock, by that sight. Only how the dock lies to the robot matters, so it may be wrong about where both are on the map.

The last stretch keeps to the speed of the guide and to its zones: slower in a slow one, and it stops before a closed one.

[`brant drive`](../../guides/cli/drive.md#go-onto-a-dock) docks at the end of a drive.

## Check the result

The `driving` example maps the office, then arrives within 3 to 6 cm of all six goals without touching anything:

```text
mapped the office in 132 s
 133 s: arrived, 5 cm from the goal, touched nothing
 154 s: arrived, 5 cm from the goal, touched nothing
 177 s: arrived, 5 cm from the goal, touched nothing
 192 s: arrived, 4 cm from the goal, touched nothing
 210 s: arrived, 4 cm from the goal, touched nothing
 234 s: arrived, 5 cm from the goal, touched nothing
```

![A robot drives from room to room of the office, and around two boxes that were put there after it made its map.](../../figures/driving.svg)

First somebody steers the robot through the office once, and it [makes a map](slam.md). Then it drives to all six rooms by that map.
Nothing tells it where it is but its wheels and its lidar. In `job`, the robot clears a temporary cart and skips the unreachable stop
behind a shut door; in `zones`, the 70 cm by 40 cm robot stays out of the closed region and is down to 0.20 m/s within 7 cm
of the edge of the slow zone.

## Limits

- **It isn't a safety device.** It knows what the lidar sees, at the height of the lidar: no table tops, stairs or glass.
  A [`CollisionGuard`](guard.md) checks its commands once more before they reach the motors.
- **It doesn't expect things to move.** It stops for whatever is in front of it, but not for something that comes towards it.
- **It is for robots that can turn on the spot.** For others, there are [paths for cars](cars.md).
- **A long robot can get stuck where a round one doesn't.** The way over the map only asks if its narrowest part fits. Whether its
  corners do is checked on the next metre or so, not before it sets out.
- **A closed zone isn't a wall.** The robot plans around it, but nothing stops it if its place on the map is wrong.
- **Two one-way lanes that fill a corridor leave no room to pass.** If something stands in one of them, the way around it is against the
  other, so the robot gives up. Leave some floor without a lane where it should be able to pass.
- **A dock needs corners.** A flat plate looks like any wall, and `DockShape` refuses to find it. It looks for the dock within 25 cm of
  where it should be.
- **Near the dock, the robot doesn't look ahead.** What is farther than the place where it will stand, less 10 cm, counts as the dock.
- **A round robot doesn't sweep into corners,** and not along the walls if its tool is narrower than it is. `Coverage` counts only the
  floor that the tool can get over, and it leaves out bits of less than half the size of the tool. A robot that isn't round keeps as far from
  walls as its farthest corner, so that it can turn at the end of a row.
- **`Coverage` doesn't know lanes.** It refuses a guide that has some, as rows go over all of the floor.
- **Rows run north or east on the map,** not along the walls of a room that stands at an angle.
- **A step takes longer when it plans.** Twice a second, it looks at the whole map, which takes longer for a larger one.

## Next

- [A path for a car](cars.md): plan forward-and-reverse paths for vehicles that cannot turn on the spot.
- [Stopping before a collision](guard.md): add a last-line collision guard before the motors.
- [Room routing](../../concepts/room-routing.md): how fast marching and dynamic window arc selection work.
- [Drive](../../guides/cli/drive.md): run mapping, zones and goal-driving from the command line.

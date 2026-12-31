# Finding itself on a saved map

The robot is switched on somewhere in a building that it mapped before. `Localizer` finds out where, and keeps track of it from then on.
It doesn't change the map. In this exercise you load a saved map, run `Localizer` on simulated scans and check how quickly it resolves
an ambiguous start.

## Before you start

Use a source checkout of Brant with Rust and Cargo installed. Complete [Mapping an unknown building](slam.md) first; this exercise uses
the simulated floor mapped there.

## Steps

### Save a map and load it

`map.save("floor.yaml")` writes a map, and `OccupancyGrid::load` reads it. It also reads maps of the ROS tools, if their image is a binary
PGM and north is up.

```rust
--8<-- "crates/brant-examples/examples/localize.rs:localize"
--8<-- "crates/brant-examples/examples/localize.rs:localize-end"
```

It needs the scans and another source of motion, such as wheels. That source must not be told where the robot is on the map.

### Read what it says

Each update returns a `Whereabouts`:

| `Whereabouts` | |
|---|---|
| `Found` | The pose on the map and its covariance |
| `Unsure` | It may be at so many places. Let the robot drive a little: standing still, it learns nothing new |
| `Lost` | Nothing fits |

If you know about where it starts, tell it with `start_at`. If the scans don't fit there, it looks everywhere all the same.

If somebody carries the robot to another room, its beams would go through walls. It says so after a second or so, and looks for itself anew. **In that second it's
wrong without knowing.**

### Give it to an autopilot

`located.samples(&plane, source)` makes a position and a heading of it, which an estimator takes as one source among others. For an
estimator [in the axes of the map](../../concepts/frames-and-units.md#rooms), `plane` is `TangentPlane::local()`. Don't give it one of
each scan, but one every second or so: the errors of scans that follow each other are alike, and an estimator takes them for independent.

If the autopilot steers by its wheels alone, bring each goal into their axes with `localizer.from_map(&goal)`, as with a `Mapper`
(see [Mapping and loop closure](../../concepts/mapping.md)).

[`brant drive`](../../guides/cli/drive.md#start-on-a-map-of-an-earlier-drive) does all this with the map of an earlier drive.

### Run the example

Run the `localize` example from the repository root:

```bash
cargo run --release -p brant-examples --example localize
```

## Check the result

The example prints how many candidate poses fit the first scan, how long it takes to converge, and the worst position error compared to
wheel odometry:

```text
after the first scan it may be at 2 places
it knows where it is after 11 s and 5 m
from then on it was unsure after 0 of 2334 scans
off by 6.0 cm at worst, and by 540 cm with the wheels alone
```

This is one run on the simulated floor of [Mapping an unknown building](slam.md). The map is the one that a robot made there, so its
own error of a few centimetres is in these numbers.

![The two places where it may be at first, and how far off it was later.](../../figures/localize.svg)

The corridor looks the same from both ends, so the first scan fits at two places. The robot keeps both until it has seen enough
to tell.

## Limits

- **At least half of what the lidar sees has to be on the map** when the robot looks for itself. `smallest_overlap` says how much. Once it knows
  where it is, people and furniture may hide more than that for a while. It then goes on by its motion alone, which is off by about 5 cm after a
  metre and 10 cm after four.
- **Two rooms that are the same** stay two guesses until the robot leaves the room.
- **Looking everywhere takes time**: about a second on a floor of 24 m by 40 m on a desktop computer. Following a robot takes 2 ms a scan.
- **It has only been tried in simulation**, with walls that are where the map has them.

## Next

- [Going on with a saved map](saved-map.md): let the map change with the building.
- [Driving to a goal](driving.md): plan routes and drive around unmapped obstacles on the map.
- [Mapping and loop closure](../../concepts/mapping.md): how map corrections and local-frame goals interact.
- [Drive](../../guides/cli/drive.md): map and drive from the command line.

# Finding itself on a saved map

The robot is switched on somewhere in a building that it mapped before. `Localizer` finds out where, and keeps track of it from then on.
It doesn't change the map.

```bash
cargo run --release -p brant-examples --example localize
```

```text
after the first scan it may be at 2 places
it knows where it is after 12 s and 6 m
from then on it was unsure after 0 of 2325 scans
off by 6.3 cm at worst, and by 540 cm with the wheels alone
```

This is one run on the simulated floor of [the page before](slam.md). The map is the one that a robot made there, so its own error of a
few centimetres is in these numbers.

![The two places where it may be at first, and how far off it was later.](../figures/localize.svg)

The corridor looks the same from both ends, so the first scan fits at two places. The robot keeps both until it has seen enough
to tell.

## Save a map and load it

`map.save("floor.yaml")` writes a map, and `OccupancyGrid::load` reads it. It also reads maps of the ROS tools, if their image is a binary
PGM and north is up.

```rust
--8<-- "crates/brant-examples/examples/localize.rs:localize"
--8<-- "crates/brant-examples/examples/localize.rs:localize-end"
```

It needs the scans and another source of motion, such as wheels. That source must not be told where the robot is on the map.

## What it says

| `Whereabouts` | |
|---|---|
| `Found` | The pose on the map and its covariance |
| `Unsure` | It may be at so many places. Let the robot drive a little: standing still, it learns nothing new |
| `Lost` | Nothing fits |

If you know about where it starts, tell it with `start_at`. If the scans don't fit there, it looks everywhere all the same.

If somebody carries the robot to another room, it says so after a second or so, and looks for itself anew. **In that second it's
wrong without knowing.**

## Give it to an autopilot

`located.samples(&plane, source)` makes a position and a heading of it, which an estimator takes as one source among others. Don't give it
one of each scan, but one every second or so: the errors of scans that follow each other are alike, and an estimator takes them for
independent.

If the autopilot steers by its wheels alone, bring each goal into their axes with `localizer.from_map(&goal)`, as with a `Mapper`.

## What to look out for

- **Up to half of what the lidar sees may be missing on the map**, such as people and furniture. If it is more, the robot
  doesn't recognize the place. `smallest_overlap` says how much has to be there.
- **Two rooms that are the same** stay two guesses until the robot leaves the room.
- **Looking everywhere takes time**: about a second on a floor of 24 m by 40 m on a desktop computer. Following a robot takes 2 ms a scan.
- **It has only been tried in simulation**, with walls that are where the map has them.

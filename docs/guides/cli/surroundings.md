# Put things in the way

Describe the walls, pillars, buildings, hills and water around a simulated vehicle in one file, and use it for a flight, a drive or a
trip. The run fails if the vehicle touches something.

## Before you start

Have a config file for [`brant fly`](fly.md), [`brant drive`](drive.md) or [`brant sail`](sail.md) that works. A flight needs a mission
or a ground station: one of `[[leg]]` begins in the air, and its config can't have surroundings.

## Steps

1. Write the file. This is `examples/hall.toml`:

    ```toml
    --8<-- "examples/hall.toml"
    ```

    | Section | What it is | Its shape |
    |---|---|---|
    | `[[wall]]` | a thin wall along a line | `corners_m`, two or more |
    | `[[pillar]]` | something round | `north_m`, `east_m`, `radius_m` |
    | `[[block]]` | a building, a table or a quay | `corners_m`, three or more, around it |
    | `[[hill]]` | a round hill on level ground | `north_m`, `east_m` of its top, `height_m`, and the `width_m` of its foot |
    | `[water]` | how the water moves | `current` and `waves`, as in a config for `brant sail` |

    The first three can have a `bottom_m` and a `top_m`. All but the water can have a `name`, by which the result calls them.

2. Name it in the config:

    ```toml
    [source]
    kind = "simulator"
    seed = 1
    surroundings = "examples/hall.toml"
    ```

3. Run it, such as `brant fly examples/room.toml`.

Where the origin is depends on what the vehicle does:

| | Places | Heights |
|---|---|---|
| on the Earth | from where the vehicle starts | from the ground or the water there |
| in a [local frame](navigation-frame.md) | from the origin of the frame | from the same |
| `brant drive` | from the origin of the floor plan | from the floor |

These are the places from which the fences of a mission are measured, too.

## Check the result

A run that touches nothing ends as one without surroundings. Otherwise, a flight or a trip ends there, and the error names the thing:

```text
item 2 of the mission, at 12.340 s: the vehicle ran into block 1 (hangar). The log up to there is target/flight/failed-flight.mcap
```

A drive goes on, but it counts as failed, and its summary says `It touched block 1 (step).`

## Limits

- **Only the lidar of `brant drive` sees them.** A multirotor, an aircraft and a boat don't. Add a
  [fence](../../concepts/missions.md) for what the vehicle should know of.
- **The lidar sees what is 17 cm above the floor**, and the robot is 19 cm high. So it runs into a lower step without seeing it, and
  passes under a table.
- **Nothing can be landed on.** The ground of the simulator is level, so a landing on a roof or on a hill counts as a collision.
- **A vehicle is a level cylinder or box.** An aircraft that banks counts as if it didn't, and it touches a hill only below its middle.
- **Range finders and radio go through everything.** A range finder still measures down to the level ground, and buildings hide no
  satellites.

## Next

- [Plan a mission](fly.md#plan-a-route-around-hills-and-fences) around fences and over hills.
- Look up every key of the file and its JSON schema in the [surroundings reference](../../reference/config-surroundings.md).
- Look up `surroundings` for [`fly`](../../reference/config-fly.md), [`drive`](../../reference/config-drive.md) and
  [`sail`](../../reference/config-sail.md).

# Put things in the way

Describe the walls, pillars, buildings, hills, water and real ground around a simulated vehicle in one file, and use it for a flight, a
drive or a trip. The run fails if the vehicle touches something.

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
    | `[terrain]` | [real ground](#fly-over-real-ground), only for a flight on the Earth | files with its heights and its picture |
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

## Fly over real ground

A flight on the Earth can have the ground of a real place instead of a level one. Give it a map of the heights, and a picture from
above if you have one:

```toml
[terrain]
heights = "heights.png"         # beside this file
picture = "picture.jpg"
south_west_m = [-400.0, -300.0] # the corner of both
size_m = [900.0, 700.0]         # to the north and to the east
height_step_m = 0.01
credit = "Whom the licenses of the map and of the picture ask to thank"
```

- `heights` is a PNG with one channel of 16 bits, and the north at the top. The ground is `height_step_m` higher where a pixel is one
  more. What the value of a pixel is as such doesn't matter: the ground is at a height of 0 at the origin.
- `picture` is a JPEG or a PNG of the same area. It can have another number of pixels.
- Beyond the map, the ground goes on as high as at its edge.

The vehicle can take off from this ground, land on it and hit it, and a range finder measures down to it. Hills stand on it, but walls,
pillars and blocks count their heights from the origin. A log has a coarse copy of the ground, which
[`brant-view`](view.md) and other [readers of logs](../../reference/world-records.md) show.

Brant doesn't know where on the Earth the files are from. Give the flight the latitude and the longitude in `[source.start]` of the
place from which `south_west_m` counts.

![A flight from a field over a road and up a valley, in brant-view](../../figures/real-ground.png)

*Contains data sourced from the LINZ Data Service licensed for reuse under CC BY 4.0.*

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
- **Only the ground can be landed on.** A landing on a roof or on a `[[hill]]` counts as a collision.
- **The ground counts as even around the vehicle**, as steep as it is below its middle. A vehicle that has landed on a slope leans with it,
  and slides down one that is too steep for its feet.
- **A vehicle is a level cylinder or box.** An aircraft that banks counts as if it didn't, and it touches a hill only below its middle.
- **Range finders and radio go through everything.** A range finder measures down to the ground below, and neither buildings nor mountains hide
  satellites.

## Next

- [Take pictures](camera.md) of them from a flight.
- [Plan a mission](fly.md#plan-a-route-around-hills-and-fences) around fences and over hills.
- Look up every key of the file and its JSON schema in the [surroundings reference](../../reference/config-surroundings.md).
- Look up `surroundings` for [`fly`](../../reference/config-fly.md), [`drive`](../../reference/config-drive.md) and
  [`sail`](../../reference/config-sail.md).

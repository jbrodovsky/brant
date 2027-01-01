# What a log says about the world

The logs of `brant fly`, `brant drive` and `brant sail` have records for programs that draw the vehicle in its world. A log
is an [MCAP](https://mcap.dev) file, and each record is a JSON message on a channel of its own. [`brant-view`](../guides/cli/view.md)
draws them all.

## Channels

| Channel | What it has | When |
|---|---|---|
| `/extra/environment` | the surroundings, the still water and the size of the vehicle | once, at the start |
| `/extra/fences` | the fences, the floor and the ceiling | at the start, if there are any |
| `/extra/mission` | the places of the mission | when the vehicle is armed, and when a robot gets new goals |
| `/extra/way` | the way that a robot has in mind to its next goal | every second while it drives there, and once more when that is over |
| `/extra/water` | the surface around a boat | every 0.2 s if there are waves |
| `/extra/map` | the map that a robot has or makes | every 2 s while it changes |
| `/extra/points` | where the beams of the lidar ended | with each scan |
| `/extra/camera` | a picture of the camera, and from where it was taken | with each picture |

Where the vehicle is and how it is turned is in the log's truth and solutions, and what it is steered to on `/extra/path`. How
it is controlled is in [records of their own](signals.md). Other
channels under `/extra/` have other forms. An [extension](../guides/extending/extensions.md) writes to channels that begin with its name, such
as `/extra/fog/visibility`. Pass over those that you don't know.

## Fields of every record

| Field | What it is |
|---|---|
| `time_us` | the time of the run in microseconds |
| `version` | the version of the fields, now 1. Refuse a newer one than you know. New fields that can be passed over don't count it up, and new keys in `surroundings` don't either |
| `frame.origin_m` | the origin of the record, in the coordinates of the log's positions: fixed to the Earth (ECEF), or [local](../guides/cli/navigation-frame.md) |
| `frame.axes_wxyz` | the quaternion, real part first, that turns north, east and down into those coordinates |

Places are metres north and east of that origin, and heights are metres above it. Each record has a frame of its own: a mission begins
where the vehicle believes that it is, and the world has its origin somewhere else. A field without a value is `null` or left out.

To place a point `[north, east, height]` in the log's coordinates, turn `[north, east, -height]` by `axes_wxyz` and add `origin_m`.

## `/extra/environment`

| Field | What it is |
|---|---|
| `surroundings` | the walls, pillars, blocks, hills and water, with the keys of [a file of surroundings](config-surroundings.md). The walls of a robot's floor plan are among them |
| `hills` | the surface of each hill as a grid: `south_west_m`, `step_m` and `heights_m`, row by row from the south and each from the west |
| `terrain` | [real ground](config-surroundings.md), if there is some: `south_west_m`, the steps to the north and to the east in `step_m`, and `heights_m` as for a hill. `picture_jpeg` is the picture on it, a JPEG in Base64 with the north at the top. Both are coarser than the files that they are from |
| `water_level_m` | the height of the still water, for a boat |
| `body` | the outline of the vehicle as corners ahead and to the right in `outline_m`, and how far it reaches down (`below_m`) and up (`above_m`) from its position |

## `/extra/fences`

| Field | What it is |
|---|---|
| `fences` | for each fence `is_keep_in`, `corners_m`, `bottom_m` and `top_m`. Without a bottom it begins at the ground, and without a top it has no end |
| `floor_m`, `ceiling_m` | the heights between which the vehicle has to stay |

## `/extra/mission`

`items` has for each item its `kind` (`take_off`, `waypoint`, `loiter`, `return` or `land`), `north_m`, `east_m` and `height_m`, and
`radius_m` if the vehicle has to circle there. The first is number 1, as in the status of the vehicle.

## `/extra/way`

The way that a robot has in mind to its next goal: `way_m` has north and east of places on it, from the robot to the goal. It is empty
once the robot is there or has given up. `radius_m` is how far the robot reaches to each side, `clearance_m` is the room below which it never
goes, and `margin_m` is the room that it prefers.

## `/extra/water`

A grid as that of a hill, 20 m to each side of the boat. It moves with the boat.

## `/extra/map`

`south_west_m`, the side of a cell in `cell_m`, and `rows` from the south, one letter for each cell from the west: `#` is taken,
`.` is free and `?` is unknown.

## `/extra/points`

`points_m` has north and east of the end of each beam. The motion of the robot during the scan is taken out.

## `/extra/camera`

| Field | What it is |
|---|---|
| `file` | the JPEG, relative to the folder of the log |
| `place_m` | where the camera truly was: north, east and up |
| `camera_to_ned_wxyz` | how it was truly turned: from right and down in the picture and ahead, to north, east and down |
| `size_px`, `focal_px` | the width and the height of the picture, and the focal length. The middle of the picture is straight ahead |

## While it runs

The records are written as the run goes on, also in one that [a ground station commands](../guides/cli/qgroundcontrol.md). To show them
in a Rerun viewer that is already open, or on another computer:

```bash
brant-view --follow target/demo/multirotor/flight.mcap --connect rerun+http://127.0.0.1:9876/proxy
```

## Limits

- **AprilTags aren't in the log**, since no simulated camera sees them. [`[sensors.tags]`](../guides/extending/tags.md) works on pictures.
- **A flight of legs has only its own size and no surroundings.**

# Drive a robot through simulated rooms

Map an unknown floor plan with a simulated lidar robot, or start on a map that it has, and drive to one or more goals.

## Before you start

Install `brant` by following [Getting started](../../learn/getting-started.md#install). No ROS installation is needed.

## Steps

### Run a drive from the command line

Pass one or more `--to north,east` goals (in metres):

```bash
brant drive --to 7.5,9.5 --to 3,13.5
```

Pass `--seed` to vary sensor errors or `--output` to choose another folder. See the
[command-line reference](../../reference/cli.md#brant-drive) for all options.

### Use a config file

Save repeatable goals, zones, lanes, a floor to sweep, a dock and sensor settings in a TOML file (`examples/drive.toml`, or generate one with
[`brant setup drive`](setup.md)):

```bash
brant drive examples/drive.toml
```

```toml
--8<-- "examples/drive.toml"
```

Command-line flags override the config file (`--to` replaces all goals in the file). See the
[`drive` config reference](../../reference/config-drive.md) for all keys and defaults.

### Compare drives

Pass `--json FILE` to write how a drive went for a script: which goals the robot reached and when, how far it drove, how near it came to a
wall, and how far off it was on its map and in its navigation. A drive that ends badly has the reason in `bad_end`.

```bash
brant drive examples/drive.toml --json target/drive.json
```

### Start on a map of an earlier drive

A robot that has a map doesn't have to be steered through the rooms again. Name the `map.yaml` of an earlier drive, and say where the
robot stands on it:

```toml
[map]
file = "target/drive/map.yaml"
north_m = 5.6              # it truly stands at 5.5, 1.0
east_m = 0.9
heading_deg = 95.0         # and points to 90
position_sigma_m = 0.1     # how far that may be off: at most 0.3
heading_sigma_deg = 5.0    # at most 10
```

The robot turns on the spot until its lidar has found it, which took 2 s here. Then it corrects its pose, and sets out. In simulation, it
truly stands at the `start` of the floor plan.

The pose may be off by about one and a half times what you state. In 20 drives through the office with deviations of 0.2 m and 8 degrees,
the robot found itself from up to 32 cm and 13 degrees off. Three of the four that were further off found no agreement within 30 s, and the robot stopped
where it was.

#### Map on

Name the `map.record` of the earlier drive instead of its `map.yaml`, and the robot goes on mapping once it knows where it is. In
`examples/drive-again.toml`, it comes back to the office on another day, and there is a new box in the corridor:

```bash
brant drive examples/drive.toml
brant drive examples/drive-again.toml
```

It drives to the same three places within 5 cm, in 80 s instead of 212 s, as nobody has to steer it through the rooms first. The box is on the new map:

![The map of the office on the second day. A new box stands in the corridor, and the robot drives around it to its three goals](../../figures/drive-again.svg)

The output folder gets a new `map.yaml`, `map.pgm` and `map.record`. If that is the folder of the earlier drive, the new ones take the place of
the old. See [Going on with a saved map](../../learn/rooms/saved-map.md) for what a record is.

### Drive at a place on the Earth

The robot navigates in the frame of the floor plan, which is nowhere on the Earth. If the log has to have places on the Earth, say where the
origin of the plan is, and pass `--geodetic`: see [Choose the frame](navigation-frame.md#drive-on-the-earth).

### Close a part of the floor

Add `[[zone]]` entries to close an area or limit speed inside it, listing polygon corners in order around the zone
(`[north, east]` in metres):

```toml
[[zone]]
corners_m = [[5.5, 5.0], [5.5, 7.0], [6.4, 7.0], [6.4, 5.0]]

[[zone]]
corners_m = [[4.6, 10.0], [4.6, 12.0], [6.4, 12.0], [6.4, 10.0]]
speed_m_s = 0.2
```

Closed zones appear in red on `track.svg` and slow zones in yellow. Zones apply during goal driving (not while mapping).
See [closed and slow parts](../../learn/rooms/driving.md#closed-parts-slow-parts-and-robots-that-arent-round) for details.

### Keep to lanes

Add a `[[lane]]` for each line on the floor that the robot has to follow, with the points in its middle (`[north, east]` in metres) and its
width. With `one_way`, the robot only drives from the first point to the last. The lanes of `examples/drive-lanes.toml` make it keep to the
right in the corridor:

```toml
[[lane]]
points_m = [[5.05, 0.5], [5.05, 15.5]]
width_m = 0.8
one_way = true

[[lane]]
points_m = [[5.95, 15.5], [5.95, 0.5]]
width_m = 0.8
one_way = true
```

```bash
brant drive examples/drive-lanes.toml
```

![The robot drives to a room in the east in the southern lane of the corridor, and back in the northern one](../../figures/drive-lanes.svg)

Lanes are green on `track.svg`, with arrows if they are one-way. They apply during goal driving, as zones do, and the robot drives as usual
where there are none. See [lanes, some of them one-way](../../learn/rooms/driving.md#lanes-some-of-them-one-way) for details.

### Sweep the floor

With `[cover]`, the robot brings a tool over the floor once it has been at its goals, such as a brush or a sensor that looks down. The tool is
round and in the middle of the robot. `corners_m` is the part of the floor to do, and the robot has to be in there by then, so name a goal
there. The robot stays out of cells of the map that are only partly in there. Without it, the robot does all of the floor that it can get to, and no goal is needed. If
it gave up a goal, it doesn't sweep, because it would begin at the wrong place. In `examples/drive-cover.toml` it is one room:

```toml
[[goal]]
north_m = 3.0
east_m = 2.5

[cover]
tool_width_m = 0.2
corners_m = [[0.0, 0.0], [0.0, 5.0], [4.5, 5.0], [4.5, 0.0]]
```

```bash
brant drive examples/drive-cover.toml
```

The end of what it prints says how much it has done:

```text
Its tool of 20 cm was over 99.4 % of the floor that it can reach.
It touched nothing, and was never nearer than 8 cm to a wall.
```

![The robot drives into the room in the south-west and sweeps it in rows, up to a few dots at its edges](../../figures/drive-cover.svg)

The red dots on `track.svg` are what is left. The robot sets out for it again as long as that brings something, at most ten times.
The drive fails if a part larger than half the tool remains that it could get to. Unless `[route]` says otherwise, it keeps 10 cm from the furniture meanwhile, so that it gets
closer than on its way to a goal. Closed zones stay closed, and lanes can't be combined with `[cover]`.

The map stays as it is once the robot begins to sweep, so `map.yaml` and `map.record` are what it knew by then. The robot doesn't sweep what
it hadn't seen until then, such as the floor behind a cupboard. See
[the whole floor](../../learn/rooms/driving.md#over-a-whole-floor) for how the rows are laid.

### Go onto a dock

With `[dock]`, the robot goes onto a dock in the end, such as its charger. The pose is that of the docked robot. `shape_m` is what its
lidar sees of the dock from there: a line of corners, each `[ahead, right]` of the robot in metres. The simulated rooms get a dock of this
shape. In `examples/drive-dock.toml`, the robot goes to a room and then onto its charger:

```toml
[dock]
north_m = 3.0
east_m = 0.45
heading_deg = 270.0
shape_m = [[0.05, -0.25], [0.15, -0.15], [0.15, 0.15], [0.05, 0.25]]
```

```bash
brant drive examples/drive-dock.toml
```

```text
It docked at 194.2 s: 0.0 cm beside the middle, 0.3 cm too far or too short, and 0.3 degrees askew.
```

![The robot comes from a room in the north through the corridor, and drives onto the charger at the western wall](../../figures/drive-dock.svg)

These are the true errors. The robot needs a shape with a bend, as a flat plate looks like any wall. Without `shape_m`, it docks by its map
alone, which is good to a few centimetres. With `backwards = true`, it backs onto the dock.

The collision guard is off on the last stretch, where it would keep the robot from the dock. The robot still stops for what is in its way,
up to 10 cm before its place. It docks even if it gave up a goal or a part of the floor, but the drive has failed then. As for sweeping, the map stays as it is from then on, and no goal is needed. See
[onto a dock](../../learn/rooms/driving.md#onto-a-dock) for how it finds the dock.

### Tune the planner, the mapping and the localization

The robot plans a route to each `[[goal]]` after mapping. Add `[route]` to say how careful it is and how it drives, `[mapping]` for how it
makes its map, and `[localization]` for how it finds itself on a map that it has. What you leave out keeps its default:

```toml
[route]
margin_m = 0.25            # it prefers this much room to each side
speed_m_s = 0.4
look_ahead_s = 1.0         # it follows each way that it tries for 1 s

[mapping]
cell_m = 0.1

[localization]
smallest_overlap = 0.4     # more of the furniture isn't on the map
```

To see what a setting does, drive with the same seed and another number, and compare the results of `--json`. The
[`drive` config reference](../../reference/config-drive.md#driverouteconfig) says what each of them means.

**`margin_m` says how far the robot stays from walls and furniture where it can.** It still goes through narrower places. The default of
0.5 m is the best of the three that we tried, in 90 simulated drives to four goals each, with boxes in the way that weren't on the map:

| | 0.25 m | 0.5 m |
|---|---|---|
| Goals reached | 356 of 360 | 360 of 360 |
| Nearest to anything, in an office with doors of 1 m | 6 cm | 17 cm |
| Nearest to anything, in corridors of 2 m | 11 cm | 35 cm |
| Nearest to anything, between shelves 80 cm apart or in doors of 45 and 60 cm | 5 to 8 cm | 5 to 8 cm |
| Time between shelves 80 cm apart | 74 s | 78 s |

The distances and times are medians. The robot touched nothing in any drive. Elsewhere the times differ by less than 4 %, in either direction. Choose
a smaller margin if the robot works in narrow aisles and a few seconds count, or if it has to get close to things, as for
[sweeping](#sweep-the-floor).

`[manoeuvres]` is for a robot that drives the mission of a [ground station](qgroundcontrol.md).

### Change the sensors

Configure `[sensors]` inline or in a separate file (using the same sensor sections as [`brant fly`](fly.md) plus
`[sensors.lidar]`):

```toml
[[sensors.odometry]]
kind = "visual"            # a camera, in place of the wheels

[[sensors.odometry]]
kind = "wheels"            # or beside them

[sensors.imu]
model = "icm42688p"

[sensors.lidar]
model = "ld19"             # or "small"
```

The robot requires a lidar and at least one odometry source (`"wheels"` or `"visual"`, which arrives 40 ms late and is
compared against motion at that time). [GNSS and a magnetometer](#drive-outdoors) are optional, and only a robot at a place on the Earth can have them. The robot has no
use for a barometer, because its height doesn't change on level ground. Nor has it one for an airspeed sensor, a range finder or
`[sensors.camera]` yet. All of these are refused.

In three seeds of the office drive above with a shaking BMI088 IMU, RMS map error changed little across sensor
combinations because the lidar does most of the work indoors:

| Sensors | Position | Heading |
|---|---|---|
| wheels | 0.7 to 1.9 cm | 0.12 to 0.16° |
| a camera | 0.6 to 1.3 cm | 0.14 to 0.15° |
| wheels and a camera | 0.5 to 1.7 cm | 0.10 to 0.13° |
| wheels and an IMU | 1.1 to 2.0 cm | 0.14 to 0.22° |
| wheels, a camera and an IMU | 0.7 to 1.2 cm | 0.08 to 0.09° |
| a camera and an IMU | 0.8 to 1.0 cm | 0.09 to 0.11° |

Use [`[sensors.tags]`](../extending/tags.md#locate-pictures-from-a-vehicle-config) to locate pictures against a surveyed
AprilTag map.

### Drive outdoors

A robot can leave its building. `examples/drive-outdoors.toml` starts in a shed, crosses a yard to two places and comes back:

```bash
brant drive examples/drive-outdoors.toml
```

![The robot leaves a shed, passes trees, a hut and a fence on its way to two places in a yard, and comes back to the door](../../figures/drive-outdoors.svg)

Two things differ from a drive in a building:

```toml
[route]
unseen_ground = "open"

[mapping]
cell_m = 0.1
```

- **`unseen_ground = "open"` lets the robot go where its map says nothing.** On open ground a lidar has nothing to see, so the map never says that the
  ground is free. The robot heads for its goal, and plans a new way around whatever turns up. It also sets out without being steered around first if the floor plan has no `way`.
- **A larger `cell_m` saves time.** The robot plans on a grid that covers everything from itself to its goal. Cells of 10 cm are enough for a yard.
- **A larger `nearness_m` helps on a wide field.** Where the lidar sees nothing, the robot's idea of its place wanders by 10 to 50 cm, with
  GNSS or without. So it is hardly ever within the usual 5 cm of its goal, and may give up there. With `nearness_m = 0.3` in `[route]`, it
  reached every goal on the field below.
- **The robot goes on when it isn't sure of its place.** In a building, it stops if its position is good to less than 51 cm. On open ground it may
  be 50 m, as for an aircraft.

**GNSS is optional.** Add it with `[sensors.gnss]`, whose settings are those of [`brant fly`](fly.md). It needs a
[place on the Earth](navigation-frame.md#drive-on-the-earth), because that is what a receiver measures:

```toml
[navigation]
frame = "geodetic"

[navigation.origin]
latitude_deg = 39.98
longitude_deg = -75.16
height_m = 12.0

[sensors.gnss]
```

The simulated receiver works everywhere, even in a building. `gnss_outage` in `[source]` says when it has no fixes.

A real receiver is off by about the same for minutes. [`lasting`](fly.md) in `[sensors.gnss]` simulates that, and the navigation is told how large that error is. In ten
simulated drives over the field below, with 1.5 m along north and along east for about five minutes, the robot was off by 0.08 m half a minute after the start and said 0.15 m. From
the fifth minute on, it was off by 1.1 to 1.3 m and said 1.2 to 1.5 m. Between one and a half and two and a half minutes, it was up to twice as far off as it said, along its way:
its wheels are off by the same half percent for the whole drive, and the navigation takes that for noise.

| | Without GNSS | With GNSS |
|---|---|---|
| Where walls surround the robot | the map leads, to a few centimetres | the same |
| Where the lidar sees nothing | the robot goes by its motion, drifts without a limit, and says how far | it is as good as its receiver |
| Where it comes back to what is on its map | it finds itself on the map again | the same, if GNSS agrees |
| When GNSS goes, or the navigation rejects it for 10 s, on open ground | | it goes on by its motion, for as long as that is better than its map |

We recommend GNSS, or another source of positions such as [motion capture or tags](../extending/outside.md), wherever the robot drives far
from anything that its lidar can see. In the yard above it makes little difference: in 24 seeds each, the robot was mostly within half a metre of
its goals with and without GNSS, and at worst 0.6 m off with it and 2.0 m without. On a field with nothing on it, it does:

![On a field, the robot with GNSS stays within 0.9 m of its four goals. Without, it is up to 30 m off](../../figures/drive-field.svg)

That is `examples/drive-field.toml`, 360 m with and without `[sensors.gnss]`. Without GNSS, the robot believes that it has reached its goals, but it
knows how far off it may be: in four simulated drives, it was 9.5 m off after 324 s, and said 9.8 m.

**Without GNSS, a magnetometer helps most.** On open ground, a robot gets lost because its heading drifts, and that is what a magnetometer holds. It needs the
same place on the Earth, and the day, because the Earth's field changes over the years:

```toml
[source]
kind = "simulator"
date = 2026-06-21

[sensors.mag]
```

These are the same 360 m without GNSS, in four seeds each. The distance is the farthest that the robot was from any of its goals when it took itself to be there:

| | Without a magnetometer | With one |
|---|---|---|
| Wheels | 3.1 to 27.5 m | 0.4 to 1.0 m |
| Wheels and an IMU | 3.8 to 26.2 m | 0.6 to 0.9 m |

!!! warning "Steel turns a compass"

    The simulated field is that of the Earth alone. In a building, beside a car or on a bridge, steel can turn it by any angle. The navigation rejects what is far off
    and believes what is only a little off. Leave `[sensors.mag]` out if the robot stays in a building.

!!! danger "The lidar doesn't see a ditch"

    It looks level. Nothing tells the robot of a hole, a kerb, a slope or a road, and the simulated ground has none. Close such places with a
    [`[[zone]]`](#close-a-part-of-the-floor).

### Change the rooms

Copy the built-in office plan, edit walls (`[north, east]` polylines) and the mapping `way`, and pass `--rooms`:

```bash
cp crates/brant/plans/office.toml my-rooms.toml
brant drive --rooms my-rooms.toml --to 7.5,9.5
```

Lead `way` into every room without crossing walls; nothing keeps the robot from a wall during the mapping pass. That pass has an end, though:
after 60 s, with 30 s more for each place on the `way` and 10 s for each metre, the drive is over.

### Add tags or a sensor of your own

In Rust, `brant_cli::drive::run_with` hands you what the sensors saw every 10 ms, and takes back what you make of it. Add the positions
and headings of a [camera that sees AprilTags](../extending/tags.md), and the navigation takes them in beside all else. While the lidar knows
the robot's place on the map, positions of tags stay [in reserve](../extending/outside.md): they are only compared.

### Replay a drive

Feed the recorded odometry and lidar scans back through planar navigation and mapping:

```bash
brant drive --replay target/drive/drive.mcap --output target/drive-replay
```

For a repeatable run, name the input and output folders in a config and pass it to `brant drive`:

```toml
[source]
kind = "recording"
path = "target/drive/drive.mcap"

[output]
folder = "target/drive-replay"
```

The output folder holds `replay.mcap`, `track.svg`, `map.yaml` and `map.pgm`. Replay follows recorded motion, so goals
and simulated rooms are unnecessary. It leaves out a magnetometer, so the way of a drive that had one comes out differently.

### Record hardware sensors

Use [`[source] kind = "hardware"`](../vehicle/hardware.md) to capture an IMU on Linux, with or without a GNSS receiver. The resulting
geodetic recording can be replayed with `brant fly` or `brant sail`.

## Check the result

`brant drive` prints goal accuracy, map error and [collision guard](../../learn/rooms/guard.md) interventions (the guard line
appears only when it stepped in):

```text
The drive took 178.5 s. In the first 132.6 s, the robot mapped "office".

goal  north (m)  east (m)  until (s)  off the goal (m)
1          7.50      9.50      157.8              0.05
2          3.00     13.50      177.5              0.05

error on the map     RMS  largest
position (m)       0.005    0.011
heading (degrees)  0.082    0.298

It touched nothing, and was never nearer than 20 cm to a wall.
The log and the plots are in target/drive.
```

![The map of the office from above. A grey line goes into every room, and a blue one goes to the two goals](../../figures/drive.svg)

The output folder contains `track.svg`, `drive.mcap` and the map that the robot made, `map.yaml` and `map.pgm`, with
the `map.record` to [map on](#map-on) another day. A robot that [has the `map.yaml` of a map](#start-on-a-map-of-an-earlier-drive) makes none. **The same command produces the same
files, bit for bit, on the same machine.**

Goals where the 24 cm-wide robot does not fit are refused:

```text
error: can't go to 2.4,7.8: the robot doesn't fit where the goal is
```

A robot that loses its lidar stands still after 0.35 s, and goes on if the scans come back. After 10 s, it gives up:

```text
error: the robot stopped before its last goal: its lidar was silent
```

If its wheels fall silent, or it doesn't know its place to about half a metre any more, its autopilot stops it, too, and says why.

Inspect `drive.mcap` in 3D with [`brant-view`](view.md):

```bash
brant-view target/drive/drive.mcap
```

Unless you chose [another](navigation-frame.md), the log says that it is in a [local frame](../../concepts/frames-and-units.md#rooms): its positions are metres north, east and down of the
origin of the floor plan, and nowhere on the Earth. `/solution/wheels` is where the robot is by its wheels alone, and `/solution/autopilot`
where its navigation has it, with the lidar and all else.

The robot is driven by the same [`Commander`](../../concepts/missions.md) as an aircraft, in a local frame. The planner steers it while it
holds, and the collision guard is the last before the wheels.

## Limits

- **None of this has run on a real robot yet.** `Mapper` and `Guide` are hardware-agnostic and Brant has
  [drivers](../extending/drivers.md) for two lidars and one robot base, but all runs so far are simulated.
- **An IMU alone is not enough to map.** At least one odometry source is required alongside the lidar.

## Next

- Customize the lidar, collision guard, mapper or guidance law in Rust:
  - [Rooms and a lidar](../../learn/rooms/index.md)
  - [Stopping before a collision](../../learn/rooms/guard.md)
  - [Mapping an unknown building](../../learn/rooms/slam.md)
  - [Driving to a goal](../../learn/rooms/driving.md)
- Look up CLI options in the [command-line reference](../../reference/cli.md#brant-drive) and config keys in the
  [`drive` config reference](../../reference/config-drive.md).

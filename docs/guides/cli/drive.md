# Drive a robot through simulated rooms

Map an unknown floor plan with a simulated lidar robot and drive to one or more goals on the map it built.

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

Save repeatable goals, zones and sensor settings in a TOML file (`examples/drive.toml`, or generate one with
[`brant setup drive`](setup.md)):

```bash
brant drive examples/drive.toml
```

```toml
--8<-- "examples/drive.toml"
```

Command-line flags override the config file (`--to` replaces all goals in the file). See the
[`drive` config reference](../../reference/config-drive.md) for all keys and defaults.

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

### Set route preferences

The robot plans a route to each `[[goal]]` after mapping. Add `[route]` to set clearance from walls and closed zones,
how much room the guide prefers, a speed limit or how long the guide will keep trying without progress:

```toml
[route]
clearance_m = 0.05
margin_m = 0.25
speed_m_s = 0.4
patience_s = 10.0
```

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
compared against motion at that time). Sensors unusable indoors, such as GNSS, are refused.

In three seeds of the office drive above with a shaking BMI088 IMU, RMS map error changed little across sensor
combinations because the lidar does most of the work indoors:

| Sensors | Position | Heading |
|---|---|---|
| wheels | 0.6 to 1.9 cm | 0.09 to 0.15° |
| a camera | 0.8 to 1.8 cm | 0.13 to 0.16° |
| wheels and a camera | 1.0 to 1.7 cm | 0.10 to 0.16° |
| wheels and an IMU | 1.3 to 1.6 cm | 0.12 to 0.18° |
| wheels, a camera and an IMU | 0.8 to 1.1 cm | 0.08 to 0.11° |
| a camera and an IMU | 0.7 to 1.6 cm | 0.09 to 0.14° |

Use [`[sensors.tags]`](../extending/tags.md#locate-pictures-from-a-vehicle-config) to locate pictures against a surveyed
AprilTag map.

### Change the rooms

Copy the built-in office plan, edit walls (`[north, east]` polylines) and the mapping `way`, and pass `--rooms`:

```bash
cp crates/brant-world/plans/office.toml my-rooms.toml
brant drive --rooms my-rooms.toml --to 7.5,9.5
```

Lead `way` into every room without crossing walls; nothing stops the robot during the mapping pass.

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
and simulated rooms are unnecessary.

### Record hardware sensors

Use [`[source] kind = "hardware"`](../vehicle/hardware.md) to capture a GNSS receiver and IMU on Linux. The resulting
geodetic recording can be replayed with `brant fly` or `brant sail`.

## Check the result

`brant drive` prints goal accuracy, map error and [collision guard](../../learn/rooms/guard.md) interventions (the guard line
appears only when it stepped in):

```text
The drive took 176.7 s. In the first 132.2 s, the robot mapped "office".

goal  north (m)  east (m)  until (s)  off the goal (m)
1          7.50      9.50      157.6              0.05
2          3.00     13.50      176.7              0.04

error on the map     RMS  largest
position (m)       0.006    0.014
heading (degrees)  0.091    0.348

Times that the collision guard slowed the robot: 0. Stopped it: 1.
It touched nothing, and was never nearer than 6 cm to a wall.
The log and the plots are in target/drive.
```

![The map of the office from above. A grey line goes into every room, and a blue one goes to the two goals](../../figures/drive.svg)

The output folder contains `track.svg`, `map.yaml`, `map.pgm` and `drive.mcap`. **The same command produces the same
files, bit for bit, on the same machine.**

Goals where the 24 cm-wide robot does not fit are refused:

```text
error: can't go to 2.4,7.8: the robot doesn't fit where the goal is
```

Inspect `drive.mcap` in 3D with [`brant-view`](view.md):

```bash
brant-view target/drive/drive.mcap
```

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

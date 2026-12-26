# Drive

```bash
brant drive --to 7.5,9.5 --to 3,13.5
```

A small robot with a lidar is steered through an office that it doesn't know, and maps it. Then it drives to the two places that you
named, 7.5 m north and 9.5 m east, and 3 m north and 13.5 m east, by the map that it made. It takes a few seconds:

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

![The map of the office from above. A grey line goes into every room, and a blue one goes to the two goals](../figures/drive.svg)

It needs no ROS. The times are those of the simulation. What the robot knows of its place comes from its
wheels, which were measured a little wrong, and its lidar. "Off the goal" is where it truly was, and the second table compares its place on
its own map with the true one. A [collision guard](../rooms/guard.md) checks each command of the planner before it reaches the wheels, and
the line about it is only there if it stepped in.

The folder gets the plot above as `track.svg`, the map as `map.yaml` and `map.pgm`, and a log, `drive.mcap`.
**The same command gives the same files, bit for bit, on the same machine.** Another `--seed` gives other errors of the sensors.

## Send it somewhere else

Give `--to` a place on the plot, as often as you like. The robot is 24 cm wide, and doesn't go where it doesn't fit:

```text
error: can't go to 2.4,7.8: the robot doesn't fit where the goal is
```

## With a config file

What you want to do again fits into a file, with the sections that [`fly`](fly.md#the-config) has:

```bash
brant drive examples/drive.toml
```

```toml
--8<-- "examples/drive.toml"
```

What you say on the command line wins over the file: `--to` takes the place of all its goals.

## Close a part of the floor

A `[[zone]]` in the config file is closed, or slow if it has a speed. Name its corners in their order around it, `[north, east]` in metres:

```toml
[[zone]]
corners_m = [[5.5, 5.0], [5.5, 7.0], [6.4, 7.0], [6.4, 5.0]]

[[zone]]
corners_m = [[4.6, 10.0], [4.6, 12.0], [6.4, 12.0], [6.4, 10.0]]
speed_m_s = 0.2
```

The plot shows the first in red and the second in yellow. They hold for the drive to the goals. Whoever steers the robot while it maps doesn't
look at them. For more, see [closed and slow parts](../rooms/driving.md#closed-parts-slow-parts-and-robots-that-arent-round).

## Change the sensors

The robot has encoders on its wheels and a small lidar. `[sensors]` gives it others, with the
[sections that a flight has](fly.md#sensors), here or in a file of their own:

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

The robot is told how good its IMU is, and odometry says that of itself. It needs the lidar, to map, and at least one kind of odometry:
with an IMU alone, it got lost before its map was done. A sensor that it can't use in rooms, such as GNSS, is refused.

This is how far the robot was off on its map, RMS, in the drive at the top of this page with three seeds. The IMU is the default
one, a BMI088 that the robot shakes:

| Sensors | Position | Heading |
|---|---|---|
| wheels | 0.6 to 1.9 cm | 0.09 to 0.15° |
| a camera | 0.8 to 1.8 cm | 0.13 to 0.16° |
| wheels and a camera | 0.6 to 1.9 cm | 0.09 to 0.15° |
| wheels and an IMU | 1.3 to 1.6 cm | 0.12 to 0.18° |
| wheels, a camera and an IMU | 1.4 to 1.6 cm | 0.12 to 0.18° |
| a camera and an IMU | **4 to 8 cm** | **0.5 to 1.4°** |

The lidar does most of the work in rooms, so more sensors change little here. **A camera and an IMU without wheels are worse than the
camera alone.** Its odometry comes 40 ms late, and the estimator compares it with what the IMU says now. With `delay_s = 0.0` for the camera,
the two are at 1.3 to 2.0 cm.

## Change the rooms

Copy the office, move a wall or a desk, and drive through that:

```bash
cp crates/brant-world/plans/office.toml my-rooms.toml
brant drive --rooms my-rooms.toml --to 7.5,9.5
```

Each wall is a line through corners, `[north, east]` in metres. `way` is where somebody steers the robot while it maps. Lead it
into every room and not through a wall, because nobody stops it there.

## Look at the drive

`brant-view` shows the log [as it does that of a flight](view.md): the true way of the robot, the one by its wheels alone and the one on
its map, and what the lidar saw.

```bash
brant-view target/drive/drive.mcap
```

The log has all that the robot was given: each reading of its wheels, or of what it has in their place, and each scan. So you can try other settings of the
[`Mapper`](../rooms/slam.md) on the same drive. `brant_cli::drive::ScanRecord` reads the scans, and a mapper with the same settings
makes the same map of them, bit for bit. `strapdown replay` can't replay it, because its filters are built around an IMU.

## Change the robot, or steer it yourself

The command is short, and made of parts that you can use without it:

| To change | Look at |
|---|---|
| The lidar, beyond the two models of the config file: its noise, its range, how often it turns | [Rooms and a lidar](../rooms/index.md) |
| When it stops before a wall | [Stopping before a collision](../rooms/guard.md) |
| How it maps | [Mapping an unknown building](../rooms/slam.md) |
| How fast it drives and how much room it wants | [Driving to a goal](../rooms/driving.md) |

The last page has the whole loop from a scan to the wheels. To steer with a law of your own, put it in place of the `Guide` there.

## On a robot

`Mapper` and `Guide` don't know that they are in a simulator. On a robot, `LidarRobot` goes: your lidar's driver gives a `LaserScan`,
your wheels give their odometry, and the `Speeds` go to the motors. Brant has [drivers](../extending/drivers.md) for two kinds of lidar and for one robot base, and **none of this has run on a
real robot so far**.

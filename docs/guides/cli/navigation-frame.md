# Choose the frame to navigate in

Decide whether a simulated vehicle navigates on the Earth or in a frame of its own, such as a room or a harbour, and give it what it
needs there. The same section, `[navigation]`, and the same two flags do this for [`brant fly`](fly.md), [`brant drive`](drive.md) and
[`brant sail`](sail.md).

## Before you start

Install `brant` by following [Getting started](../../learn/getting-started.md#install), and have a config file that works, such as one
from [`brant setup`](setup.md).

| Frame | Positions | Use it if |
|---|---|---|
| `geodetic` | places on the Earth | the vehicle has GNSS, or its log has to say where on the Earth it was |
| `local` | metres north, east and up of an origin that you choose | nobody knows the latitude, or GNSS doesn't reach it: in a room, a hall or a harbour basin |

[Frames and units](../../concepts/frames-and-units.md#rooms) explains the two.

## Steps

### Choose the frame

Write it into the config file:

```toml
[navigation]
frame = "local"            # or "geodetic"
```

Without the section, `brant drive` is in a local frame, and `brant fly` and `brant sail` are on the Earth.

`--planar` and `--geodetic` win over the file. The first asks for a local frame, and what that means depends on the vehicle:

| Command | `--planar` | `--geodetic` |
|---|---|---|
| `brant fly` | a local frame. The navigation still has three dimensions | the default |
| `brant drive` | the default: the frame of the floor plan, in which the robot navigates on a plane | a level floor at a place on the Earth |
| `brant sail` | a local frame, in which the boat navigates on the plane of the water | the default |

### Fly or sail in a local frame

Name what shows the vehicle its position and its heading:

```toml
[navigation]
frame = "local"

[navigation.pose]
kind = "motion-capture"    # or "tags" or "flat-lidar"
```

Each kind has numbers of its own for its noise, its interval and its delay, and you can write others, such as `position_m = 0.01`. Only
what the source finds is simulated, and no pictures or scans.

The vehicle starts at the origin. To have it start elsewhere, add the place:

```toml
[navigation.start]
north_m = 2.0
east_m = 2.0
heading_deg = 90.0
```

It is told this. With `assigned = false`, it isn't, and has to find out by `[navigation.pose]`.

`[source.start]` and `date` can go, because they are about the Earth. So can `[sensors]`: a multirotor then has an IMU, a barometer and a
range finder, and a boat an IMU. GNSS and a magnetometer are refused.

- **A multirotor needs a `[mission]` or a `[mavlink]`.** Without `[navigation.pose]` it is lost, and comes down, within seconds. With a camera for `[[sensors.odometry]]`, its position gets worse much more slowly, and it can fly a short mission on that. A fixed-wing, legs, `[route]`, more than one
  IMU and [`brant doctor budget`](doctor.md) need the Earth.
- **A boat needs a `[mission]` or a `[mavlink]`, too.** Without `[navigation.pose]`, its position gets worse all the time, and much slower with
  `[[sensors.odometry]]`.
- **Without `[navigation.pose]`, the vehicle is told its start,** whatever `assigned` says. [Choose any sensors](any-sensors.md) has the limits
  on how uncertain it can be.

`examples/room.toml` is a whole flight, and `examples/harbour.toml` a trip:

```bash
brant fly examples/room.toml
brant sail examples/harbour.toml
```

```toml
--8<-- "examples/room.toml"
```

!!! danger "Never fly by a range finder alone where the floor isn't level"

    A `flat-lidar` shows no height. With `[sensors.range]` and no barometer beside it, the vehicle climbs over a table, and often no
    failsafe notices. If one does, its descent goes by the same wrong height: it can miss the landing, and the vehicle can climb again,
    without an end. `brant fly` warns of that. [Fly in a room](../extending/outside.md#fly-in-a-room) has the numbers.

### Place the fences

The two kinds of places in a [mission file](../../concepts/missions.md) count from different points in a local frame:

| In the mission file | On the Earth, from | In a local frame, from |
|---|---|---|
| waypoints and heights | where the vehicle is armed | where the vehicle is armed |
| corners of a `[[fence]]` | `[source.start]` | **the origin of the frame** |
| `floor_m` and `ceiling_m` of `[heights]` | `[source.start]` | **the origin of the frame** |

So a fence stays at the same walls wherever the vehicle starts. With the start above, 2 m north and 2 m east of the origin, a waypoint with
`north_m = 3.0` and `east_m = 0.0` is at `[5.0, 2.0]` for a fence. `brant fly` and `brant sail` refuse a mission that leads across one.

### Drive on the Earth

Say where the origin of the floor plan is. The north of the plan is that of the Earth:

```toml
[navigation]
frame = "geodetic"

[navigation.origin]
latitude_deg = 45.6
longitude_deg = 10.65
height_m = 112.0           # of the floor, above the ellipsoid
```

The simulated sensors then feel how the Earth turns, and `drive.mcap` has places on the Earth. The goals, the zones, `[map]` and the map that
the robot makes stay in metres on the floor plan, so a map is good for both frames.

Only here can the robot have `[sensors.gnss]`, and it doesn't need it: see [Drive outdoors](drive.md#drive-outdoors).

### Start a drive elsewhere

In a local frame, `[navigation.start]` puts the robot somewhere else than the `start` of the floor plan, and tells it so. With
[`[map]`](drive.md#start-on-a-map-of-an-earlier-drive), it is an error: the pose in there is what the robot is told.

### Use one file for both frames

A file can have what each frame needs, and the flag then chooses. Say `frame = "local"` in it, and keep `[source.start]` and `date`, or
`[navigation.origin]` for a drive. What the chosen frame doesn't use is named:

```text
warning: not used, because this navigates in a local frame, which is nowhere on the Earth: `[source.start]`, `date` in `[source]`
```

That doesn't work for a file with `[sensors.gnss]`, `[sensors.mag]`, `[sensors.airspeed]`, `gnss_outage`, `mag_outage` or `most_imu_noise`:
a local frame refuses these, with `--planar` too. Leave out `[sensors]`, and each frame has its usual sensors, or keep two files.

Without a flag, a file that is for the Earth and has `[navigation.pose]`, a start or an outage in `[navigation]` is refused, because it
says two things.

## Check the result

The output is the same in both frames. This is the end of the flight in the room:

```text
measurements  accepted  forced  rejected  unused
heading            765       0         0       1
range finder      1595       0        11       0
barometer          801       0         2       0
position           765       0         0       0
```

It has positions, and no GNSS. [`brant doctor`](doctor.md) says of its log that it is "in a local frame, nowhere on the Earth".

If the frame lacks something, the error names it. `brant fly examples/room.toml --geodetic` ends with this:

```text
error: [source.start]: it is missing. On the Earth, the start needs `latitude_deg`, `longitude_deg`, `height_m` and `course_deg`. A vehicle in a room or a harbour without GNSS has none: use `--planar`, or `frame = "local"` in `[navigation]`, and `[navigation.pose]`
```

## Limits

- **Only simulated vehicles have moved in either frame.** The errors of a real source of poses last longer than from one fix to the next.
- **`most_imu_noise` in `[arming]` is refused in a local frame,** because nothing measures the noise there.
- **Of `[estimator]`, a local frame only uses** the `name`, the noise of the IMU and, for a multirotor, that of the barometer. The `kind` has
  to be `"ekf"`.
- **Log replay uses the frame in the recording.** Use [`brant drive --replay`](drive.md) to replay lidar and odometry from a drive.
  The filters in [`brant doctor compare`](doctor.md) and the drift analysis in `brant doctor outage` use geodetic flight logs.
- **Frame overrides apply to simulations.** Hardware recording takes its position from its sensors, and replay takes its frame
  from the log.

## Next

- [Fly in a room](../extending/outside.md#fly-in-a-room) and [sail without GNSS](../extending/outside.md#sail-without-gnss) with code of your
  own.
- [In a room or a harbour](../../concepts/missions.md#in-a-room-or-a-harbour): what happens when a sensor stops, and how much room that takes.
- Look up every key in the config references of [`fly`](../../reference/config-fly.md), [`drive`](../../reference/config-drive.md) and
  [`sail`](../../reference/config-sail.md).

# Fly from QGroundControl

Connect a simulated Brant vehicle to [QGroundControl](https://qgroundcontrol.com) over MAVLink to watch it on the map,
upload a mission, arm it and command holds or returns.

## Before you start

Install `brant` by following [Getting started](../../learn/getting-started.md#install) and install
[QGroundControl](https://qgroundcontrol.com) on the same computer.

## Steps

### Fly a mission

1. Start QGroundControl and `brant fly` on the same computer, in any order:

   ```bash
   brant fly examples/qgroundcontrol.toml
   ```

   For a fixed-wing aircraft, copy `[mavlink]` into `examples/demo/fixed-wing.toml` in place of its `[mission]`. A boat
   takes it the same way in `examples/sail.toml`, with `brant sail`, and a robot in place of its goals in
   `examples/drive.toml`, with `brant drive`. See the [`fly` config reference](../../reference/config-fly.md) for
   `[mavlink]` keys.

2. In QGroundControl, open *Plan*, click on the vehicle to set home, add a take-off, waypoints and a return, then click
   *Upload*.
3. Return to the flight view, click *Ready* and hold *Arm*. A multirotor takes off immediately; a fixed-wing launches 1 s
   after arming.

### Buttons for Brant

QGroundControl enables its built-in *Return*, *Pause* and *Start Mission* buttons only for PX4 and ArduPilot. To add
Brant's own actions:

1. Copy `examples/qgroundcontrol-actions.json` to `Documents/QGroundControl/MavlinkActions`.
2. Select it under *Fly View* settings -> *MAVLink Actions* and restart QGroundControl.

*Actions* on the left then provides *Hold*, *Continue*, *Return* (retracing the [mission](../../concepts/missions.md) at
80 m or higher, shown as "Safe Recovery") and *Land*.

### Fly with a joystick

1. In QGroundControl, enable a joystick, or the virtual joystick in the application settings. For its throttle, choose
   *Full down stick is zero throttle*, so that the middle means neither up nor down. A multirotor ignores the throttle until it has been there once.
2. Upload a mission and arm. The shortest that leaves time is a take-off and a loiter of ten minutes.
3. Choose *Hold*, then move the sticks.

A stick is a speed over the ground: 5 m/s and 2 m/s up or down for a multirotor with the stick all the way over, 1.5 m/s
for a boat and 0.5 m/s for a robot, which its collision guard still stops before a wall. In the
middle, the vehicle holds its place. **If the link is lost, it brakes after half a second and holds.** *Continue* goes on
with the mission, and *Return* and *Land* work at any time. A return is a climb and then a straight line, also across a fence.

### Pause it, or let it run faster

`speed` in the section `[mavlink]` says how many seconds of the vehicle pass in one real second. With `--pace-from-stdin`,
`brant fly`, `brant drive` and `brant sail` also obey lines that are typed while they run: `pause`, `go on`, `speed 4` and `stop`.
While the time is held, the vehicle is silent, and QGroundControl says that the connection is lost. It doesn't hear what is sent to
it then: give an order again after `go on`. If the standard input ends, the run stops, so that it doesn't go on for ever when the
program that started it is gone. The log up to there stays.

A vehicle that is steered by hand brakes after half a second of *its* time without a word from the sticks. At `speed 10`, that is
50 ms, so stay at 5 or less while you steer.

### Positions from another program

To feed visual odometry or motion capture over MAVLink `ODOMETRY` messages to the `listen` address, set the local origin
in the config:

```toml
[mavlink.odometry]
latitude_deg = 47.397742
longitude_deg = 8.545594
height_m = 488.0            # above the ellipsoid
```

A vehicle in a [local frame](navigation-frame.md) needs no such origin: `[mavlink.odometry]` alone is enough. Send:

- **Positions** in `LOCAL_NED`, from that origin. A program that counts from where it was started sends `LOCAL_FLU` with z up, or
  `LOCAL_FRD` with z down, and needs a `[mavlink.odometry.start]`: see [Connect visual odometry](../extending/visual-odometry.md).
- **Velocities** in `BODY_FRD` or in the frame of the positions, if you have them.
- **Covariances.** For a program that has none, state `position_sigma_m`, `velocity_sigma_m_s` and `attitude_sigma_deg`. What has no
  uncertainty from either isn't used. The heading is used when it has one, and allows a vehicle
  [without a magnetometer](../extending/outside.md#without-a-magnetometer) to start.
- **Times** on the vehicle's clock, which `TIMESYNC` tells.
- **A component ID** that matches the [ranking](../../concepts/position-sources.md#which-source-goes-first) of the source.
- **A new `reset_counter`** when the program begins anew.

## Check the result

After starting `brant fly`, the vehicle appears on QGroundControl's map as "Not Ready" until a mission is uploaded, then
switches to "Ready" and flies the uploaded mission:

![QGroundControl shows the x500 on its way round a square of 120 m](../../figures/qgroundcontrol.png)

At the end of the return, the vehicle lands, disarms, exits 5 s later and writes `track.svg`, `height-airspeed.svg` and
`flight.mcap` like any other [`brant fly`](fly.md#check-the-result) run.

In a test where GNSS fails permanently at 60 s, a 10 Hz `ODOMETRY` source (0.1 m accuracy) keeps the estimated and true
tracks aligned:

![Seen from above. The estimated track and the true one lie on each other all the way](../../figures/odometry.svg)

Without that source, the estimate drifts 331 m off before the vehicle detects lost navigation and lands in place:

![The same mission without the source: the estimated track leaves the true one, by 331 m at the end](../../figures/without_odometry.svg)

## Limits

Brant refuses unsupported MAVLink commands with a reason shown in QGroundControl; nothing is silently ignored:

- **Mission heights must be relative to start** (QGroundControl's default). On-the-spot loiters cannot change altitude.
- **Supported mission items** are take-offs, waypoints, timed loiters, returns and landings (at most 32). Speed items,
  camera triggers, surveys requiring them and QGroundControl's fixed-wing landing pattern are refused.
- **No fences over MAVLink.** Name a mission file with `[[fence]]` or `[heights]` as `fences` in `[mavlink]`: those hold,
  and its items aren't flown.
- **No rally points or "go to" commands.**
- **Only the settings of `[guidance]` are parameters.** A ground station reads them at any time, and sets them while the
  vehicle is disarmed: `GUID_LOOKAHEAD`, `GUID_INT_GAIN`, `GUID_APPROACH` and `GUID_GAIN`, whichever the chosen law has,
  in the units of the config file. A value has to be within ten times that of the vehicle or of the config, so that a slip
  of the finger is refused. Set them before you arm: a run is over after its one flight. They aren't written back to the
  config file, and the other settings live only there.
- **Position source priority cannot be changed over MAVLink** so a link peer cannot disable GNSS.
- **MAVLink has no authentication.** Anyone who can reach `listen` can command the vehicle; the example binds only to
  localhost.
- **QGroundControl plans only on the Earth.** A vehicle in a [local frame](../../concepts/frames-and-units.md#rooms), such as
  in a room, takes missions in `MAV_FRAME_LOCAL_NED`, which another program has to write. A robot in `brant drive` can be
  on the Earth with `[navigation.origin]`.

## Next

- Use [`brant::mavlink`](https://github.com/jbrodovsky/brant/tree/main/crates/brant/src/mavlink) directly over a
  [microcontroller link](../extending/firmware.md) (it has no sockets or clock of its own).
- Read [Sources of positions](../extending/outside.md) for external position ranking.
- Look up `[mavlink]` keys in the [`fly` config reference](../../reference/config-fly.md).

# Fly a simulated aircraft

Run a simulated multirotor or fixed-wing aircraft with its sensors and autopilot from a TOML config file. Use
[`brant sail`](sail.md) for a boat.

## Before you start

Install `brant` by following [Getting started](../../learn/getting-started.md#install). Start from one of the example configs in
`examples/` or generate your own with [`brant setup`](setup.md):

| File | What flies |
|---|---|
| `examples/demo/multirotor.toml` | the x500 through a mission, from the ground, with a GNSS outage |
| `examples/demo/fixed-wing.toml` | the Aerosonde through the same mission |
| `examples/three-imus.toml` | the x500 through the same mission with [three IMUs](multiple-imus.md), of which one fails |
| `examples/three-receivers.toml` | the same with [three GNSS receivers](multiple-receivers.md), of which one goes wrong |
| `examples/multirotor.toml` | the x500 along three lines and an orbit, from the air, in gusts |
| `examples/fixed-wing.toml` | the Aerosonde along two lines and one and a half circles |
| `examples/room.toml` | the x500 round a square in a [room](navigation-frame.md), without GNSS |
| `examples/visual-odometry.toml` | the x500 waits in that room for the poses of [another program](../extending/visual-odometry.md) |
| `examples/lidar-odometry.toml` | the same for the poses of a [3D lidar](../extending/lidar-odometry.md) |

## Steps

### Run a flight

Pass a config file to `brant fly`:

```bash
brant fly examples/multirotor.toml
```

To compare runs with different sensor noise and gusts without copying the config, override `--seed` and `--output`:

```bash
brant fly examples/multirotor.toml --seed 2 --output target/second
```

See the [command-line reference](../../reference/cli.md#brant-fly) for all options, including `--json`.

### Choose the vehicle, path and autopilot parts

Here is a complete mission config (`examples/demo/multirotor.toml`):

```toml
--8<-- "examples/demo/multirotor.toml"
```

Instead of `[mission]`, a config can specify `[[leg]]` entries (`"line"` or `"orbit"`) in the air:

```toml
[[leg]]
kind = "line"
north_m = 100
east_m = 0
height_m = 260
speed_m_s = 5

[[leg]]
kind = "orbit"
north_m = 100
east_m = 30
height_m = 260
speed_m_s = 5
radius_m = 30
direction = "right"
turns = 1.5
```

Swap the filter in `[estimator]`, the path law in `[guidance]` or the attitude law in `[controller]`. See the
[`fly` config reference](../../reference/config-fly.md) for all keys, choices, units and defaults. Anything the vehicle
cannot fly is refused before start with a message stating what is possible.

### Change how quickly the vehicle responds

Two sections have the gains of the autopilot. What you leave out is that of the vehicle, so state only what you want to change:

```toml
[vehicle]
kind = "multirotor"

[vehicle.response]
position_time_s = 0.5
velocity_time_s = 0.16
approach_speed_m_s = 2.5

[controller]
kind = "geometric"
attitude_gain_n_m_per_rad = 4.0
rate_gain_n_m_s_per_rad = 0.6
```

| | Multirotor | Fixed-wing aircraft |
|---|---|---|
| `[vehicle.response]` | `position_time_s`, `velocity_time_s`, `wind_time_s`, `approach_speed_m_s` | `course_time_s`, `height_time_s`, `airspeed_time_s`, `learning_time_s`, `climb_gain` |
| `[controller]` | attitude and rate gain, and with `kind = "pid"` an integral gain | the same |

The numbers depend on each other, because a vehicle has to tilt before it can move. Those that would make it swing or miss its place
are refused before the start:

```text
error: [controller]: attitude_gain_n_m_per_rad: 2 is too low for a `velocity_time_s` of 0.2 in `[vehicle.response]`, which takes 2.170. The vehicle has to tilt before it can move
```

A multirotor also needs enough damping, which its rate gain gives and its integral gain takes away:

```text
error: [controller]: rate_gain_n_m_s_per_rad: 0.15 is too low beside the other gains. The vehicle would swing, with a damping of 0.29, and it needs 0.4
```

That is the least that it takes. The checks know nothing of the air, which damps an aircraft with wings and also holds its nose, so
gains that pass can still be too weak for one. Compare them with the usual gains on your mission.

### Tell the estimator how good its start is

`[start_uncertainty]` has the standard deviations with which the estimator begins. They are only what it believes. The simulated
start and the biases of the simulated sensors stay the same, so this shows what an estimator does that trusts them too much or too
little:

```toml
[start_uncertainty]
heading_deg = 10.0
gyro_bias_rad_s = 0.005
```

`position_m`, `velocity_m_s`, `tilt_deg` and `heading_deg` are for `[[leg]]`, which begins in the air. With a mission, the vehicle
measures them on the ground, and only the biases of its sensors are left to state. Without GNSS or a magnetometer it can't, and
[is told](any-sensors.md#say-what-nothing-measures) its position or its heading. Those of its
gyroscopes and its barometer it measures, too. What you state for the gyroscopes then helps it to tell a bias from a movement.
Only a simulation takes this table. A replay begins as its log does, so `brant` refuses the table there, also with `--replay`.

### Plan a route around hills and fences

In a simulation config, use `[route]` in place of `[mission]`, `[[leg]]` or `[mavlink]`. Brant plans an outbound route
and a return to the take-off point, then flies the resulting mission. Run the fixed-wing route example from the
repository checkout:

```bash
brant fly examples/planned-flight.toml
```

The flight config names a separate route file:

```toml
[route]
file = "examples/route.toml"
```

Use the same vehicle and ground height in the route and flight configs. For an inline route, set `clearance_m` and
`take_off_height_m` under `[route]`, set north, east, height, `loiter_s` and `loiter_radius_m` in `[route.goal]`, and
give planning bounds in `[route.ground]`. Add `[[route.hill]]` and `[[route.fence]]` entries where needed. Heights in
the goal and hills are relative to the start. See the [flight config reference](../../reference/config-fly.md) for
inline route settings and the [route file reference](../../reference/config-plan.md) for a separate file.

### Configure sensors

Add `[sensors]` sections to specify what the vehicle carries. Both the simulator and the estimator read the same numbers:

```toml
[sensors.imu]
model = "icm42688p"        # or a grade, such as "tactical"

[sensors.gnss]
position_ned_m = [1.5, 1.5, 3.0]
delay_s = 0.1

[sensors.baro]
```

Each present section enables that sensor, even with no keys (the snippet above omits a magnetometer). Without `[sensors]`,
the vehicle gets the default sensors it needs.

To share a sensor set across flights, point `[sensors]` at a separate file:

```toml
[sensors]
file = "examples/sensors.toml"
```

```toml
--8<-- "examples/sensors.toml"
```

To model GNSS errors that persist for minutes rather than resetting on every fix, add `lasting` under `[sensors.gnss]`:

```toml
[sensors.gnss]
lasting = { position_ned_m = [1.5, 1.5, 3.0], time_constant_s = 300 }
```

The estimator is informed of `lasting` and inflates its uncertainty accordingly. Without `[sensors]`, the estimator assumes
lasting errors equal to the per-fix noise; for a simulated receiver with no lasting errors, set
`gnss_lasting_error_ned_m = [0, 0, 0]` in `[estimator]`.

To test estimator mismatch, repeat a sensor key under `[estimator]`: the estimator uses its own value while the simulated
sensor keeps the value under `[sensors]`. See the [`fly` config reference](../../reference/config-fly.md) for all sensor
models and keys.

### Fly in a room

Add `[navigation]` with `frame = "local"`, or pass `--planar`, to fly without GNSS and without a place on the Earth, as
`examples/room.toml` does. [Choose the frame](navigation-frame.md) says what the flight needs then.

To locate pictures against a surveyed AprilTag map, add [`[sensors.tags]`](../extending/tags.md#locate-pictures-from-a-vehicle-config).

### Replay a flight

Rerun a recorded flight through one estimator. From the repository checkout, generate the demo flight and replay it
with the default EKF:

```bash
brant fly examples/demo/multirotor.toml
brant fly --replay target/demo/multirotor/flight.mcap --output target/replay
```

To keep the input and estimator settings together, save a replay config and pass it to `brant fly`:

```toml
[source]
kind = "recording"
path = "target/demo/multirotor/flight.mcap"

[estimator]
kind = "ukf"

[output]
folder = "target/replay"
```

`--replay` can override the input path when running with a config. The summary shows how the estimator handled
measurements, and the output folder holds `replay.mcap` and `track.svg`. To compare several estimators on one
recording or withhold fixes, use [`brant doctor compare`](doctor.md#compare-filters-on-a-recording).

### Record hardware sensors

Use [`[source] kind = "hardware"`](../vehicle/hardware.md) to record a connected IMU on Linux, with or without a GNSS receiver.

## Check the result

`brant fly` prints a summary table and writes three files to the configured output folder: `track.svg`,
`height-airspeed.svg` and `flight.mcap`.

```text
navigation error      RMS  largest  RMS in standard deviations
position (m)        0.828    3.368                        0.98
velocity (m/s)      0.122    0.455                        0.93
attitude (degrees)  0.873    2.460                        1.24
```

**Check the last column to see whether the estimator knows how wrong it is.** Values near `1` mean the filter is
well-calibrated. Much larger values mean the filter is overconfident and its noise settings are too low.

If a flight ends badly, older outputs in the folder are left untouched and the failed log is written to
`failed-flight.mcap`.

For a planned flight, the output folder also contains `mission.toml`. If the route is infeasible, `brant fly`
reports what blocked it before the simulation starts.

## Limits

- **On the Earth, a flight from the ground needs `mag` and `gnss`** to establish heading and position before take-off, and is refused
  without them.
- **A flight needs an IMU.** `[[sensors.odometry]]` (up to two, such as wheels and a camera) shows the estimator how fast the
  vehicle moves, but doesn't replace the IMU as it can in a [drive](drive.md).
- **The simulator ground is flat.** Hills constrain route planning. The resulting flight runs over flat terrain.
- **Flight replay uses IMU 0.** See [late GNSS fixes](late-gnss.md) to configure handling of delayed measurements.

## Next

- [Put walls, buildings and hills](surroundings.md) around the vehicle.
- Use [a sensor of your own](own-parts.md).
- Configure [a noisier IMU](noisy-imu.md), [several IMUs](multiple-imus.md), [several GNSS receivers](multiple-receivers.md) or [late GNSS fixes](late-gnss.md).
- [Look at the flight](view.md) in 3D, including while it runs.
- [Fly from QGroundControl](qgroundcontrol.md) or [compare filters](doctor.md#compare-filters-on-a-recording) on a
  recording.
- Look up every CLI option in the [command-line reference](../../reference/cli.md#brant-fly) and every config key in the
  [`fly` config reference](../../reference/config-fly.md).

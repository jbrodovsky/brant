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
| `examples/multirotor.toml` | the x500 along three lines and an orbit, from the air, in gusts |
| `examples/fixed-wing.toml` | the Aerosonde along two lines and one and a half circles |
| `examples/room.toml` | the x500 round a square in a [room](navigation-frame.md), without GNSS |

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

## Limits

- **On the Earth, a flight from the ground needs `mag` and `gnss`** to establish heading and position before take-off, and is refused
  without them.
- **Odometry is not used in flight yet.** `[[sensors.odometry]]` (up to two, such as wheels and a camera) is simulated and
  logged, but the flight estimator propagates with an IMU and refuses a flight without one.
- **The simulator ground is flat** and results are simulated; do not treat them as hardware flight tests.

## Next

- [Put walls, buildings and hills](surroundings.md) around the vehicle.
- Configure [a noisier IMU](noisy-imu.md), [several IMUs](multiple-imus.md) or [late GNSS fixes](late-gnss.md).
- [Look at the flight](view.md) in 3D, including while it runs.
- [Plan a mission](plan.md) around fences and hills, [fly from QGroundControl](qgroundcontrol.md) or
  [replay the log](replay.md) with another filter.
- Look up every CLI option in the [command-line reference](../../reference/cli.md#brant-fly) and every config key in the
  [`fly` config reference](../../reference/config-fly.md).

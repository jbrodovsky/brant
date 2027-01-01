# Record real sensors on Linux

Read a GNSS receiver and an IMU attached to a Linux computer (such as a Raspberry Pi), navigate live with them and write a
replayable `.mcap` log.

## Before you start

Install `brant` on Linux by following [Getting started](../../learn/getting-started.md#install) and connect supported sensors:

| Sensor | Supported hardware | Connection |
|---|---|---|
| GNSS | u-blox M9, M10 or F9 | USB or serial port |
| IMU | ICM-42688-P | SPI (enable SPI with `raspi-config` on a Raspberry Pi) |
| Motion capture (optional) | OptiTrack Motive with a streamed rigid body | UDP over the local network |

Ensure your user can open both devices (typically the `dialout` and `spi` groups).

## Steps

1. Create `hardware.toml` with the device paths and IMU axes. The same source config works with
   [`brant fly`](../cli/fly.md), [`brant drive`](../cli/drive.md) and [`brant sail`](../cli/sail.md).

   ```toml
   [source]
   kind = "hardware"

   [source.gnss]
   port = "/dev/ttyACM0"

   [source.imu]
   bus = "/dev/spidev0.0"
   x_axis = "forward"
   y_axis = "left"

   [output]
   folder = "target/hardware"
   ```

   If you know the initial heading, put `heading_deg` and `heading_sigma_deg` under `[source.start]`. Otherwise the
   estimator determines it once the vehicle accelerates or turns.

   To also record motion capture, add `[source.mocap]`. Use the receiver computer's network interface address,
   the Motive computer's address and the streaming ID of the rigid body. Set the hall origin's latitude,
   longitude and height above the WGS84 ellipsoid. Set `x_axis_deg` to the direction of the Motive X axis,
   clockwise from north.

   ```toml
   [source.mocap]
   interface = "192.168.0.10"
   motive = "192.168.0.20"
   rigid_body = 1
   latitude_deg = 45.0
   longitude_deg = 10.0
   height_m = 250.0
   x_axis_deg = 0.0
   ```

   Motive defaults to UDP port 1510 and a Y-up frame. Change `motive_port` or set `up = "z"` when needed.
   If the rigid body origin is offset from the IMU, set `lever_arm_m` in vehicle forward, right and down axes.
   The default measurement standard deviations are 5 mm for position and 1° for heading, configurable with
   `position_sigma_m` and `heading_sigma_deg`. The receiver still needs GNSS to align.

2. Start recording and let the vehicle stand still for 10 s while the estimator aligns tilt and gyroscope bias and the
   receiver acquires fixes. If it can't stand, as a boat on the water, speed up and turn until the status line says that it navigates:

   ```bash
   brant fly hardware.toml
   ```

3. Press `Ctrl-C` to finish cleanly and close the log.

## Check the result

Status lines report alignment progress and live navigation:

```text
    5.0 s  Not navigating yet: the vehicle has stood for only 2 s, and has to for 10 s
   10.0 s  Not navigating yet: the vehicle has stood for only 7 s, and has to for 10 s
   12.1 s  Navigating. 45.000000, 10.000000, 0.0 m (+-2.8 m), 0.0 m/s, heading not known yet
   17.1 s  45.000000, 10.000000, -0.0 m (+-0.3 m), 0.0 m/s, heading not known yet
   22.1 s  45.000013, 10.000051, 0.0 m (+-0.2 m), 4.1 m/s, heading 70 deg (+-1)
```

The output folder contains `flight.mcap`, `drive.mcap` or `sail.mcap`, according to the vehicle command. The recorder
logs raw measurements before alignment. Use [`brant doctor check`](../cli/doctor.md#check-a-flight-log) to inspect the log,
or `brant_logs::read_events` to read the events in Rust. If a sensor disconnects, the recorder reports the fault and
reinitializes the sensor when it returns. If the estimator fails, stand still for another 10 s, or speed up and turn, to start a new run.

Replay a GNSS and IMU hardware capture with `fly` or `sail` using matching estimator settings. For the default hardware
settings, save this as `replay.toml` and run `brant fly replay.toml`:

```toml
[source]
kind = "recording"
path = "target/hardware/flight.mcap"

[estimator]
kind = "ekf"
imu = "icm42688p"
late_measurements = "rollback"

[output]
folder = "target/replay"
```

## Limits

- **Hardware mode records sensors and estimates position on Linux.** It sends no actuator commands. The recording path
  has been exercised with simulated devices that send the same bytes.
- **Stop with `Ctrl-C`.** Sudden power loss leaves the log unclosed so other commands refuse to read it. Existing output
  files are never overwritten.
- **Engine or motor vibration** exceeds the IMU's intrinsic noise. Set `imu_noise_scale` so the estimator does not
  overtrust the IMU; if the engine runs at startup, it also affects standstill detection.
- **`latency_s` is an estimate** until measured: a 50 ms error shifts position by 0.5 m at 10 m/s.
- **No barometer, magnetometer or lidar** recording is supported yet.

## Next

- Inspect the recording with [`brant doctor check`](../cli/doctor.md#check-a-flight-log) or
  [`brant doctor outage`](../cli/doctor.md#measure-drift-without-gnss).
- Look up hardware source settings in the [flight](../../reference/config-fly.md),
  [drive](../../reference/config-drive.md) or [sail](../../reference/config-sail.md) config reference.

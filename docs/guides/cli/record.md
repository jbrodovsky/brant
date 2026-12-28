# Record real sensors on Linux

Read a GNSS receiver and an IMU attached to a Linux computer (such as a Raspberry Pi), navigate live with them and write a
replayable `.mcap` log.

!!! warning "No real device has been recorded yet"
    This is tested with simulated devices that send the same bytes. If you try it on a real one, please
    [tell us](https://github.com/jbrodovsky/brant/issues) how it went.

## Before you start

Install `brant` on Linux by following [Getting started](../../learn/getting-started.md#install) and connect supported sensors:

| Sensor | Supported hardware | Connection |
|---|---|---|
| GNSS | u-blox M9, M10 or F9 | USB or serial port |
| IMU | ICM-42688-P | SPI (enable SPI with `raspi-config` on a Raspberry Pi) |

Ensure your user can open both devices (typically the `dialout` and `spi` groups).

## Steps

1. Generate a starter sensor config and edit the ports and chip orientation:

   ```bash
   brant setup record -o sensors.toml
   ```

   ```toml
   [gnss]
   port = "/dev/ttyACM0"

   [imu]
   bus = "/dev/spidev0.0"
   x_axis = "forward"
   y_axis = "left"
   ```

   ??? note "Every option"

       ```toml
       --8<-- "crates/brant-cli/templates/record.toml"
       ```

2. Start recording and let the vehicle stand still for 10 s while the estimator aligns tilt and gyroscope bias and the
   receiver acquires fixes:

   ```bash
   brant record sensors.toml -o drive.mcap
   ```

   If you already know the initial heading, set it under `[start]`; otherwise heading resolves once the vehicle
   accelerates or turns.

3. Press `Ctrl-C` to finish cleanly and close the log file.

See the [command-line reference](../../reference/cli.md#brant-record) for all options.

## Check the result

Status lines report alignment progress and live navigation:

```text
    5.0 s  Not navigating yet: the vehicle has stood for only 2 s, and has to for 10 s
   10.0 s  Not navigating yet: the vehicle has stood for only 7 s, and has to for 10 s
   12.1 s  Navigating. 45.000000, 10.000000, 0.0 m (+-2.8 m), 0.0 m/s, heading not known yet
   17.1 s  45.000000, 10.000000, -0.0 m (+-0.3 m), 0.0 m/s, heading not known yet
   22.1 s  45.000013, 10.000051, 0.0 m (+-0.2 m), 4.1 m/s, heading 70 deg (+-1)
```

Raw measurements before alignment are also logged (`brant doctor` inspects them and `brant_logs::read_events` exposes them
in Rust). If a receiver cable is unplugged or the IMU loses power, `record` keeps logging, reports the fault and
reinitializes the sensor when it returns; if the estimator fails, the vehicle must stand still for 10 s again to start a
new run.

Replaying `drive.mcap` with matching settings reproduces the live solution bit for bit:

```toml
[source]
kind = "recording"
path = "drive.mcap"

[[estimator]]
kind = "ukf"
imu = "icm42688p"
late_measurements = "rollback"

[output]
folder = "target/replay"
```

## Limits

- **Stop with `Ctrl-C`.** Sudden power loss leaves the log unclosed so other commands refuse to read it. Existing output
  files are never overwritten.
- **Engine or motor vibration** exceeds the IMU's intrinsic noise. Set `imu_noise_scale` so the estimator does not
  overtrust the IMU; if the engine runs at startup, it also affects standstill detection.
- **`latency_s` is an estimate** until measured: a 50 ms error shifts position by 0.5 m at 10 m/s.
- **No barometer, magnetometer or lidar** recording is supported yet.

## Next

- Inspect the recording with [`brant doctor`](doctor.md), [`brant outage`](outage.md) or [`brant replay`](replay.md).
- Look up all `brant record` options in the [command-line reference](../../reference/cli.md#brant-record).

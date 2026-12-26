# Record

!!! warning "No real device has been recorded yet"
    This is tested with simulated devices that send the same bytes. If you try it on a real one, please
    [tell us](https://github.com/jbrodovsky/brant/issues) how it went.

`record` reads a GNSS receiver and an IMU that are connected to a Linux computer, such as a Raspberry Pi. It navigates with them, and
writes a log that you can replay with other filters.

```bash
brant setup record -o sensors.toml
brant record sensors.toml -o drive.mcap
```

## Connect the sensors

| | What | How |
|---|---|---|
| GNSS | u-blox M9, M10 or F9 | USB, or a serial port |
| IMU | ICM-42688-P | SPI, which on a Raspberry Pi has to be switched on with `raspi-config` |

Say in the file which ports they are at, and how the chip sits in the vehicle:

```toml
[gnss]
port = "/dev/ttyACM0"

[imu]
bus = "/dev/spidev0.0"
x_axis = "forward"
y_axis = "left"
```

Your user has to be allowed to open both. On most systems, the groups `dialout` and `spi` are for that.

??? note "Every option"

    ```toml
    --8<-- "crates/brant-cli/templates/record.toml"
    ```

## Record

**Let the vehicle stand for 10 s at first.** The estimator finds the tilt and the bias of the gyroscope meanwhile, and the receiver its
first fixes. A line now and then says how far it is. This is a simulated car:

```text
    5.0 s  Not navigating yet: the vehicle has stood for only 2 s, and has to for 10 s
   10.0 s  Not navigating yet: the vehicle has stood for only 7 s, and has to for 10 s
   12.1 s  Navigating. 45.000000, 10.000000, 0.0 m (+-2.8 m), 0.0 m/s, heading not known yet
   17.1 s  45.000000, 10.000000, -0.0 m (+-0.3 m), 0.0 m/s, heading not known yet
   22.1 s  45.000013, 10.000051, 0.0 m (+-0.2 m), 4.1 m/s, heading 70 deg (+-1)
```

**What the sensors measure before that is kept too,** so a recording without a start isn't lost. A replay passes over it, but
[`brant doctor`](doctor.md) looks at it, and `brant_logs::read_events` gives it to a Rust program, for example to find another start.

**The heading shows once the vehicle speeds up or turns,** as neither sensor measures it. If you know it, state it under `[start]`.

**Ctrl-C ends the recording.** Without that, for example if the computer loses its power, the log has no end, and other commands refuse
to read it. A log is never replaced.

## When a sensor fails

The recording goes on, and says what is wrong. A receiver whose cable was pulled, or a chip that lost its power, is set up again when it
is back. Without the IMU there is no position. If the estimator itself fails, the vehicle has to stand for 10 s again. Meanwhile
the log keeps what the sensors measure, and then goes on with another run.

## Use the log

[`brant doctor`](doctor.md) says whether something is wrong in it, and [`brant outage`](outage.md) how far the navigation would have
drifted without GNSS. For other filters or settings, name it in a config for strapdown's own tool:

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

With the settings of the recording, a replay gives the same solution, bit for bit.

## Limits

- **An engine or motors shake the IMU** far more than its own noise. Set `imu_noise_scale` for that, or the estimator trusts the IMU too
  much. If the engine runs at the start, it is also what decides whether the vehicle counts as standing.
- **`latency_s` is a guess** until you have measured it: how long the receiver calculates. An error of 50 ms puts the vehicle 0.5 m off at
  10 m/s.
- **No barometer and no magnetometer** can be read yet, and no lidar goes into the log.

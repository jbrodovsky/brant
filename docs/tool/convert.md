# Convert

`convert` turns a flight log of PX4 or ArduPilot into one that
[`strapdown replay`](https://github.com/jbrodovsky/strapdown-rs/tree/v2) can run through other filters. So you can try a filter
of your own, or other noise settings, on flights that you already have. It can also write [a table](#as-a-table) for analysis.

```bash
brant convert flight.ulg -o target/flight.mcap
```

It prints what it wrote. This is a public log of PX4:

```text
segments: 1
IMU samples: 60194 at 200 Hz
gaps: 0
GNSS fixes: 1525
dropped fixes: 37
barometer samples: 1526 at 6 Hz
magnetometer samples: 611 at 2 Hz
airspeed samples: 0
skipped samples: 0
GNSS delay: 110 ms (EKF2_GPS_DELAY)
heights: above the ellipsoid
```

Then name the file in a config for strapdown's own tool:

```toml
[source]
kind = "recording"
path = "target/flight.mcap"

[[estimator]]
kind = "ekf"

[output]
folder = "target/replay"
```

## What is in it

The new log has the data of the IMU, the fixes of the first GNSS receiver, and what the barometer, the magnetometer and the
airspeed sensor measured.

- **Start:** a filter starts 2 s before the first take-off, because the autopilot's heading is at its best then. If nothing says
  when the vehicle flew, it starts at the first fix. The position and velocity are from the fix, and the attitude is what the
  autopilot's estimator had.
- **Holes:** a hole of up to 1 s in the data of the IMU is a gap, which a filter crosses on its own. After a longer one, a filter
  starts anew. Each start begins a segment.
- **Delay:** a fix is put at the time at which it was measured, not at which the autopilot got it. The delay is the one that the
  autopilot was told. `--gnss-delay-s` sets another, which helps with ArduPilot: its logs often don't have one.
- **Accuracy:** each fix has what the receiver says of it. Each number that it doesn't say, in a log of either
  autopilot, is taken from an ordinary receiver: 2.5 m, 5 m of height and 0.5 m/s.
- **Other sensors:** strapdown's filters use a barometer if the config says `baro = true`, and a magnetometer if it says `mag = true` and
  the source has a `date`. They can't use an airspeed yet. No log says how good these sensors are, so the new one has what PX4's
  estimator takes them to be by default.
- **Airspeed:** without a sensor that works, PX4 can log the ground speed less the wind, or an airspeed that it worked out from the
  thrust. Neither is a measurement, so they are left out.

## How far to trust it

On 188 public logs of PX4, strapdown's EKF ran with its default settings. PX4 logged its own position in 181 of them. In half of
these flights, the two horizontal positions were less than 0.13 m apart for half of the time. In 9 of 10, it was less than 0.51 m.

![Share of the flights whose distance from PX4's own position is below a limit, for half and for 95 % of the time](../figures/convert_difference.svg)

PX4's position isn't the truth, and both filters used the same receiver. So this shows that the conversion is right, and not which
filter is better.

- **ArduPilot logs its IMU slowly** unless told otherwise, often at 25 Hz. That misses most of how a multirotor moves, and
  `convert` says so. Set it to log the IMU faster before you fly.
- **No antenna offset is written.** If the antenna is far from the autopilot, set `gnss_lever_arm_m` for the estimator.
- **Without GNSS, there is nothing to start from.** 50 of the 243 logs never had a fix.
- **PX4 logs the other sensors slowly** unless told otherwise: the barometer at 5 Hz and the magnetometer at 2 Hz. Its own estimator
  had more than that in flight. For a log with every sample, add the profile for replaying the estimator to `SDLOG_PROFILE`.

## As a table

If the name of the output ends in `.parquet`, it is a table for tools that analyse data, such as pandas, polars or DuckDB:

```bash
brant convert flight.ulg -o target/flight.parquet
```

It has a row for each number that the log has on the navigation, with the columns `signal`, `unit`, `time_s` and `value`. A
signal that both PX4 and ArduPilot log has one name, so one query works on the logs of both. For example, this is how often each kind of
innovation was beyond three standard deviations:

```python
import duckdb

print(duckdb.sql("""
    select signal, avg((abs(value) > 3)::int) as share
    from 'target/*.parquet'
    where signal like 'normalized_innovation.%'
    group by signal
    order by share desc
"""))
```

| Signals | What they are |
| --- | --- |
| `imu.rate.x`, `imu.force.x`, … | what the IMU measured, along the axes forward (`x`), right and down |
| `attitude.w`, … | the estimator's rotation from these axes to north, east and down |
| `height`, `velocity.north`, … | the estimator's height above the start, and its velocity |
| `innovation.gnss_position.north`, … | the prediction minus the measurement |
| `normalized_innovation.…` | the same over its expected standard deviation |
| `refused.gnss_position`, … | 1 when the estimator refused the measurement, and 0 when it didn't |
| `bias.gyro.x`, `bias.accelerometer.x`, … | the biases that the estimator had found |
| `gnss.0.latitude`, … | the fixes of each receiver, at the time at which the autopilot got them |
| `vibration.0`, `clipped.0`, … | how much each IMU shook, and how many of its samples were at the end of its range. PX4 and ArduPilot measure the shaking differently |
| `magnetic_strength.0`, `throttle`, `current` | what may have disturbed the magnetometer |

`select distinct signal, unit` lists those of a log. Resets, faults and other events are no numbers over time, so they aren't in
the table: `brant doctor --json` has what follows from them. A log of Brant gives no `imu` and `attitude`.

**The table shows where you flew.** The fixes are in it as they are, so think before you share it.

The file isn't compressed. For 269 real logs, half of the tables were smaller than 0.57 times the log.

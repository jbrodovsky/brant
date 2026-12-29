# Convert a flight log

Turn a PX4 (`.ulg`) or ArduPilot (`.bin`) flight log into an MCAP recording for [flight replay](fly.md#replay-a-flight),
or export any PX4, ArduPilot or Brant log to a `.parquet` table for data analysis.

## Before you start

Install `brant` by following [Getting started](../../learn/getting-started.md#install) and have a flight log.

## Steps

### Convert for replay

Write a replayable `.mcap` recording with `-o`:

```bash
brant convert flight.ulg -o target/flight.mcap
```

Use `--gnss-delay-s` to set a GNSS fix delay explicitly (especially for ArduPilot logs, which often omit it). See the
[command-line reference](../../reference/cli.md#brant-convert) for all options.

Then run one filter on the converted file:

```bash
brant fly --replay target/flight.mcap --output target/replay
```

Use [`brant doctor compare`](doctor.md#compare-filters-on-a-recording) to run several filters on the same file.

The recording includes IMU samples, fixes from the first GNSS receiver, barometer, magnetometer and real airspeed samples
(synthetic ground-speed-minus-wind or thrust-derived airspeed from PX4 is omitted). Each segment starts 2 s before first
take-off (or at the first fix if airborne state is absent); IMU gaps up to 1 s are bridged by the filter and longer gaps
start a new segment. Fixes are back-dated by the configured GNSS delay, and missing receiver accuracy fields default to
2.5 m horizontal, 5 m vertical and 0.5 m/s velocity. To use barometer or magnetometer in replay, set `baro = true` or
`mag = true` (with a source `date`); replay filters do not use airspeed yet.

### As a table

Pass a `.parquet` output path to export a long-format table (`signal`, `unit`, `time_s`, `value`) with unified signal
names across PX4, ArduPilot and Brant logs:

```bash
brant convert flight.ulg -o target/flight.parquet
```

Query the Parquet files with pandas, polars or DuckDB (for example, the share of innovations beyond 3 standard
deviations):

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
|---|---|
| `imu.rate.x`, `imu.force.x`, … | IMU measurements along forward (`x`), right and down |
| `attitude.w`, … | estimator rotation from body axes to north, east and down |
| `height`, `velocity.north`, … | estimator height above start and velocity |
| `innovation.gnss_position.north`, … | prediction minus measurement |
| `normalized_innovation.…` | innovation divided by expected standard deviation |
| `refused.gnss_position`, … | `1` when refused by the estimator, `0` otherwise |
| `bias.gyro.x`, `bias.accelerometer.x`, … | estimated IMU biases |
| `gnss.0.latitude`, … | fixes of each receiver at arrival time |
| `vibration.0`, `clipped.0`, … | IMU vibration and clipped sample counts (PX4 and ArduPilot define vibration differently) |
| `magnetic_strength.0`, `throttle`, `current` | signals that may disturb the magnetometer |

Run `select distinct signal, unit` to list every signal present in a log.

## Check the result

Converting to `.mcap` prints a summary of segments, sample rates, gaps and detected GNSS delay:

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

On 188 public PX4 logs replayed with strapdown's default EKF (181 with PX4 position logged), median horizontal separation
from PX4's own position was under 0.13 m in half the flights and under 0.51 m in 9 of 10:

![Share of the flights whose distance from PX4's own position is below a limit, for half and for 95 % of the time](../../figures/convert_difference.svg)

PX4's position is not ground truth and both filters share the same GNSS receiver, so this verifies the conversion rather
than ranking filters.

## Limits

- **ArduPilot often logs its IMU at 25 Hz by default**, missing multirotor dynamics (`convert` warns when this happens).
  Increase the IMU logging rate before flying.
- **PX4 logs barometer (~5 Hz) and magnetometer (~2 Hz) slowly by default.** Add the estimator-replay profile to
  `SDLOG_PROFILE` for full-rate logs.
- **No GNSS antenna lever arm is written.** Set `gnss_lever_arm_m` on the estimator if the antenna is offset.
- **Logs without GNSS cannot initialize replay** (50 of 243 public logs had no fix).
- **Use Parquet to export a log in a [local frame](navigation-frame.md).** The filters of `brant doctor compare` use geodetic logs. That is the log of a [`drive`](drive.md) unless you chose `--geodetic`, and of `brant fly --planar` and `brant sail --planar`.
- **Parquet tables omit non-numeric events** (resets, faults: use `brant doctor --json`) and Brant logs omit `imu` and
- **Parquet tables omit non-numeric events** such as resets and faults. Use `brant doctor check LOG --json FILE` for
  those events. Brant logs omit `imu` and
  `attitude` in Parquet export. Tables are uncompressed (median 0.57× original log size across 269 real logs) and contain
  raw GNSS coordinates, so check before sharing.

## Next

- [Replay the converted log](fly.md#replay-a-flight) with your estimator settings.
- Analyze logs directly [from Python](python.md) as Polars data frames.
- Look up all `brant convert` options in the [command-line reference](../../reference/cli.md#brant-convert).

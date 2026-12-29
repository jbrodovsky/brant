# Measure drift without GNSS

Withhold GNSS repeatedly from an existing PX4 (`.ulg`), ArduPilot (`.bin`) or Brant (`.mcap`) flight log to see how far
inertial navigation would have drifted over time.

## Before you start

Install `brant` by following [Getting started](../../learn/getting-started.md#install) and have a flight log (or generate the
demo multirotor log with [`brant fly`](fly.md)).

## Steps

Run `brant outage` on a flight log, optionally writing an SVG plot with `--plot`:

```bash
brant fly examples/demo/multirotor.toml
brant outage target/demo/multirotor/flight.mcap --plot target/outage.svg
```

`outage` runs a baseline EKF through the full log with all GNSS fixes. After the first 30 s, it branches an IMU-only copy
every `--every-s` (default 10 s) for `--length-s` (default 60 s) and measures the horizontal distance from the baseline
filter. Only losses fully in the air count, and windows where the log itself lacked GNSS for more than 2 s are skipped.

Use `--json` to write per-second errors for scripts, or `--gnss-delay-s` to override fix latency on PX4 or ArduPilot logs.
See the [command-line reference](../../reference/cli.md#brant-outage) for all options and defaults.

## Check the result

`brant outage` prints median (`half`), 90th-percentile (`9 in 10`), worst-case and filter-reported horizontal errors:

```text
GNSS lost 28 times for 60 s, every 10 s in the air.

horizontal error in m after   half  9 in 10  worst  filter's own
1 s                            0.2      0.4    1.0           0.6
2 s                            0.3      0.7    1.1           0.6
5 s                            0.8      1.7    2.4           1.1
10 s                           2.4      5.0    8.9           3.1
20 s                           9.1     20.0   30.8          11.2
30 s                          21.2     48.2   66.8          26.5
60 s                         114.9    229.9  294.6         131.7

It is the distance from the same filter with all fixes, which takes itself to be 0.5 m off.
```

![The horizontal error over the time since the loss: half of the losses, nine in ten, the worst, and what the filter says itself](../../figures/outage.svg)

Compare the first three columns against `filter's own`: if the filter's reported uncertainty is far below the actual drift,
the IMU noise settings are too optimistic (for example on a vibrating vehicle). On the demo flight above, the real 30 s
outage reached 32 m of true position error, between the median (21.2 m) and 90th percentile (48.2 m).

The same log produces identical numbers on every run; 10 minutes of flight at 250 Hz take 1 to 2 seconds.

## Limits

- **Measures Brant's default EKF, not the onboard autopilot's filter.** PX4 and ArduPilot logs do not contain what their
  own estimators would have done without GNSS.
- **IMU-only during each simulated outage.** A barometer, magnetometer or airspeed sensor would reduce drift.
- **A log from a room is refused.** There is no GNSS to lose in a [local frame](../../concepts/frames-and-units.md#rooms).
- **Baseline with all fixes is not ground truth.** It carries receiver error (stated on the last line), which matters in
  the first few seconds after loss.
- **Overlapping outages are not statistically independent.** With 28 overlapping windows in one flight, `9 in 10` is
  approximate and `worst` reflects only this flight.

## Next

- [Diagnose the same log](doctor.md) with `brant doctor`.
- [Convert](convert.md) and [replay](replay.md) the log to test different filters or noise settings.
- Look up all `brant outage` options in the [command-line reference](../../reference/cli.md#brant-outage).

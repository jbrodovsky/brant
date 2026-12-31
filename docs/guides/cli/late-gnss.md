# Handle late GNSS fixes

Simulate delayed GNSS fixes in `brant fly` and choose how the estimator incorporates them.

A real GNSS receiver calculates for 50 to 200 ms before outputting a fix. In the simulator, fixes arrive without delay
unless you set `delay_s`.

## Before you start

Have a working flight config for [`brant fly`](fly.md).

## Steps

1. Set `delay_s` under `[sensors.gnss]` and choose a `late_measurements` mode under `[estimator]`:

   ```toml
   [sensors.gnss]                   # beside the other sensors
   delay_s = 0.2

   [estimator]
   late_measurements = "rollback"   # this is the default
   ```

   Choose the mode that matches your target:

   - **`"rollback"`** rewinds to the fix timestamp and replays subsequent IMU steps. Suits a computer.
   - **`"delayed_horizon"`** keeps the filter a few steps behind so delayed fixes arrive on time, keeping per-step compute
     uniform. Suits a microcontroller.
   - **`"unused"`** disables late-fix handling. With delayed fixes, the vehicle then has no GNSS and will not take off for
     a mission.

2. Run the flight with `brant fly <config.toml>`.

See the [`fly` config reference](../../reference/config-fly.md) for all `[sensors.gnss]` and `[estimator]` keys.

## Check the result

Compare the navigation RMS errors printed by `brant fly`. On the example flights, 200 ms of GNSS delay changes RMS position
and velocity error only slightly under both handling modes:

| Fixes | Quadrotor | Aircraft |
|---|---|---|
| on time | 0.83 m, 0.12 m/s | 0.80 m, 0.12 m/s |
| 200 ms late, `"rollback"` | 0.84 m, 0.13 m/s | 0.82 m, 0.13 m/s |
| 200 ms late, `"delayed_horizon"` | 0.86 m, 0.14 m/s | 0.83 m, 0.14 m/s |

With `late_measurements = "unused"` and `delay_s > 0`, a ground-start mission refuses to take off because no usable GNSS
fixes reach the filter.

## Limits

- **A replay leaves late fixes unused unless configured.** Copy `late_measurements` into your
  [replay](https://github.com/jbrodovsky/strapdown-rs/blob/main/docs/tool/replay.md) config when replaying logs with delayed
  fixes.
- **Simulated delay is fixed** to `delay_s`; real receivers can have variable latency.

## Next

- [Drivers](../extending/drivers.md) for configuring `with_delayed_horizon` in firmware.
- [Compare filters](doctor.md#compare-filters-on-a-recording) with different late-measurement modes on a recorded flight.
- Look up `delay_s` and `late_measurements` in the [`fly` config reference](../../reference/config-fly.md).

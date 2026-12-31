# Fly with several IMUs

Run two or three IMUs in `brant fly`, with one estimator per IMU, and inject an IMU failure in simulation to verify that
another IMU takes over.

## Before you start

Install `brant` by following [Getting started](../../learn/getting-started.md#install) and have a mission config for
[`brant fly`](fly.md) (or use `examples/three-imus.toml`).

## Steps

1. Declare two or three `[[sensors.imu]]` entries in your flight config. Each IMU has its own errors and its own estimator;
   IMU-wide keys in `[estimator]`, such as `imu_noise_scale`, apply to all estimators. A
   [`[sensors.imu.estimator]`](own-parts.md#tell-the-estimator-something-else) below one of them says something else to the estimator of that one.
2. Add a `[[source.imu_failure]]` entry to inject a fault (`"stops"`, `"sticks"`, `"jumps"` or `"drifts"`):

   ```toml
   [[sensors.imu]]
   [[sensors.imu]]
   [[sensors.imu]]

   [[source.imu_failure]]
   imu = 0                          # the first one
   kind = "drifts"                  # or "stops", "sticks", "jumps"
   begin_s = 90
   gyro_rad_s = [0.01, 0, 0]        # further off by this much each second
   ```

3. Fly the config (or the built-in example):

   ```bash
   brant fly examples/three-imus.toml
   ```

See the [`fly` config reference](../../reference/config-fly.md) for all `[[sensors.imu]]` and `[[source.imu_failure]]`
keys.

## Check the result

When an IMU fails in flight, the summary reports the switch-over time and which IMU took over:

```text
At 96.16 s, IMU 1 took over from IMU 0, which disagreed with the others.
```

![With three IMUs, the x500 climbs on as planned after the gyroscope began to drift. With one, it leaves its height and hits the ground 27 s after the drift began.](../../figures/fly_three_imus.svg)

In two simulated flights per failure mode on the demo mission with three BMI088 IMUs (failure at 90 s), all flights landed
as planned (baseline largest position error with no failure is 2.2 m):

| Failure | One IMU | Three IMUs: another takes over after | Largest error of the position |
|---|---|---|---|
| stops | switched off in the air | 0.02 s | 2.2 m |
| sticks | crashes after 4 s | 0.07 to 0.10 s | 2.2 m |
| jumps by 0.5 rad/s | crashes after 5 to 6 s | 0.11 s | 2.2 m |
| jumps by 3 m/s^2 | gets lost | 0.18 s | 2.2 m |
| drifts by 0.01 rad/s each second | crashes after 27 to 29 s | 6.2 to 6.3 s | 5.4 m |
| drifts by 0.1 m/s^2 each second | comes down hard, far away | 6.0 s | 2.8 m |

**Before take-off, every IMU must work.** Each measures attitude and its own gyroscope bias during alignment. If one is
silent or disagrees with the others (for example `begin_s = 4`, `kind = "stops"`, `imu = 2`), the vehicle refuses to arm:

```text
the vehicle doesn't get ready: nothing usable from IMU 2, but from another one
```

## Limits

- **Three filters cost three times the compute of one.** See [Builds](../vehicle/builds.md#several-imus) for what that
  means on a microcontroller.
- **Replaying the log uses only the first IMU.** A
  [replay](https://github.com/jbrodovsky/strapdown-rs/blob/main/docs/tool/replay.md) of `flight.mcap` follows IMU 0 alone.
- **Results above are from simulation** on the x500 demo mission with BMI088 noise models, not real hardware.

## Next

- [When a part fails](../../concepts/failures.md) for the failure semantics behind IMU voting.
- [Builds](../vehicle/builds.md#several-imus) for microcontroller timing with multiple IMUs.
- Look up `[[sensors.imu]]` and `[[source.imu_failure]]` in the [`fly` config reference](../../reference/config-fly.md).

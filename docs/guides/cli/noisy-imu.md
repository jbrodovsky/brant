# Handle a noisier IMU

Detect and respond when a vehicle's IMU is noisier on the ground than `[estimator]` expects, or adjust the arming threshold
that stops take-off.

## Before you start

Have a working mission config for [`brant fly`](fly.md) that starts on the ground.

## Steps

1. Run the flight with `brant fly <config.toml>`. While standing on the ground before take-off, the vehicle measures the
   noise of its IMUs.
2. If the measured noise is higher than `[estimator]` states (up to the arming limit), the estimator is automatically told
   the measured noise and the vehicle still takes off.
3. To change the maximum allowed noise ratio before arming is refused, set `most_imu_noise` in `[arming]` (default `5`):

   ```toml
   [arming]
   most_imu_noise = 5.0
   ```

   Setting `most_imu_noise = 1` disables noise measurement: the vehicle stays on the ground if its IMU shakes noticeably
   more than stated.
4. When you see a noise warning, update the IMU noise numbers in `[sensors.imu]` or `[estimator]`, or inspect the IMU for
   a hardware or mounting problem.

See the [`fly` config reference](../../reference/config-fly.md) for all `[arming]` and `[estimator]` keys.

## Check the result

When an IMU is noisier than stated but below `most_imu_noise`, the flight summary prints a warning:

```text
Warning: IMU 0 is noisier than stated: the noise of its gyroscope is 4.1 times and that of its accelerometer 4.0 times the stated one. The estimator was told the noise that was measured before the take-off.
```

If the measured noise exceeds `most_imu_noise` (or if the vehicle is actually moving on the ground), the vehicle refuses to
arm and stays on the ground.

## Limits

- **Only noise at rest is measured.** Motor vibration in flight is not seen before take-off; state in-flight vibration
  explicitly in `[estimator]`.
- **A replay knows only the stated noise.** Replaying the log later uses the config's stated noise, not the pre-takeoff
  measurement.
- **Not in a [local frame](navigation-frame.md).** Nothing measures the noise there, and `most_imu_noise` is refused.
- **Moving on the ground always blocks arming**, regardless of `most_imu_noise`.

## Next

- [Fly a simulated aircraft](fly.md) for sensor and estimator configuration.
- [From numbers to a board](../vehicle/index.md) for how the starter firmware sets `MOST_IMU_NOISE`.
- Look up `[arming]` and `[estimator]` keys in the [`fly` config reference](../../reference/config-fly.md).

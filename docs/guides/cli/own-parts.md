# Use a sensor of your own

Give a simulated vehicle a sensor that the catalogue doesn't have, from the numbers of its datasheet, and tell the estimator the same
about it, or something else.

## Before you start

Have a config for [`brant fly`](fly.md), [`brant drive`](drive.md) or [`brant sail`](sail.md), and the datasheet.

## Steps

1. Write the numbers into a file of parts, in the units of the datasheet. Leave out what it doesn't state:

    ```toml
    --8<-- "examples/my-parts.toml"
    ```

    The other kinds are `[[baro]]` and `[[mag]]`. strapdown's
    [guide to parts](https://github.com/jbrodovsky/strapdown-rs/blob/main/docs/tool/parts.md) lists all keys, and one file serves both
    programs.

2. Name the file above the first section of the config, and then the parts as those of the catalogue:

    ```toml
    parts = "examples/my-parts.toml"

    # ...

    [sensors.imu]
    model = "my-imu"

    [sensors.gnss]
    model = "my-gnss"
    ```

    A [sensor package in a file of its own](fly.md) names its file of parts itself, with the same key.

3. Run it. The estimator is told of these sensors, as it is of any other.

### Tell the estimator something else

`[estimator]` says what every estimator believes about the IMUs. With several IMUs, each can have a section of its own, which wins:

```toml
[[sensors.imu]]
model = "my-imu"

[[sensors.imu]]
model = "consumer"

[sensors.imu.estimator]     # of the IMU above it
imu = "my-imu"              # takes the cheap one for the good one
```

It has the keys that `[estimator]` has about an IMU: `imu`, `imu_noise_scale`, both noises and both walks of the biases.

## Check the result

A part that lacks a number that is needed is refused with the name of the number, and so is a name that nobody knows:

```text
error: flight.toml: TOML parse error at line 9, column 2
  |
9 | [sensors.imu]
  |  ^^^^^^^
`[sensors]`: its file doesn't state `accel.noise_ug_per_sqrt_hz`, and nothing can stand in for it
in `imu.model`
```

## Limits

- **An IMU needs the noise of both sensors, a receiver its rate and all three errors, and a barometer or a magnetometer its rate and
  noise.** The rest can be left out.
- **How fast a bias wanders is seldom in a datasheet.** Without it, it is what `[sensors.imu]` has for every IMU.
- **The vibration comes on top.** `noise_scale` is 5 by default, for a part of your own too.
- **A drive's navigation always knows its IMU as it is**, so `[sensors.imu.estimator]` is refused there.
- **A datasheet has the numbers of a good day.** Measure your own sensor at rest before you rely on them.

## Next

- [Fly with several IMUs](multiple-imus.md).
- [Handle a noisier IMU](noisy-imu.md).
- Look up `parts` and `[sensors.imu]` in the [`fly` config reference](../../reference/config-fly.md).

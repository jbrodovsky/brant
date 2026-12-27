# Fly

```bash
brant fly examples/multirotor.toml
```

`fly` puts a simulated vehicle, its sensors and an autopilot together from a config file. There are five to start from:

| File | What flies |
|---|---|
| `examples/demo/multirotor.toml` | the x500 through a mission, from the ground, with a GNSS outage |
| `examples/demo/fixed-wing.toml` | the Aerosonde through the same mission |
| `examples/three-imus.toml` | the x500 through the same mission with [three IMUs](#several-imus), of which one fails |
| `examples/multirotor.toml` | the x500 along three lines and an orbit, from the air, in gusts |
| `examples/fixed-wing.toml` | the Aerosonde along two lines and one and a half circles |

A boat has [a command of its own](sail.md). To write a config of your own, let [`brant setup`](setup.md) make a file to start from.

## The config

This is the whole config of the first one:

```toml
--8<-- "examples/demo/multirotor.toml"
```

To swap a part, change a word:

| Part | Key | Choices |
|---|---|---|
| Filter | `kind` in `[estimator]` | `"ekf"`, `"ukf"` |
| Path law | `kind` in `[guidance]` | `"vector-field"`, `"line-of-sight"`, `"integral-line-of-sight"`, `"pure-pursuit"` |
| Attitude law | `kind` in `[controller]` | `"geometric"`, `"pid"` |

In the place of a `[mission]`, a config can have legs:

```toml
[[leg]]
kind = "line"
north_m = 100
east_m = 0
height_m = 260
speed_m_s = 5

[[leg]]
kind = "orbit"
north_m = 100
east_m = 30
height_m = 260
speed_m_s = 5
radius_m = 30
direction = "right"
turns = 1.5
```

What the vehicle can't fly is refused before the start, with a message that says what is possible.
[All keys and their defaults](https://github.com/jbrodovsky/brant/blob/main/crates/brant-cli/README.md#the-config-of-a-flight) are in the README of the tool.

## Sensors

`[sensors]` says what the vehicle carries. The simulator gives the sensors these errors, and the estimator is told of them, so each
number stands in one place:

```toml
[sensors.imu]
model = "icm42688p"        # or a grade, such as "tactical"

[sensors.gnss]
position_ned_m = [1.5, 1.5, 3.0]
delay_s = 0.1

[sensors.baro]
```

A section is a sensor that is on board, also if it has no keys. This vehicle has no magnetometer. Without any of these
sections, a vehicle has the sensors that it needs, as in the config above.

To use a set of sensors in many flights, give it a file of its own:

```toml
[sensors]
file = "examples/sensors.toml"
```

```toml
--8<-- "examples/sensors.toml"
```

| Section | What it is for | Models |
|---|---|---|
| `imu`, `odometry` | show how the vehicle moves | ten parts such as `"bmi088"`, and the grades `"consumer"` to `"strategic"` for the IMU, and `"wheels"` or `"visual"` as the `kind` of odometry |
| `gnss`, `baro`, `mag` | correct the estimate | `"zedf9p-rtk"`, `"bmp388"`, `"rm3100"` |
| `airspeed`, `range` | tell the autopilot its airspeed, and the height above the ground for a landing | |

A flight from the ground needs `mag` for its heading and `gnss` for its place before it takes off, and is refused without them.
There can be two of `[[sensors.odometry]]`, such as wheels and a camera.

!!! note "Odometry isn't used in a flight yet"

    It is simulated and logged, but the estimator of a flight moves on with an IMU. So a flight without one is refused.

[`brant drive`](drive.md#change-the-sensors) takes the same sections for its robot, and a `[sensors.lidar]`.

The errors of this GNSS receiver are new in every fix. Those of a real one last for minutes, and no filter can average them away. This
receiver has both:

```toml
[sensors.gnss]
lasting = { position_ned_m = [1.5, 1.5, 3.0], time_constant_s = 300 }
```

The estimator is told of them, and then states an uncertainty that is as large as its errors are. Without `[sensors]`, it takes them to be as large
as the receiver states of each fix. That suits a real one, but not a simulated one without lasting errors: say
`gnss_lasting_error_ned_m = [0, 0, 0]` in `[estimator]` there.

To see what happens if the estimator is wrong about a sensor, state that key in `[estimator]` too. It wins there, and the sensor
stays as it is.

## A noisier IMU than you said

A vehicle that stands on the ground measures the noise of its IMUs. If one is noisier than `[estimator]` says, its
estimator is told what was measured, the vehicle takes off all the same, and the summary has a warning:

```text
Warning: IMU 0 is noisier than stated: the noise of its gyroscope is 4.1 times and that of its accelerometer 4.0 times the stated one. The estimator was told the noise that was measured before the take-off.
```

Take it seriously: correct the numbers, or look for what is wrong with the IMU. The vehicle doesn't take off with more than five times the
stated noise, or as many times as `most_imu_noise` in `[arming]` says. With 1, the noise isn't measured, and the vehicle
stays on the ground if its IMU shakes clearly more than it should. It also stays there if it really moves, whatever the noise.

It measures only the noise at rest. If the motors shake the IMU, state that in `[estimator]`. A replay of the log knows only the
stated noise.

## Several IMUs

With two or three `[[sensors.imu]]`, the vehicle has an estimator for each, and flies by one of them. Each IMU has errors of its
own, and its estimator is told of them. A key about the IMU in `[estimator]`, such as `imu_noise_scale`, holds for all
estimators. With `[[source.imu_failure]]`, one fails:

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

`examples/three-imus.toml` flies the demo mission like that, and the summary says:

```text
At 96.16 s, IMU 1 took over from IMU 0, which disagreed with the others.
```

![With three IMUs, the x500 climbs on as planned after the gyroscope began to drift. With one, it leaves its height and hits the ground 27 s after the drift began.](../figures/fly_three_imus.svg)

This is how the mission ends if the first IMU fails after 90 s, in two flights each. With three BMI088, all of them landed as planned:

| Failure | One IMU | Three IMUs: another takes over after | Largest error of the position |
|---|---|---|---|
| stops | switched off in the air | 0.02 s | 2.2 m |
| sticks | crashes after 4 s | 0.07 to 0.10 s | 2.2 m |
| jumps by 0.5 rad/s | crashes after 5 to 6 s | 0.11 s | 2.2 m |
| jumps by 3 m/s^2 | gets lost | 0.18 s | 2.2 m |
| drifts by 0.01 rad/s each second | crashes after 27 to 29 s | 6.2 to 6.3 s | 5.4 m |
| drifts by 0.1 m/s^2 each second | comes down hard, far away | 6.0 s | 2.8 m |

If nothing fails, the largest error is 2.2 m, too.

The three filters cost three times the time of one. [Builds](../guides/vehicle/builds.md#several-imus) has what that means for a
microcontroller. A [replay](https://github.com/jbrodovsky/strapdown-rs/blob/v2/docs/tool/replay.md) of the log goes by the first
IMU alone.

**Before the take-off, every IMU has to work.** Each one measures how the vehicle stands and the bias of its own gyroscope, and its
estimator starts with that. If one is silent or contradicts the others, the vehicle doesn't arm. This is `begin_s = 4` with
`kind = "stops"` and `imu = 2`:

```text
the vehicle doesn't get ready: nothing usable from IMU 2, but from another one
```

## Late GNSS fixes

A real receiver calculates for 50 to 200 ms before a fix comes out, and `brant fly` uses such fixes without being told. In the
simulator, they come at once unless you say how late they are:

```toml
[sensors.gnss]                   # beside the other sensors
delay_s = 0.2

[estimator]
late_measurements = "rollback"   # this is the default
```

- **`"rollback"`** goes back to the moment of the fix and calculates anew what came after it. It suits a computer.
- **`"delayed_horizon"`** keeps the filter some steps behind, so that the fix is still on time for it. Each step takes about as long
  as the others, which suits a microcontroller.
- **`"unused"`** switches it off. With late fixes, the vehicle then has no GNSS, and doesn't take off for a mission.

These are the errors of the position and the velocity, RMS, on the flights of the examples:

| Fixes | Quadrotor | Aircraft |
|---|---|---|
| on time | 0.83 m, 0.12 m/s | 0.80 m, 0.12 m/s |
| 200 ms late, `"rollback"` | 0.84 m, 0.13 m/s | 0.82 m, 0.13 m/s |
| 200 ms late, `"delayed_horizon"` | 0.86 m, 0.14 m/s | 0.83 m, 0.14 m/s |

A [replay](https://github.com/jbrodovsky/strapdown-rs/blob/v2/docs/tool/replay.md) leaves late fixes unused if its config doesn't
say otherwise, so copy the line there.

## Again, with other random numbers

`--seed` gives the sensors and the gusts other random numbers, and `--output` puts the results into another folder. Both win over the
config, so you can compare flights without a copy of it:

```bash
brant fly examples/multirotor.toml --seed 2 --output target/second
```

## What comes out

A summary on the terminal, and three files in the `folder` of the config: `track.svg`, `height-airspeed.svg` and the log
`flight.mcap`.

```text
navigation error      RMS  largest  RMS in standard deviations
position (m)        0.828    3.368                        0.98
velocity (m/s)      0.122    0.455                        0.93
attitude (degrees)  0.873    2.460                        1.24
```

**The last column says whether the estimator knows how wrong it is.** About 1 is right. If it is much larger, the filter is too sure of itself, and its
noise is set too low.

## Next

- [Look at the flight](view.md) in 3D, also while it is flown.
- [Plan](plan.md) a mission around obstacles.
- Fly it from [QGroundControl](qgroundcontrol.md).
- [Replay](replay.md) the log of a flight with another filter.

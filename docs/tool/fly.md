# Fly

```bash
cargo run --release -p brant-cli -- fly examples/multirotor.toml
```

`fly` puts a simulated vehicle, its sensors and an autopilot together from a config file. There are four to start from:

| File | What flies |
|---|---|
| `examples/demo/multirotor.toml` | the x500 through a mission, from the ground, with a GNSS outage |
| `examples/demo/fixed-wing.toml` | the Aerosonde through the same mission |
| `examples/multirotor.toml` | the x500 along three lines and an orbit, from the air, in gusts |
| `examples/fixed-wing.toml` | the Aerosonde along two lines and one and a half circles |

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

## Late GNSS fixes

A real receiver calculates for 50 to 200 ms before a fix comes out. To fly with that, say how late the fixes are and what the estimator
does about them:

```toml
[source.sensors]
gnss_delay_s = 0.2

[estimator]
late_measurements = "rollback"   # or "delayed_horizon", for a microcontroller
```

These are the errors of the position and the velocity, RMS, on the flights of the examples:

| Fixes | Quadrotor | Aircraft |
|---|---|---|
| on time | 0.83 m, 0.12 m/s | 0.80 m, 0.12 m/s |
| 200 ms late, `"rollback"` | 0.84 m, 0.13 m/s | 0.82 m, 0.13 m/s |
| 200 ms late, `"delayed_horizon"` | 0.86 m, 0.14 m/s | 0.83 m, 0.14 m/s |

**Without `late_measurements`, no late fix is used.** The vehicle then has no GNSS, and doesn't take off for a mission.

## Again, with other random numbers

`--seed` gives the sensors and the gusts other random numbers, and `--output` puts the results into another folder. Both win over the
config, so you can compare flights without a copy of it:

```bash
cargo run --release -p brant-cli -- fly examples/multirotor.toml --seed 2 --output target/second
```

## What comes out

A summary on the terminal, and three files in the `folder` of the config: `track.svg`, `height-airspeed.svg` and the log
`flight.mcap`.

```text
navigation error      RMS  largest  RMS in standard deviations
position (m)        0.828    3.368                        0.98
velocity (m/s)      0.122    0.455                        0.93
attitude (degrees)  0.877    2.460                        1.25
```

**The last column says whether the estimator knows how wrong it is.** About 1 is right. If it is much larger, the filter is too sure of itself, and its
noise is set too low.

## Next

- [Look at the flight](view.md) in 3D, also while it is flown.
- [Plan](plan.md) a mission around obstacles.
- Fly it from [QGroundControl](qgroundcontrol.md).
- [Replay](https://github.com/jbrodovsky/strapdown-rs/blob/v2/docs/tool/replay.md#replay-a-flight) the log of a flight with another filter. `strapdown replay` does that.

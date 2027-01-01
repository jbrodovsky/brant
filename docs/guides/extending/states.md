# States of your own

Give the filter of Brant's navigation a state that it doesn't have, such as how far off a sensor of yours measures, and name it in a
config file like any other. The rest of the navigation stays that of Brant. You need this when a sensor has an error that lasts, and that
only a flight can show.

## Before you start

You need a source checkout of Brant with Rust installed. Read [Add to simulated flights](extensions.md) first if you have never written an
extension: it simulates the sensor. What a block of states is, and which there are already, is in
[the documentation of strapdown](https://github.com/jbrodovsky/strapdown-rs/blob/main/docs/extending/measurements.md).

The example is [`examples/own-block`](https://github.com/jbrodovsky/brant/tree/main/examples/own-block), a workspace of its own as yours
would be. Copy the folder to begin with yours, and set the paths in its `Cargo.toml` to a commit of Brant, as it says there. `brant source` prints the commit
of the `brant` that you have, and its `Cargo.lock`, which begins your own.

| Folder | What is in it | Where it runs |
|---|---|---|
| `ranging/` | the state, and the measurement that shows it | everywhere, also on a microcontroller |
| `program/` | a `brant` that knows them, and the simulated sensor | desktop |

A radio measures the distance to beacons on the ground, one after the other. The delay in its antenna makes every distance too long by
the same few metres. Nobody knows by how much, so the filter gets a state for it.

## Steps

### Say what the state is

```rust
--8<-- "examples/own-block/ranging/src/lib.rs:block"
```

The fields are the settings of the block in a config file. Give each a default. A block can have up to six states.

### Say what shows it

The measurement says what the sensor should read, and how that changes with the states:

```rust
--8<-- "examples/own-block/ranging/src/lib.rs:model"
```

A sensor that Brant doesn't know gives plain numbers, up to eight at a time. The measurement reads itself from them, so they are in the log
and a replay fuses them again:

```rust
--8<-- "examples/own-block/ranging/src/lib.rs:sample"
```

Then put the two together, for the filters that a config makes:

```rust
--8<-- "examples/own-block/ranging/src/lib.rs:config"
```

`SOURCES` names the measurements that show the state, so that `brant doctor states` lists them.

### Offer it to config files

The extension of your program lists the block with its key. It also simulates the sensor:

```rust
--8<-- "examples/own-block/program/src/lib.rs:extension"
```

```rust
--8<-- "examples/own-block/program/src/lib.rs:sensor"
```

### Fly with it

A config names the block under `[estimator.blocks]`. `role` works as for the others: `estimated`, `considered` or `left_out`.

```toml
[estimator.blocks.range_offset]
start_m = 5.0
```

```sh
cd examples/own-block
cargo run --release -- fly beacons.toml
```

The quadrotor of `beacons.toml` loses GNSS after 20 s and flies 50 s more:

```text
The flight took 70.3 s.

leg  until (s)  off the leg, RMS (m)  largest (m)  off its height, RMS (m)  largest (m)
1         20.7                  0.14         0.31                     0.72         1.69
2         41.1                  0.84         3.20                     0.12         0.24
3         70.3                  0.39         1.60                     0.17         0.29

navigation error      RMS  largest  RMS in standard deviations
position (m)        0.535    2.644                        0.98
velocity (m/s)      0.188    0.500                        1.19
attitude (degrees)  0.923    2.460                        1.44

measurements   accepted  forced  rejected  unused
barometer          1755       0         4       0
magnetometer        704       0         0       0
position            703       0         1       0
GNSS position        19       0         0       0
GNSS velocity        19       0         0       0

Without GNSS from 20.0 s to 140.0 s, the position was up to 0.8 m off, or 3.0 standard deviations.
No part of the autopilot failed.
The log and the plots are in target/beacons.
```

### Take it to the vehicle

`ranging` needs no `std`, so the firmware uses the same block and the same measurement. This makes the navigation for the autopilot, which
takes it like any [estimator of your own](parts.md#example-an-estimator):

```rust
--8<-- "examples/own-block/ranging/src/lib.rs:vehicle"
```

## Check the result

`doctor states` lists the state, and which measurement shows it:

```sh
cargo run --release -- doctor states beacons.toml
```

```text
ekf: 20 states

state                        index   unit      needed by
position, x                      0      m              -
position, y                      1      m              -
position, z                      2      m              -
velocity, x                      3    m/s              -
velocity, y                      4    m/s              -
velocity, z                      5    m/s              -
attitude, x                      6    rad              -
attitude, y                      7    rad              -
attitude, z                      8    rad              -
accelerometer bias, forward      9  m/s^2  accelerometer
accelerometer bias, right       10  m/s^2  accelerometer
accelerometer bias, down        11  m/s^2  accelerometer
gyroscope bias, forward         12  rad/s      gyroscope
gyroscope bias, right           13  rad/s      gyroscope
gyroscope bias, down            14  rad/s      gyroscope
barometer bias, up              15      m      barometer
magnetometer bias, forward      16      T   magnetometer
magnetometer bias, right        17      T   magnetometer
magnetometer bias, down         18      T   magnetometer
range offset, offset            19      m              -

measurement         shows        given by  in the scenario
gnss_position    0-2, 6-8   GNSS receiver              yes
gnss_velocity  3-8, 12-14   GNSS receiver              yes
baro_height       0-2, 15       barometer              yes
mag_heading    6-8, 16-18    magnetometer              yes
position              0-2  another source                -
velocity              3-5  another source                -
odometry              3-8  another source                -
custom            0-2, 19  another source                -

No measurement shows 9-11 directly.
```

Then fly without it, to see whether it is worth its place. With `role = "considered"`, the filter only knows that the distances may be off,
and doesn't find out by how much. With `role = "left_out"`, it has no use for them:

| The offset is | Position off at most without GNSS, m |
|---|---|
| `estimated` | 0.8, 0.8, 0.8, 0.6 |
| `considered` | 6.3, 2.4, 2.5, 3.4 |
| `left_out` | 137, 53, 50, 141 |

These are the seeds 1 to 4 of the example, whose radio measures 4 m too long.

## Limits

- **Only an EKF can have it**, `kind = "ekf"`, and only one block of your own at a time. In a local frame, and in the drive of a robot, the
  navigation has no such filter.
- `brant fly`, `brant sail`, `brant doctor states`, `settings` and `timing` know the block. Other commands, such as `brant doctor covariance`,
  refuse a config with it.
- The autopilot doesn't watch your sensor as it does a [source of positions](outside.md). The measurement here says that it shows the position, so
  the autopilot doesn't give up when GNSS is lost, as long as the filter is sure enough.
- The example is simulated, and its radio has no reflections and no lost distances. The firmware side compiles for a Cortex-M7, and nobody has
  flown it.

## Next

- [Parts of your own](parts.md): another estimator altogether, or another guidance law.
- [Add to simulated flights](extensions.md): what else an extension can do.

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

### Study it over many flights

One flight can be luck. [`doctor consistency`, `sensitivity` and `budget`](../cli/doctor.md) fly the config many times, each time with your
state in the filter and your sensor in the simulation. A sweep can have a key of yours, here how far off the filter expects the radio to be:

```sh
cargo run --release -- doctor sensitivity beacons.toml --sweep estimator.blocks.range_offset.start_m=0.5,5,50 --runs 8
```

```text
estimator.blocks.range_offset.start_m  runs   position (m)  velocity (m/s)  attitude (degrees)              ratios
0.5                                       8  1.651 (0.477)   0.146 (0.145)       0.802 (1.219)  2.31 / 1.02 / 0.94
5                                         8  0.490 (0.545)   0.146 (0.146)       0.771 (1.223)  0.96 / 1.01 / 0.94
50                                        8  0.497 (0.547)   0.146 (0.146)       0.774 (1.222)  0.96 / 1.01 / 0.94

The estimator is most nearly as wrong as it says with estimator.blocks.range_offset.start_m = 50.
```

The radio is 4 m off. A filter that is told to expect 0.5 m is 2.3 times as far off as it says, and one that is told too much loses nothing.

`doctor observe` says whether the flight shows the state at all. Ask that first if your filter doesn't learn it:

```sh
cargo run --release -- doctor observe beacons.toml
```

```text
state                       at the start        is left  times better        shown the most by
...
range offset offset               5.00 m        0.203 m          24.6    speeding up, 0 to 1 s
```

Here GNSS says where the vehicle is from the first second, so the distances show the offset at once. Only 0.2 m of the 5 m are left.

`doctor budget` says what each sensor costs, and what your extension simulates is the row `extension`:

```sh
cargo run --release -- doctor budget beacons.toml --runs 8
```

```text
The largest error of the position without GNSS is 0.77 m, the RMS of the runs with seeds 1 to 8.

source               alone (m)  share (%)  all, with half of it (m)
extension                 0.73         89                      0.44
GNSS                      0.32         17                      0.72
gyroscope noise           0.18          6                      0.76
accelerometer bias        0.14          3                      0.76
accelerometer noise       0.10          2                      0.77
start in the air          0.09          1                      0.77
magnetometer              0.06          1                      0.77
gyroscope bias            0.05          0                      0.77
barometer                 0.04          0                      0.77
none of these             0.00          0
left over                             -19
```

For this, the extension leaves its errors out when [`RunStart::has_errors`](extensions.md#write-the-extension) is `false`. One that doesn't
look there has them in `none of these`.

## Have two states, or two sensors

A filter has room for one block of your own, so put all that is yours into one. It can have up to six states, each with its own name and unit.
`SOURCES` can name several sensors. The type of the measurement is then an enum with one kind for each sensor, and `from_sample` tells them
apart by the `source` of the sample.

## Limits

- **Only an EKF can have it**, `kind = "ekf"`. The filters of the other kinds have a fixed list of states, and strapdown only puts yours
  behind that of an EKF. For another kind, bring [an estimator of your own](parts.md#example-an-estimator). In a local frame, and in the
  drive of a robot, the navigation has no such filter.
- `budget --over-time` refuses a config with the block. It works out the real error of each state from the config of the sensors, and that doesn't
  say how far off yours is. `budget` by itself finds it out with many flights.
- The autopilot doesn't watch your sensor as it does a [source of positions](outside.md). The measurement here says that it shows the position, so
  the autopilot doesn't give up when GNSS is lost, as long as the filter is sure enough.
- The example is simulated, and its radio has no reflections and no lost distances. The firmware side compiles for a Cortex-M7, and nobody has
  flown it.

## Next

- [Parts of your own](parts.md): another estimator altogether, or another guidance law.
- [Add to simulated flights](extensions.md): what else an extension can do.

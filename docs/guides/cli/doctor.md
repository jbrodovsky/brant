# Diagnose and compare navigation

Use `brant doctor` to find navigation problems in a flight log, measure drift without GNSS, attribute simulated sensor
errors, check over many runs that a filter knows how wrong it is, see what a flight shows it, list what a filter
estimates, count what it gets, or compare filters on the same recording.

## Before you start

Install `brant` by following [Getting started](../../learn/getting-started.md#install). For `check` and `outage`, use a
PX4 (`.ulg`), ArduPilot (`.bin`) or Brant (`.mcap`) flight log. For `budget`, `consistency`, `sensitivity`, `states`,
`settings` and `timing`, use the config of a flight, a [drive](drive.md) or a trip. `observe` and `budget --over-time`
are for a flight or a trip on the Earth with an extended Kalman filter. For `compare`, use a navigation recording in
MCAP format, or [convert](convert.md) a flight log.

## Steps

### Check a flight log

A source checkout can generate a sample PX4 log with a 60 m GNSS jump lasting 10 s
([Examples](../../learn/examples.md)). Skip the first command if you already have a log:

```bash
cargo run --release -p brant-examples --example log_with_fault
brant doctor check target/gnss-jump.ulg --html target/gnss-jump.html
```

`brant doctor target/gnss-jump.ulg` is shorthand for `brant doctor check target/gnss-jump.ulg`.
`--html` writes a self-contained report with plots, and `--json` writes structured findings. Diagnosis runs locally.

### In a script

Write structured JSON and fail a pipeline on findings at or above a chosen severity (`note`, `warning` or `serious`):

```bash
brant doctor check flight.ulg --json report.json --fail-on serious
```

| Exit code | Meaning |
|---|---|
| `0` | The log was read (without `--fail-on`, this says nothing about what was found) |
| `1` | The log could not be read or a report could not be written |
| `2` | Invalid arguments |
| `3` | At least one finding reached or exceeded `--fail-on` |

The JSON lists every rule's outcome (`found`, `clear` or `not_checked`) and sensor data regularity. A finding has `at_s`, the
seconds from the start of the log to where it shows best, or `null` if it is about the whole flight. The `format` field
increments when a field changes meaning. See the [command-line reference](../../reference/cli.md#brant-doctor-check) for all
options.

### Measure drift without GNSS

Run `brant doctor outage` on a flight log, optionally writing an SVG plot with `--plot`:

```bash
brant fly examples/demo/multirotor.toml
brant doctor outage target/demo/multirotor/flight.mcap --plot target/outage.svg
```

`outage` runs a baseline EKF through the full log with all GNSS fixes. After the first 30 s, it branches an IMU-only copy
every `--every-s` (default 10 s) for `--length-s` (default 60 s) and measures the horizontal distance from the baseline
filter. Only losses fully in the air count, and windows where the log itself lacked GNSS for more than 2 s are skipped.

Use `--json` to write per-second errors for scripts, `--html` to save the summary, or `--gnss-delay-s` to override fix
latency on PX4 or ArduPilot logs.
See the [command-line reference](../../reference/cli.md#brant-doctor-outage) for all options and defaults.

### Find the biggest sensor error

Run `brant doctor budget` on the simulation config of a flight, a drive or a trip:

```bash
brant doctor budget flight.toml --json target/budget.json
```

`budget` runs the config across multiple seeds with all errors enabled, with each error source alone and with no errors.
It uses all CPU cores. Pass `--runs N` to change the number of seeds, `--json FILE` to save the error budget as
structured data, or `--html FILE` to save its summary. The JSON names the section of the config with each sensor, such as
`sensors.gnss`.
See the [command-line reference](../../reference/cli.md#brant-doctor-budget) for all options.

### Follow the errors over a flight

With `--over-time`, `budget` says how large the errors are at each time, and not only for the position:

```bash
brant doctor budget examples/multirotor.toml --over-time --json target/budget.json
```

```text
ekf: one standard deviation of each error, and in brackets what it says itself

time s  horizontal m     height m   velocity m/s       tilt deg    heading deg
2.0      1.71 (1.71)  1.67 (1.67)  0.287 (0.291)  1.114 (1.154)  1.390 (1.534)
16.0     0.64 (0.64)  0.81 (0.80)  0.150 (0.150)  0.371 (0.370)  1.509 (1.550)
...
127.1    0.53 (0.53)  0.63 (0.63)  0.098 (0.098)  0.215 (0.215)  0.668 (0.863)
```

Below that is how much of the variance at the end each source has caused. `--json` has both for about a hundred moments.
The vehicle flies only once, without errors, and the filter's own arithmetic says how each error grows and fades. That
is exact for small errors. To see what large ones do, use the budget without `--over-time`, or
[`consistency`](#check-that-a-filter-knows-how-wrong-it-is).

### See what a flight shows its filter

A filter can only find out what its measurements show, and some of that takes a turn or a change of speed:

```bash
brant doctor observe examples/multirotor.toml
```

```text
ekf: what the measurements show of each state

state                       at the start        is left  times better        shown the most by
...
attitude down                   2.00 deg      0.155 deg          12.9      turning, 51 to 99 s
...
magnetometer bias down           1.00 uT       0.887 uT          1.13                not shown
```

For each state, that is how well it is known at the start and how well at the end if only the measurements count, and
what the vehicle did that showed the most of it. Mixtures of states that the measurements can't tell apart are below the
table. `--json` also has how much was left at each time, and where the vehicle was then.

### Check that a filter knows how wrong it is

A filter states how large its errors may be, and it weighs each measurement by that. A single run can't show whether it is
right, so run the config many times with other random numbers:

```bash
brant doctor consistency examples/multirotor.toml --runs 20 --json target/consistency.json
```

The first table has the RMS of the errors over the runs at about 20 moments, with what the filter states in brackets. The
second has their squares by what it states (NEES), and the third the same for the measurements of each sensor (NIS). For
both, 1 is right, a `+` marks a filter that is too sure of itself, and a `-` one that isn't sure enough. The text says which
range chance explains with so many runs. Runs that end too early are counted apart. `--json` has percentiles over the runs,
too, and in `each_second` those of the errors at every second, which show when the largest one was.

### Find out what a wrong number costs

Give the filter several values of one number, with the same seeds for each:

```bash
brant doctor sensitivity examples/multirotor.toml --sweep estimator.imu_noise_scale=0.5,1,2,5,10,20
```

```text
estimator.imu_noise_scale  runs   position (m)  velocity (m/s)  attitude (degrees)              ratios
0.5                          20  1.266 (1.195)   0.252 (0.124)       2.134 (0.917)  1.20 / 2.24 / 5.87
1                            20  0.938 (1.004)   0.195 (0.113)       1.443 (0.941)  0.97 / 1.86 / 3.39
2                            20  0.876 (0.935)   0.152 (0.112)       1.076 (0.976)  0.94 / 1.40 / 1.87
5                            20  0.868 (0.934)   0.135 (0.133)       0.887 (1.089)  0.93 / 1.01 / 0.95
10                           20  0.867 (0.938)   0.141 (0.161)       0.874 (1.244)  0.93 / 0.87 / 0.68
20                           20  0.866 (0.942)   0.162 (0.208)       0.932 (1.560)  0.92 / 0.78 / 0.55

The estimator is most nearly as wrong as it says with estimator.imu_noise_scale = 5.
```

The simulated IMU of this example has five times the noise of its datasheet, for the vibration, and the study finds that. A
ratio above 1 is an error larger than the filter says. Any number in a section of the config works. One in `[estimator]`
changes only what the filter is told, and one in `[sensors]` changes the sensor. In a list of sections, such as
`[[sensors.imu]]`, each gets the number.

### See what a filter estimates

List the states of the navigation filter that a config asks for, and what each measurement shows of them. Nothing flies:

```bash
brant doctor states examples/multirotor.toml
```

It takes the config of a flight, a drive or a trip. `--json` writes the same for a program.

### Get every number of a filter

List what the filter of a config works with, also what the config leaves to defaults, data sheets and the sensors:

```bash
brant doctor settings examples/multirotor.toml --json target/settings.json
```

Take it when you build the filter yourself, for example in firmware. The numbers are in SI units, and in the JSON file
they have all their digits. A filter that is made of them gives the solutions of the simulated one, to the last bit, if
it has the same versions of all crates. The `Cargo.lock` with those is in the file, too, under `lock_file`. What only
the start knows, such as the biases that were found on the ground, isn't.

A vehicle whose [IMU is noisier](noisy-imu.md) on the ground than stated tells its filter the noise that it measured. The log has
that number. Give the log instead of the config to see it:

```bash
brant doctor settings target/flight/multirotor/flight.mcap
```

### See when the sensors measure

Count how often and how late each sensor of a config measures, and what the filter does with that:

```bash
brant doctor timing examples/multirotor.toml
```

The simulated vehicle stands for ten seconds, which takes a moment. The last line says how long this computer needs for the
estimator in each of them. That is no number for the vehicle's own computer, but it says which of two filters is more work. `--json`
writes the same for a program.

### Compare filters on a recording

1. Create a replay TOML config naming the log and the estimators to compare (for example `examples/demo/replay.toml`):

   ```toml title="replay.toml"
   --8<-- "examples/demo/replay.toml"
   ```

2. Run `brant doctor compare` on the config (here after generating the demo flight):

   ```bash
   brant fly examples/demo/multirotor.toml
   brant doctor compare examples/demo/replay.toml
   ```

Pass `--json` to write machine-readable tables for scripts or `--html` to save the summary. See the
[command-line reference](../../reference/cli.md#brant-doctor-compare) for CLI options and
[strapdown's guide](https://github.com/jbrodovsky/strapdown-rs/tree/main/docs) for every replay config option.

## Check the result

### Findings from check

`brant doctor check` prints a summary followed by each finding's evidence, likely causes and suggested actions:

```text
PX4 1.16.0 on MADE_UP1, 140 s of log. It was in the air for 120 s.
3 serious.

SERIOUS [rule 4] The estimator refused the GNSS position
  In the air, 5.8 % of it was too far from what the estimator expected, all at one time. The longest
  lasted 7.0 s and began at 1:00. At 1:07, this followed: The horizontal position jumped by 60.0 m.
```

![The page: a finding with its evidence, a plot of the innovations, likely causes and what to do](../../figures/doctor_report.png)

Rules check airborne time (excluding the first and last 3 s for most rules). Any rule lacking required signals is listed at
the end under what was not checked, and why (for example, ArduPilot logs only the magnitude of some innovations, so rules 2
and 3 cannot always run):

| Rule | What it checks | Thresholds |
|---|---|---|
| 1 | Innovation spread wider than expected | warning ≥ 1.5×, serious ≥ 2.5× |
| 2 | Mean innovation offset to one side | warning ≥ 0.5 σ, serious ≥ 1 σ |
| 3 | Autocorrelation of innovations | note ≥ 0.7 |
| 4 | Refused measurements and what followed | warning ≥ 1 s, serious ≥ 10 s or followed by a reset |
| 5 | Estimator resets, faults and failsafes | warning, or serious if large or failsafe acted |
| 6 | Vibration and clipped accelerometers | PX4 Flight Review limits (note ≥ 4.9 m/s², warning ≥ 9.8) and ArduPilot limits (warning ≥ 30, serious ≥ 60); serious ≥ 100 clipped samples |
| 7 | IMU biases still drifting late in flight or at limit | warning ≥ 0.3 °/s or 0.15 m/s² |
| 8 | Magnetic field correlated with current/throttle or differing between ground and air | warning ≥ 8 % (or 15 % ground vs. air), serious ≥ 30 % |
| 9 | Barometer correlated with current/throttle or wrong near ground | warning ≥ 1 m, serious ≥ 3 m |
| 10 | GNSS fix timing offset from configured delay | warning ≥ 60 ms, serious ≥ 120 ms |
| 11 | Backwards timestamps and missing IMU data | warning ≥ 20 ms, serious ≥ 0.5 s |
| 12 | Missing, jumping or receiver-flagged bad GNSS fixes | depends on duration and jump size |

An innovation is the difference between a measurement and what the estimator predicted; when well-tuned, innovations look
like zero-mean noise.

### Drift from outage

`brant doctor outage` prints median (`half`), 90th-percentile (`9 in 10`), worst-case and filter-reported horizontal errors:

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

### Sensor error attribution from budget

This output is from `examples/multirotor.toml` with a 30 s GNSS outage
(`gnss_outage = { begin_s = 60.0, duration_s = 30.0 }` in `[source]`):

```text
The largest error of the position without GNSS is 33.50 m, the RMS of the runs with seeds 1 to 20.

source               alone (m)  share (%)  all, with half of it (m)
gyroscope noise          25.01         56                     25.55
GNSS                     11.72         12                     31.93
barometer                10.86         11                     32.15
accelerometer bias        6.68          4                     33.00
accelerometer noise       5.52          3                     33.16
magnetometer              0.85          0                     33.49
start in the air          0.68          0                     33.49
gyroscope bias            0.59          0                     33.50
none of these             0.01          0
left over                              15
```

Read the columns as follows:

- **Measured quantity:** largest position error during `gnss_outage` if present, otherwise RMS position error over the
  whole run.
- **`alone`:** error with only this source enabled (a bias includes both its initial offset and its random walk).
- **`share`:** that source's fraction of the squared total error. Independent errors add in quadrature, so halving the
  largest contributor (here gyroscope noise, from 33.5 m to 25.6 m) helps far more than halving smaller ones.
- **`left over`:** unexplained variance. Mostly Monte Carlo sampling noise: `--runs 80` halves it (at four times the run
  time). If it stays large, errors interact nonlinearly in this flight.
- **`none of these`:** error with all listed sensor errors disabled.

### States of a filter

```text
state                        index   unit      needed by
...
gyroscope bias, down            14  rad/s      gyroscope
barometer bias, up              15      m      barometer
...

measurement         shows        given by  in the scenario
gnss_position    0-2, 6-8   GNSS receiver              yes
baro_height       0-2, 15       barometer              yes
...

No measurement shows 9-11 directly.
```

- The index is the place of a state in the filter, and so in its covariance. `shows` has the places of the states that change what
  the sensor should read.
- What no measurement shows directly is only learnt from how the others move. Here, those are the biases of the accelerometer.
- `in the scenario` says whether the simulated vehicle carries the sensor. It is `-` for a source of positions outside of the
  vehicle, such as a ground station. A recording doesn't say.
- With several IMUs, each has a filter. On the Earth, `[estimator]` decides what is in it: try `imu_calibration`, or `airspeed`.
  A flight in a [local frame](navigation-frame.md), a boat there and a robot have a filter that no setting changes.

`[estimator.blocks]` chooses states one by one, for `kind = "ekf"`:

```toml
[estimator.blocks]
gnss_error = {}                     # the error of the receiver that lasts
gnss_lever_arm = { start_m = 0.3 }  # the antenna may be 0.3 m beside where the config says
gyro_bias = { role = "considered" }
```

- `estimated` is the default role. A `considered` state is never corrected, but the filter counts with how uncertain it is: for
  what the flight shows too weakly. A `left_out` one counts as zero.
- A line under the tables says which states are only considered. `--json` has `"considered": true` for each.
- `gnss_error` takes its size and how long it lasts from `lasting` in `[sensors.gnss]`, unless you state `deviation_m` and
  `time_constant_s`.
- What doesn't go together is refused before the run, such as a barometer without a state for its bias. `brant setup` prints all
  blocks with their defaults.
- [`brant doctor observe`](#see-what-a-flight-shows-its-filter) says whether the flight shows a state that you add, and for a block from this list, `budget --over-time` says
  what it costs to leave one out. It refuses a block that [an extension brings](../extending/states.md): use `budget` by itself, with many runs.
- Without this section, the filter is what it was, to the last bit. With it, each step takes about twice as long, because the filter
  has room for all blocks.

### Rates and delays

This is a config whose GNSS receiver measures five times a second and needs 0.7 s for each fix:

```text
what                         per second  late by, ms
attitude control (computed)       250.0            -
filter (computed)                 100.0            -
guidance (computed)                50.0            -
IMU                               250.0            0
barometer                          25.0            0
magnetometer                       10.0            0
GNSS receiver                       5.0          700

the filter gets  per second  of them left out
baro_height            25.0               0.0
mag_heading            10.0               0.0
gnss_position           5.0               5.0
gnss_velocity           5.0               5.0
```

- Here the filter leaves out every fix, because it can't go back that far. `late_measurements` in `[estimator]` says what it does
  with a late measurement, and `delay_s` in `[sensors.gnss]` how late the fixes come.
- `filter` is how often the filter takes a step by itself. Each measurement can add one, so the second table shows its load.
- A camera is in the first table only: its pictures are for whoever looks at them, and the filter gets none.
- What a flight would refuse about its sensors or its start is refused here, too.

### Filter results from compare

`brant doctor compare` prints acceptance counts, NIS/DOF and (when fixes are withheld) distance from the held-out fixes, and
writes `replay.mcap` and `track.svg` to the output folder:

```text
estimator  segments  accepted  forced  rejected  unused  position NIS/DOF  velocity NIS/DOF
ekf               1       672       0         0       0             1.035             1.002
ukf               1       672       0         0       0             1.036             1.002

distance from the recorded fixes  fixes  RMS m  median m  95% m  max m
ekf                                 143    9.6       3.8   24.4   42.1
ukf                                 143    9.6       3.8   24.4   42.1

The log and the plots are in target/demo/replay.
```

- **Accepted, forced, rejected and unused** summarize how each filter handled GNSS position and velocity fixes.
- **NIS/DOF** should be close to `1` for a well-calibrated filter; higher values mean the filter is overconfident.
- **Distance from the recorded fixes** appears when the config withholds fixes; those fixes contain receiver error and are
  not ground truth.

## Limits

### Check

- **Evidence is measured; causes are general guesses** ordered by overall likelihood, not specific to your airframe.
- **No finding does not prove the flight was healthy.** Always check the list of skipped rules at the end of the report.
- **A log in a [local frame](navigation-frame.md), as of [`drive`](drive.md), is nowhere on the Earth.** The report says so (`is_local` in the JSON), and the rules on GNSS are skipped.
- **Rule 10 underestimates delay error** because estimator velocity partly tracks GNSS.
- **Thresholds for rules 1–3 and 7–12 are Brant's own**, calibrated on 243 public real PX4 logs (releases 1.5–1.18,
  CC BY 4.0 from [Flight Review](https://logs.px4.io/browse); 242 readable). Expect slightly lower separation on unseen
  logs. Vibration alone separates trouble poorly, so it is never serious by itself for PX4.

  | Release | Pilot blamed a sensor or vibration | Pilot called the flight good |
  |---|---|---|
  | 1.13 and later | 27 of 43 flights | 9 of 27 |
  | before 1.13 | 7 of 17 | 3 of 33 |

- **PX4 field names vary by release.** Releases 1.6–1.18 and newer GNSS names are recognized. Before 1.12, PX4 logged
  vibration in another unit or omitted it, so `doctor` computes it from the accelerometer and says so. On 86 flights with
  both signals, computed and logged vibration agree:

  ![The vibration that doctor computes against PX4's own: all flights lie near the line where both are equal](../../figures/doctor_vibration.svg)

### Outage

- **Measures Brant's default EKF, not the onboard autopilot's filter.** PX4 and ArduPilot logs do not contain what their
  own estimators would have done without GNSS.
- **IMU-only during each simulated outage.** A barometer, magnetometer or airspeed sensor would reduce drift.
- **Baseline with all fixes is not ground truth.** It carries receiver error (stated on the last line), which matters in
  the first few seconds after loss.
- **Overlapping outages are not statistically independent.** With 28 overlapping windows in one flight, `9 in 10` is
  approximate and `worst` reflects only this flight.

### Budget

- **Every run must finish.** If any flight fails or ends before `gnss_outage` starts, `budget` stops and reports the
  failing seed and active error source.
- **No `[mavlink]` configs.** Ground-station flights are not repeatable across runs.
- **The estimator configuration stays fixed.** Halving a sensor's noise without retuning the estimator understates how
  much a better sensor could help slightly.
- **Compute time scales with `--runs`.** 20 runs execute roughly 200 simulated flights across all cores and take a few
  minutes.

### Compare

- Multi-IMU flight logs replay only IMU 0. Late GNSS fixes are left unused unless `late_measurements` is set in the
  comparison config.
- For planar recordings with odometry and lidar, use [`brant drive --replay`](drive.md#replay-a-drive).

## Next

- [Convert a flight log](convert.md) into an MCAP recording or a Parquet table.
- Inspect `replay.mcap` in 3D with [`brant-view`](view.md).
- Run diagnostics and comparisons [from Python](python.md).
- Look up all `brant doctor` subcommands in the [command-line reference](../../reference/cli.md#brant-doctor).

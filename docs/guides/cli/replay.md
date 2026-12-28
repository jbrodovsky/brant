# Replay a log through other filters

Run an existing `.mcap` log through one or more navigation filters (wraps `strapdown replay`) to compare algorithms or
tuning on the exact same sensor data.

## Before you start

Install `brant` by following [Getting started](../../learn/getting-started.md#install) and have an `.mcap` log from
[`brant fly`](fly.md), [`brant sail`](sail.md), [`brant record`](record.md) or [`brant convert`](convert.md).

## Steps

1. Create a replay TOML config naming the log and the estimators to compare (for example `examples/demo/replay.toml`):

   ```toml title="replay.toml"
   --8<-- "examples/demo/replay.toml"
   ```

2. Run `brant replay` on the config (here after generating the demo flight):

   ```bash
   brant fly examples/demo/multirotor.toml
   brant replay examples/demo/replay.toml
   ```

Pass `--json` to write machine-readable tables for scripts; see the
[command-line reference](../../reference/cli.md#brant-doctor-compare) for CLI options and
[strapdown's guide](https://github.com/jbrodovsky/strapdown-rs/tree/v2/docs) for every replay config option.

## Check the result

`brant replay` prints acceptance counts, NIS/DOF and (when fixes are withheld) distance from the held-out fixes, and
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

- **`brant drive` logs cannot be replayed** because `replay` filters require an IMU.
- **Multi-IMU flight logs replay only IMU 0**, and **late GNSS fixes are left unused** unless `late_measurements` is set in
  the replay config.

## Next

- Inspect `replay.mcap` in 3D with [`brant-view`](view.md).
- Run replays and get results as Polars data frames [from Python](python.md).
- Look up CLI options in the [command-line reference](../../reference/cli.md#brant-doctor-compare).

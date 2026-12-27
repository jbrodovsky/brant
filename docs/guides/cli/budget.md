# Find the biggest sensor error

Measure which sensor error costs a simulated flight the most, so you know where a better sensor will reduce position error.

## Before you start

Install `brant` by following [Getting started](../../learn/getting-started.md#install) and have a working flight config for
[`brant fly`](fly.md) that uses legs or a mission file (not `[mavlink]`).

## Steps

Run `brant budget` on your flight config:

```bash
brant budget flight.toml
```

`budget` flies the config across multiple seeds with all errors enabled, with each error source alone and with no errors.
It uses all CPU cores and writes no files. Pass `--runs N` to change the number of seeds; see the
[command-line reference](../../reference/cli.md#brant-budget) for all options.

## Check the result

This output is from `examples/multirotor.toml` with a 30 s GNSS outage
(`gnss_outage = { begin_s = 60.0, duration_s = 30.0 }` in `[source]`):

```text
The largest error of the position without GNSS is 33.50 m, the RMS of the flights with seeds 1 to 20.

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
  whole flight.
- **`alone`:** error with only this source enabled (a bias includes both its initial offset and its random walk).
- **`share`:** that source's fraction of the squared total error. Independent errors add in quadrature, so halving the
  largest contributor (here gyroscope noise, from 33.5 m to 25.6 m) helps far more than halving smaller ones.
- **`left over`:** unexplained variance. Mostly Monte Carlo sampling noise: `--runs 80` halves it (at four times the run
  time). If it stays large, errors interact nonlinearly in this flight.
- **`none of these`:** error with all listed sensor errors disabled.

## Limits

- **Every run must finish.** If any flight fails or ends before `gnss_outage` starts, `budget` stops and reports the
  failing seed and active error source.
- **No `[mavlink]` configs.** Ground-station flights are not repeatable across runs.
- **The estimator configuration stays fixed.** Halving a sensor's noise without retuning the estimator understates how
  much a better sensor could help slightly.
- **Compute time scales with `--runs`.** 20 runs execute roughly 200 simulated flights across all cores and take a few
  minutes.

## Next

- Adjust sensor models in your flight config using the [`fly` config reference](../../reference/config-fly.md) and rerun
  [`brant fly`](fly.md).
- Look up all `brant budget` options in the [command-line reference](../../reference/cli.md#brant-budget).

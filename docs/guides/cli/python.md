# Use Brant from Python

Call `brant` commands from a Python script or notebook and receive logs, flight summaries and diagnostics as
[Polars](https://pola.rs) data frames with units in every column name.

## Before you start

Clone the repository as in [Getting started](../../learn/getting-started.md#install) with Rust and Python (or `uv`) installed.
The `brant` package is not on PyPI yet; building from the clone compiles the `brant` binary and takes a few minutes
(a prebuilt wheel needs neither Rust nor a compiler).

## Steps

### Install the package

Install from your checkout:

```bash
uv pip install ./python       # or: pip install ./python
```

### Read a log or run simulations

Read any PX4, ArduPilot or Brant log into Polars data frames:

```python
import brant

log = brant.read("flight.ulg")
log["velocity"]
```

`log.names` lists all unified [signals](convert.md#as-a-table); indexing accepts one signal (`"velocity.north"`) or a
prefix (`"velocity"`), using `null` where timestamps do not align. `log.signals` returns the full long-format table.

Pass either a TOML path or a Python dictionary as a config. For example, compare two estimators across 20 seeds:

```python
import tomllib

config = tomllib.load(open("examples/multirotor.toml", "rb"))
for kind in ["ekf", "ukf"]:
    config["estimator"]["kind"] = kind
    print(kind, brant.fly_many(config, range(20))["position_error_rms_m"].mean())
```

A dictionary has the section `[navigation]` as a file does, so `config["navigation"] = {"frame": "local", …}`
[chooses the frame](navigation-frame.md).

Available functions map directly to CLI commands:

| Function | Returns | Equivalent command |
|---|---|---|
| `read(log)` | log signals as data frames | [`convert`](convert.md#as-a-table) |
| `diagnose(log)` | `findings` table, text report and dictionary | [`doctor check`](doctor.md#check-a-flight-log) |
| `outage(log, length_s=60)` | `drift` over time since GNSS loss | [`doctor outage`](doctor.md#measure-drift-without-gnss) |
| `budget(config, runs=20)` | sensor contributions in `parts`, and run totals in `summary` | [`doctor budget`](doctor.md#find-the-biggest-sensor-error) |
| `convert(log, "flight.mcap")` | replayable `.mcap` recording | [`convert`](convert.md) |
| `compare(log, folder, estimators)` | one row per filter with fix counts | [`doctor compare`](doctor.md#compare-filters-on-a-recording) |
| `fly(config, folder, seed=1)` | errors, legs, measurements and log | [`fly`](fly.md) |
| `fly_many(config, seeds)` | one row per seed in parallel | [`fly`](fly.md) |
| `sail(config, folder, seed=1)` | boat mission results and log | [`sail`](sail.md) |
| `drive(config, folder, replay=log)` | text summary and map files | [`drive`](drive.md#replay-a-drive) |
| `run("doctor", "check", "flight.ulg")` | stdout of any command | [all commands](index.md) |

Pass `replay=log` to `fly` or `sail` to run one estimator from the config on a recording. Pass `None` as the config
to use the default EKF, as in `brant.fly(None, "target/replay", replay="flight.mcap")`. The result has a `filters`
table and an output `folder`. `brant.replay` is an alias for `brant.compare`.

When `fly` or `sail` runs a [hardware configuration](../vehicle/hardware.md), it returns a `Recording`. Use its
`path` to find the MCAP file and `log()` to read it.

You can also run the end-to-end notebook `python/examples/drift.ipynb`, which downloads a public PX4 flight, diagnoses it
and plots GNSS-loss drift in under a minute.

## Check the result

`log["velocity"]` returns a Polars data frame with unit-suffixed columns:

```text
┌────────────┬───────────────┬──────────────┬──────────────┐
│ time_s     ┆ north_m_per_s ┆ east_m_per_s ┆ down_m_per_s │
```

Running `python/examples/drift.ipynb` produces a drift plot over outage duration:

![The horizontal error over the time since the loss of GNSS](../../figures/python_drift.svg)

Command failures raise `brant.BrantError`. A simulated flight that ends badly does not raise; inspect its `bad_end` field
instead.

## Limits

- **Wraps the `brant` binary.** Results match the CLI to the last digit, and new CLI flags work via `brant.run`. You can
  point `BRANT` at another binary, but mismatched output formats raise `BrantError`.
- **`null` means no finite value** (missing measurement or non-finite filter output).
- **No Python filter bindings yet.** Custom Python filter models are tracked under
  [`estimate` #57](https://github.com/jbrodovsky/estimate/issues/57).
- **Tested on Linux only.** The binary compiles for macOS and Windows but has not been run there.

## Next

- Look up CLI options in the [command-line reference](../../reference/cli.md) and config keys in the
  [`fly`](../../reference/config-fly.md) and [`sail`](../../reference/config-sail.md) config references.

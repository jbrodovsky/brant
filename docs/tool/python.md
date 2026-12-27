# From Python

The package `brant` gives you the tools of this section in a notebook or a script. Results are [Polars](https://pola.rs) data frames,
and the name of each column ends in its unit.

It isn't on PyPI yet. In the clone from [Getting started](../learn/getting-started.md#install):

```bash
uv pip install ./python       # or: pip install ./python
```

This builds the program, which takes some minutes and needs Rust. A finished wheel needs neither Rust nor a compiler.

## Read a log

```python
import brant

log = brant.read("flight.ulg")
log["velocity"]
```

```text
┌────────────┬───────────────┬──────────────┬──────────────┐
│ time_s     ┆ north_m_per_s ┆ east_m_per_s ┆ down_m_per_s │
```

`log.names` lists all [signals](convert.md#as-a-table), which have the same names for PX4, ArduPilot and Brant. The name in the brackets is that of
one signal, such as `velocity.north`, or the beginning of several. Where one of them has nothing at a time that another one has, it
is null. `log.signals` is all of it as one long table.

## What it can do

| Function | What it gives | As the command |
|---|---|---|
| `read(log)` | the numbers in a log | [`convert`](convert.md#as-a-table) |
| `diagnose(log)` | `findings` as a table, and the report as text and as a dictionary | [`doctor`](doctor.md) |
| `outage(log, length_s=60)` | `drift`: the error over the time since GNSS was lost | [`outage`](outage.md) |
| `convert(log, "flight.mcap")` | a log that `replay` can run | [`convert`](convert.md) |
| `replay(log, folder, estimators)` | a row for each filter, with what it made of the fixes | [`replay`](replay.md) |
| `fly(config, folder, seed=1)` | the errors, legs and measurements of a simulated flight, and its log | [`fly`](fly.md) |
| `fly_many(config, seeds)` | a row for each seed, several flights at the same time | [`fly`](fly.md) |
| `sail(config, folder, seed=1)` | the same for a boat on its mission | [`sail`](sail.md) |
| `run("plan", "route.toml", …)` | what any other command prints | [all of them](index.md) |

A config is the path of a TOML file, or a dictionary with what would be in it. So this compares a filter in 20 flights with
different noise and gusts:

```python
import tomllib

config = tomllib.load(open("examples/multirotor.toml", "rb"))
for kind in ["ekf", "ukf"]:
    config["estimator"]["kind"] = kind
    print(kind, brant.fly_many(config, range(20))["position_error_rms_m"].mean())
```

If the program can't do something, a `brant.BrantError` says why. A flight that ends badly is no error: its `bad_end` says what happened.

## From a public log to a plot

The notebook `python/examples/drift.ipynb` downloads a flight from PX4's public logs, looks for what is wrong with it, and plots how far
off the navigation is without GNSS. It takes less than a minute, most of it for the download.

![The horizontal error over the time since the loss of GNSS](../figures/python_drift.svg)

## What to know

- **It runs the program.** The package has `brant` in it, and reads the files that it writes. So the numbers are those of the command, to the
  last digit, and a new option of the program works through `brant.run` at once.
- **The program and the package belong together.** The variable `BRANT` can name another program. If that one writes its results in a
  format that the package doesn't know, you get a `BrantError` that says so.
- **Null means that there is no number.** That is so if nothing was measured, and also if a filter came to a number that isn't finite.
- **It has no filters to call from Python.** For models of your own in Python, there will be bindings of
  [`estimate`](https://github.com/jbrodovsky/estimate/issues/57).
- **It was tested on Linux.** The program compiles for macOS and Windows, but nobody has run it there.

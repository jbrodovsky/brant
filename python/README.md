# brant for Python

Reads flight logs of PX4, ArduPilot and Brant, checks their navigation, compares filters, and runs Brant's vehicle
simulations. Tables are [Polars](https://pola.rs) data frames with units in the column names.

```python
import brant

log = brant.read("flight.ulg")
log["velocity"]  # time_s, north_m_per_s, east_m_per_s, down_m_per_s
brant.diagnose("flight.ulg").findings
brant.outage("flight.ulg").drift  # how far off it is without GNSS
```

Use `brant.budget(config).parts` to measure each sensor's contribution to error in a simulated flight, drive or boat trip.
Replay a recording with `brant.fly(None, "out", replay="flight.mcap")`, or use `brant.sail` for a boat recording and
`brant.drive` for a planar drive log. Pass a config to select the vehicle and estimator settings. To run several
filters on a flight log, use `brant.compare("flight.mcap", "out", [{"kind": "ekf"}, {"kind": "ukf"}])`.

The package has the program `brant` in it, runs it and reads what it wrote. So it has no binding to Rust code of its own, can do
what the program can, and gives the same numbers. It needs no Rust compiler. Install it with:

```bash
uv pip install brant
```

`uv tool install brant` installs only the program. `uv pip install ./python` in a clone builds both, which needs Rust.

The guide has [a page about it](https://jbrodovsky.github.io/brant/guides/cli/python/), and `examples/drift.ipynb` goes from a public log to a plot of the drift.
`just python` in the repository builds it and runs its checks.

## License

Licensed under either the Apache License, Version 2.0 or the MIT license, at your option.

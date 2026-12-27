# brant for Python

Reads flight logs of PX4, ArduPilot and Brant, says what is wrong with their navigation, runs them through other filters, and
flies Brant in its simulator. Results are [Polars](https://pola.rs) data frames, and each column says its unit.

```python
import brant

log = brant.read("flight.ulg")
log["velocity"]  # time_s, north_m_per_s, east_m_per_s, down_m_per_s
brant.diagnose("flight.ulg").findings
brant.outage("flight.ulg").drift  # how far off it is without GNSS
```

The package has the program `brant` in it, runs it and reads what it wrote. So it has no binding to Rust code of its own, can do
what the program can, and gives the same numbers. A wheel needs no Rust compiler. It isn't on PyPI yet, so for now it is built
from the repository, which does need one:

```bash
uv pip install ./python
```

The guide has [a page about it](../docs/guides/cli/python.md), and `examples/drift.ipynb` goes from a public log to a plot of the drift.
`just python` in the repository builds it and runs its checks.

## License

Licensed under either the Apache License, Version 2.0 or the MIT license, at your option.

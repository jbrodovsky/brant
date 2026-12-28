"""Runs a log through navigation filters."""

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import polars as pl

from brant.program import AnyPath, config_file, read_json, results_file, run, table


@dataclass(frozen=True)
class Replay:
    """How the filters did."""

    filters: pl.DataFrame
    """A row for each filter: what became of the fixes, and the normalised innovation squared (NIS) per degree of
    freedom, which is about 1 if the filter knows how wrong it is. Those that begin with ``error_at_fixes`` are null
    unless fixes were withheld or corrupted."""

    folder: Path
    """Where ``replay.mcap`` and ``track.svg`` are."""


def compare(
    log: AnyPath,
    output: AnyPath,
    estimators: Sequence[Mapping[str, Any]] = ({"kind": "ekf"},),
    **sections: Mapping[str, Any],
) -> Replay:
    """Run a `log` through these `estimators`, and put the results into the folder `output`.

    The `log` is a geodetic ``.mcap`` file from `fly`, `sail` or `convert`. The `estimators` and the other `sections`
    are those of a config for ``brant doctor compare``. This takes the fixes away for 30 s, again and again::

        brant.compare(log, "out", withhold={"kind": "outages", "on_s": 60.0, "off_s": 30.0})
    """
    config = {
        "source": {"kind": "recording", "path": str(Path(log).resolve()), **sections.pop("source", {})},
        "estimator": [dict(estimator) for estimator in estimators],
        "output": {"folder": str(Path(output).resolve()), **sections.pop("output", {})},
        **sections,
    }
    with config_file(config) as path, results_file(".json") as results:
        run("doctor", "compare", path, "--json", results)
        return _replay_results(read_json(results), output)


replay = compare
"""Run a log through navigation filters. See `compare`."""


def _replay_results(results: dict[str, Any], output: AnyPath) -> Replay:
    return Replay(table(results["filters"], "name", "segments"), Path(output))

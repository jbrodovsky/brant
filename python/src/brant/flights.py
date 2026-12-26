"""Flights and trips in Brant's simulator, one or many at the same time."""

import os
import tempfile
from collections.abc import Iterable
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import polars as pl

from brant.logs import Log, read
from brant.program import AnyPath, BrantError, Config, config_file, has_results, read_json, results_file, run, table


@dataclass(frozen=True)
class Flight:
    """How a flight went, or the trip of a boat."""

    results: dict[str, Any]
    """All that ``--json`` says."""

    folder: Path
    """Where the log and the plots are."""

    command: str = "fly"
    """Which command made it: ``fly`` or ``sail``."""

    @property
    def summary(self) -> dict[str, Any]:
        """The numbers of the whole flight: how long it took, and how far off the navigation was."""
        return {name: value for name, value in self.results.items() if not isinstance(value, dict | list)}

    @property
    def legs(self) -> pl.DataFrame:
        """How close the vehicle was to each leg, or in each stage of its mission."""
        mission = self.results["mission"]
        return table(mission["stages"] if mission else self.results["legs"], "item", "part", "end_s")

    @property
    def measurements(self) -> pl.DataFrame:
        """What became of the measurements of each sensor."""
        return table(self.results["measurements"], "name")

    def log(self) -> Log:
        """Read the log of the flight."""
        name = "sail.mcap" if self.command == "sail" else "flight.mcap"
        return read(self.folder / (f"failed-{name}" if self.results["bad_end"] else name))


def fly(config: Config, output: AnyPath, *, seed: int | None = None) -> Flight:
    """Fly in the simulator as `config` says, and put the log and the plots into the folder `output`.

    `config` is the path of a file for ``brant fly``, or a dictionary with what would be in it. Paths in it are relative
    to the present folder. `seed` settles the noise of the sensors and the gusts, instead of what the config says.

    A flight that ends badly is no error: ``results["bad_end"]`` says why it ended.
    """
    return _simulate("fly", config, output, seed)


def sail(config: Config, output: AnyPath, *, seed: int | None = None) -> Flight:
    """Take a boat through a mission on simulated water as `config` says, and put the log and the plots into `output`.

    This is `fly` for a boat, with the config of ``brant sail``.
    """
    return _simulate("sail", config, output, seed)


def _simulate(command: str, config: Config, output: AnyPath, seed: int | None) -> Flight:
    with config_file(config) as path, results_file(".json") as results:
        arguments = [command, path, "--output", output, "--json", results]
        if seed is not None:
            arguments += ["--seed", str(seed)]
        try:
            run(*arguments)
        except BrantError:
            # A flight that ended badly has results, too. Without them, or with a part of them, something else failed.
            if not has_results(results):
                raise
        return Flight(read_json(results), Path(output), command)


def fly_many(config: Config, seeds: Iterable[int], *, at_once: int | None = None) -> pl.DataFrame:
    """Fly as `config` says once with each of the `seeds`, and give the `Flight.summary` of each as a row.

    `at_once` is how many fly at the same time: one for each core, unless it says otherwise. The logs aren't kept. To
    look at one of the flights, `fly` it with its seed: it is the same again.
    """

    def one(seed: int) -> dict[str, Any]:
        with tempfile.TemporaryDirectory(prefix="brant-") as folder:
            return {"seed": seed, **fly(config, folder, seed=seed).summary}

    with ThreadPoolExecutor(at_once or os.cpu_count()) as pool:
        return table(list(pool.map(one, seeds)), "seed", "bad_end", "duration_s")

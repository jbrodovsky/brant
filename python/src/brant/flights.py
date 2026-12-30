"""Simulated flights and trips, and replays of vehicle recordings."""

import os
import tempfile
from collections.abc import Iterable, Iterator
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager, nullcontext
from dataclasses import dataclass
from pathlib import Path
from typing import Any, cast

import polars as pl

from brant.logs import Log, read
from brant.program import AnyPath, BrantError, Config, config_file, has_results, read_json, results_file, run, table
from brant.replays import Replay, _replay_results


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


@dataclass(frozen=True)
class Recording:
    """The log and measurement counts from a hardware recording."""

    results: dict[str, Any]
    """All that ``--json`` says."""

    @property
    def path(self) -> Path:
        """Path of the recorded log."""
        return Path(self.results["path"])

    def log(self) -> Log:
        """Read the recorded log."""
        return read(self.path)


def fly(
    config: Config | None, output: AnyPath, *, seed: int | None = None, replay: AnyPath | None = None
) -> Flight | Replay | Recording:
    """Simulate a flight, replay a log or record hardware, and put the results into the folder `output`.

    `config` is the path of a file for ``brant fly``, or a dictionary with what would be in it. Paths in it are relative
    to the present folder. `seed` settles the noise of the sensors and the gusts, instead of what the config says.

    Pass `replay` with a recording path to use that recording, or set the source in `config`. With a `replay` path,
    `config` can be `None` to use the default estimator. A replay returns a `Replay` with filter results.
    A hardware source returns a `Recording` with the log path and measurement counts.

    A simulated flight returns a `Flight` even if it ends badly. Its ``results["bad_end"]`` says why it ended.
    """
    return _fly_or_sail("fly", config, output, seed, replay)


def sail(
    config: Config | None, output: AnyPath, *, seed: int | None = None, replay: AnyPath | None = None
) -> Flight | Replay | Recording:
    """Simulate a boat trip, replay a log or record hardware, and put the results into the folder `output`.

    This is `fly` for a boat, with the config of ``brant sail``.
    """
    return _fly_or_sail("sail", config, output, seed, replay)


def drive(config: Config | None, output: AnyPath, *, seed: int | None = None, replay: AnyPath | None = None) -> str:
    """Simulate a drive, replay its planar log or record hardware, and return the ``brant drive`` text report.

    `config` is a TOML file path or a dictionary. Pass `replay` to use a recording or set the source in `config`.
    With a `replay` path, `config` can be `None` to use the default sensors.
    The log, map and plot go in `output`. `seed` sets the random numbers of a simulation.
    """
    with _vehicle_arguments("drive", config, output, seed, replay) as arguments:
        return run(*arguments)


@contextmanager
def _vehicle_arguments(
    command: str,
    config: Config | None,
    output: AnyPath,
    seed: int | None,
    replay: AnyPath | None,
    *options: AnyPath,
) -> Iterator[list[AnyPath]]:
    with config_file(config) if config is not None else nullcontext() as path:
        arguments: list[AnyPath] = [command, "--output", output, *options]
        if seed is not None:
            arguments += ["--seed", str(seed)]
        if replay is not None:
            arguments += ["--replay", replay]
        if path is not None:
            arguments += ["--", path]
        yield arguments


def _fly_or_sail(
    command: str, config: Config | None, output: AnyPath, seed: int | None, replay: AnyPath | None
) -> Flight | Replay | Recording:
    with (
        results_file(".json") as results,
        _vehicle_arguments(command, config, output, seed, replay, "--json", results) as arguments,
    ):
        try:
            run(*arguments)
        except BrantError:
            # A flight that ended badly has results, too. Without complete results, something else failed.
            if not has_results(results) or read_json(results).get("bad_end") is None:
                raise
        data = read_json(results)
    if "filters" in data:
        return _replay_results(data, output)
    if "recorded_s" in data:
        return Recording(data)
    return Flight(data, Path(output), command)


def fly_many(config: Config, seeds: Iterable[int], *, at_once: int | None = None) -> pl.DataFrame:
    """Fly as `config` says once with each of the `seeds`, and give the `Flight.summary` of each as a row.

    `at_once` is how many fly at the same time: one for each core, unless it says otherwise. The logs aren't kept. To
    look at one of the flights, `fly` it with its seed: it is the same again.
    """

    def one(seed: int) -> dict[str, Any]:
        with tempfile.TemporaryDirectory(prefix="brant-") as folder:
            # The CLI accepts an explicit seed only for a simulation.
            flight = cast(Flight, fly(config, folder, seed=seed))
            return {"seed": seed, **flight.summary}

    with ThreadPoolExecutor(at_once or os.cpu_count()) as pool:
        return table(list(pool.map(one, seeds)), "seed", "bad_end", "duration_s")

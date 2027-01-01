"""Flight logs, diagnoses, GNSS outage analysis and sensor error budgets."""

from dataclasses import dataclass
from typing import Any

import polars as pl

from brant.program import AnyPath, Config, config_file, read_json, results_file, run, table


@dataclass(frozen=True)
class Log:
    """The numbers that a log has on the navigation.

    ``log["velocity"]`` is a data frame with the columns ``time_s``, ``north_m_per_s``, ``east_m_per_s`` and
    ``down_m_per_s``. So the name is that of one signal, or how the names of several begin.
    """

    signals: pl.DataFrame
    """A row for each number, with the columns ``signal``, ``unit``, ``time_s`` and ``value``."""

    @property
    def names(self) -> list[str]:
        """The names of all signals, such as ``velocity.north``."""
        return self.signals["signal"].unique(maintain_order=True).to_list()

    def __contains__(self, name: str) -> bool:
        """Whether there is a signal with this `name`, or one whose name begins with it."""
        return any(signal == name or signal.startswith(f"{name}.") for signal in self.names)

    def __getitem__(self, name: str) -> pl.DataFrame:
        """Give the signal `name`, or all whose names begin with it, over ``time_s``.

        Where a signal has nothing at a time that another one has, it is null.
        """
        one = self.signals.filter(pl.col("signal") == name)
        if not one.is_empty():
            column = _column(name, one["unit"][0])
            return one.select("time_s", pl.col("value").alias(column))
        several = self.signals.filter(pl.col("signal").str.starts_with(f"{name}."))
        if several.is_empty():
            raise KeyError(f"the log has no {name}. It has {', '.join(self.names)}")
        columns = [
            (signal, _column(_last_part(name, signal), unit))
            for signal, unit in several.select("signal", "unit").unique(maintain_order=True).iter_rows()
        ]
        frame = several.pivot(on="signal", index="time_s", values="value", aggregate_function="last")
        return frame.rename(dict(columns)).sort("time_s")


def _last_part(beginning: str, signal: str) -> str:
    """Give what `signal` has after this `beginning`, or more if that is only a number."""
    last = signal.removeprefix(f"{beginning}.")
    return f"{beginning}.{last}" if last[0].isdigit() else last


def _column(name: str, unit: str) -> str:
    """Give the name of a column, such as ``north_m_per_s``."""
    words = [name.replace(".", "_")]
    if unit:
        words.append(unit.replace("/", "_per_").replace("^", ""))
    return "_".join(words)


def read(log: AnyPath) -> Log:
    """Read a `log` of PX4 (``.ulg``), ArduPilot (``.bin``) or Brant (``.mcap``).

    It has where the vehicle flew, so think before you share it. The table doesn't say whether that is on the Earth:
    `diagnose` does.
    """
    with results_file(".parquet") as path:
        run("convert", log, "--output", path)
        return Log(pl.read_parquet(path, memory_map=False))


def convert(log: AnyPath, output: AnyPath, *, gnss_delay_s: float | None = None) -> None:
    """Turn a `log` of PX4 or ArduPilot into an ``.mcap`` file for `fly`, `sail` or `compare`.

    A name that ends in ``.parquet`` makes it a table. `gnss_delay_s` is how long a fix was on its way, if the log
    doesn't say it right.
    """
    run("convert", log, "--output", output, *_delay(gnss_delay_s))


def _delay(gnss_delay_s: float | None) -> list[str]:
    return [] if gnss_delay_s is None else ["--gnss-delay-s", repr(float(gnss_delay_s))]


_FINDING = {
    "rule": pl.Int64,
    "severity": pl.String,
    "title": pl.String,
    "evidence": pl.String,
    "causes": pl.List(pl.String),
    "actions": pl.List(pl.String),
}


@dataclass(frozen=True)
class Diagnosis:
    """What is wrong with the navigation in a log."""

    report: dict[str, Any]
    """All that ``brant doctor check --json`` says. ``is_local`` is true for a log that is nowhere on the Earth."""

    text: str
    """The report to read."""

    @property
    def findings(self) -> pl.DataFrame:
        """A row for each finding, with the ``rule`` that made it."""
        rows = [
            {"rule": check["rule"], **finding}
            for check in self.report["checks"]
            for finding in check.get("findings", [])
        ]
        return pl.DataFrame(rows, schema=_FINDING)

    def __str__(self) -> str:
        """The report to read."""
        return self.text


def diagnose(log: AnyPath) -> Diagnosis:
    """Say what is wrong with the navigation in a `log` of PX4, ArduPilot or Brant."""
    with results_file(".json") as path:
        text = run("doctor", "check", log, "--json", path)
        return Diagnosis(read_json(path), text)


@dataclass(frozen=True)
class Outages:
    """How far off the navigation would have been without GNSS."""

    drift: pl.DataFrame
    """The horizontal error over ``time_s`` since the loss: ``median_m``, ``nine_in_ten_m``, ``largest_m``, and
    ``stated_m``, which is what the filter says itself."""

    count: int
    """How many losses there were."""

    reference_m: float
    """How far off the filter with all fixes takes itself to be."""


def outage(log: AnyPath, *, length_s: int = 60, every_s: int = 10, gnss_delay_s: float | None = None) -> Outages:
    """Take GNSS away from a `log` for `length_s`, again and again `every_s`, and say how far Brant's filter drifts."""
    with results_file(".json") as path:
        seconds = ["--length-s", str(length_s), "--every-s", str(every_s)]
        run("doctor", "outage", log, *seconds, "--json", path, *_delay(gnss_delay_s))
        results = read_json(path)
    return Outages(
        table(results["drift"], "time_s", "median_m", "nine_in_ten_m", "largest_m", "stated_m"),
        results["count"],
        results["reference_m"],
    )


@dataclass(frozen=True)
class Budget:
    """How much each source of sensor error costs a simulated flight, drive or boat trip."""

    summary: dict[str, Any]
    """The run count, seed, error measure and totals."""

    parts: pl.DataFrame
    """A row for each source: its section of the config, its error alone, its share, and the total with half of it."""


def budget(config: Config, *, runs: int = 20) -> Budget:
    """Measure the sources of error in a simulated flight, drive or trip using `runs` seeds for each set of errors."""
    with config_file(config) as path, results_file(".json") as output:
        run("doctor", "budget", path, "--runs", str(runs), "--json", output)
        results = read_json(output)
    parts = table(results.pop("parts"), "source", "section", "number", "alone_m", "share", "whole_with_half_m")
    return Budget(results, parts)

"""Finds the program `brant` and runs it."""

import json
import os
import shutil
import signal
import subprocess
import sysconfig
import tempfile
from collections.abc import Iterator, Mapping
from contextlib import contextmanager
from pathlib import Path
from typing import Any

import polars as pl
import tomli_w

AnyPath = str | os.PathLike[str]
"""A path as a string or a `Path`."""

Config = AnyPath | Mapping[str, Any]
"""A config: the path of a TOML file, or what would be in it."""


_FORMAT = 1
"""The ``format`` of all results in JSON, of ``brant doctor`` too. It counts up when a field changes its meaning."""


class BrantError(Exception):
    """The program `brant` couldn't do what it was asked for. The text says why."""


def find_program() -> Path:
    """Find the program `brant`.

    It is the one that the environment variable ``BRANT`` names, or else the one that was installed with this package,
    or else the first one on the ``PATH``.
    """
    if named := os.environ.get("BRANT"):
        return Path(named)
    name = "brant.exe" if os.name == "nt" else "brant"
    folders = [sysconfig.get_path("scripts"), sysconfig.get_path("scripts", sysconfig.get_preferred_scheme("user"))]
    for folder in folders:
        if (program := Path(folder) / name).is_file():
            return program
    if on_path := shutil.which(name):
        return Path(on_path)
    raise BrantError("the program `brant` isn't there. Install this package again, or set BRANT to its path")


def run(*arguments: AnyPath) -> str:
    """Run `brant` with these `arguments`, and give what it printed.

    For the commands that have no function here, such as ``brant.run("setup", "flight")``.

    Raises:
        BrantError: If the program fails. The text is what it said.

    """
    words = [os.fspath(argument) for argument in arguments]
    with subprocess.Popen(
        [find_program(), *words],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        stdin=subprocess.DEVNULL,
        encoding="utf-8",
    ) as process:
        try:
            stdout, stderr = process.communicate()
        except KeyboardInterrupt:
            # The first interrupt asks the recorder to flush and publish its log.
            # Ignore further terminal delivery while waiting for that shutdown.
            previous = signal.signal(signal.SIGINT, signal.SIG_IGN)
            try:
                if os.name != "nt":
                    try:
                        process.send_signal(signal.SIGINT)
                    except ProcessLookupError:
                        pass
                stdout, stderr = process.communicate()
                if process.returncode != 0:
                    raise
            finally:
                signal.signal(signal.SIGINT, previous)
        if process.returncode != 0:
            raise BrantError(stderr.strip().removeprefix("error: ") or f"brant ended with {process.returncode}")
    return stdout


@contextmanager
def results_file(suffix: str) -> Iterator[Path]:
    """Give the path of a file for the results of the program, which is gone afterwards."""
    with tempfile.TemporaryDirectory(prefix="brant-") as folder:
        yield Path(folder) / f"results{suffix}"


@contextmanager
def config_file(config: Config) -> Iterator[Path]:
    """Give the path of the `config`, which is written to a file for as long as it takes if it isn't one."""
    if not isinstance(config, Mapping):
        yield Path(config)
        return
    with results_file(".toml") as path:
        path.write_text(tomli_w.dumps(config), encoding="utf-8")
        yield path


_TEXTS = ("bad_end", "part", "name")


def table(rows: list[dict[str, Any]], *first: str) -> pl.DataFrame:
    """Give the `rows` as a data frame, with the columns `first` before the others."""
    frame = pl.DataFrame(rows, infer_schema_length=None)
    # A column of numbers in which there is none would have no type, and couldn't be put together with others.
    unknown = [name for name, kind in frame.schema.items() if kind == pl.Null]
    frame = frame.with_columns(pl.col(name).cast(pl.String if name in _TEXTS else pl.Float64) for name in unknown)
    leading = [name for name in first if name in frame.columns]
    return frame.select(*leading, pl.exclude(leading)) if leading else frame


def read_json(path: Path) -> dict[str, Any]:
    """Read the results that the program wrote to `path`, without their ``format``.

    Raises:
        BrantError: If the program is so much older or newer that its results mean something else.

    """
    results = json.loads(path.read_text(encoding="utf-8"))
    found = results.pop("format", None) if isinstance(results, dict) else None
    if found != _FORMAT:
        raise BrantError(
            f"{find_program()} writes its results in format {found}, but this package reads format {_FORMAT}. "
            "Take the program that was installed with this package, or a package that fits it"
        )
    return results


def has_results(path: Path) -> bool:
    """Whether the program wrote results to `path`, and all of them."""
    try:
        json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return False
    return True

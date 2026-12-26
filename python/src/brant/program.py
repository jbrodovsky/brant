"""Finds the program `brant` and runs it."""

import json
import os
import shutil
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

    For the commands that have no function here, such as ``brant.run("plan", "route.toml", "-o", "mission.toml")``.

    Raises:
        BrantError: If the program fails. The text is what it said.

    """
    words = [os.fspath(argument) for argument in arguments]
    done = subprocess.run(
        [find_program(), *words], capture_output=True, stdin=subprocess.DEVNULL, encoding="utf-8", check=False
    )
    if done.returncode != 0:
        raise BrantError(done.stderr.strip().removeprefix("error: ") or f"brant ended with {done.returncode}")
    return done.stdout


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


def table(rows: list[dict[str, Any]], *first: str) -> pl.DataFrame:
    """Give the `rows` as a data frame, with the columns `first` before the others."""
    frame = pl.DataFrame(rows, infer_schema_length=None)
    leading = [name for name in first if name in frame.columns]
    return frame.select(*leading, pl.exclude(leading)) if leading else frame


def read_json(path: Path) -> Any:
    """Read the results that the program wrote to `path`."""
    return json.loads(path.read_text(encoding="utf-8"))

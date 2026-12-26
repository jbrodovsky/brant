"""Drives of rovers and boats, on which ArduPilot's EKF3 is compared, too.

ArduPilot runs as a separate program, apart from this repository, and only its logs are read. `results/ground.json`
has the scores, and `just scoreboard` doesn't make them again.
"""

import json
from dataclasses import dataclass
from pathlib import Path

from brant_scoreboard.results import FOLDER
from brant_scoreboard.scores import Score, Tally, tally

GROUND = FOLDER / "ground.json"
OTHERS = {"ekf2": "EKF2", "ardupilot": "ArduPilot"}
"""What Brant is compared with, as in the file and on the page."""


@dataclass(frozen=True)
class Drive:
    """How far off each filter is on one drive, in the 60 s of every 180 s without fixes."""

    name: str
    """The number of the simulated drive, or the id of the public log."""
    kind: str
    """`rover` or `boat`."""
    is_simulated: bool
    scores: dict[str, Score]


def read(path: Path = GROUND) -> list[Drive]:
    """The drives, in the order of the file."""
    drives = json.loads(path.read_text())
    return [
        Drive(**{**drive, "scores": {name: Score(**score) for name, score in drive["scores"].items()}})
        for drive in drives
    ]


def against(drives: list[Drive], other: str, measure: str) -> Tally:
    """On how many of `drives` Brant does better than `other`, one of [`OTHERS`], by this field of `Score`."""
    return tally([{"brant": drive.scores["brant"], "ekf2": drive.scores[other]} for drive in drives], measure)

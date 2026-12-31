"""Writes the page that compares how robots drive from room to room."""

from pathlib import Path

import numpy as np

from brant_scoreboard.filters import BRANT
from brant_scoreboard.page import fill, table
from brant_scoreboard.rooms import PROGRAMS, Runs, asked, count, in_common

PAGE = BRANT / "docs/reference/driving-scoreboard.md"
HEADING = ["", *PROGRAMS.values()]


def arrivals(runs: Runs) -> str:
    """What became of all goals."""
    ends = {
        "Arrived": "arrived",
        "Gave up": "gave-up",
        "Took longer than 3 minutes": "too-long",
        "Touched something": "touched",
    }
    rows = [[name, *(str(count(of, how)) for of in runs.values())] for name, how in ends.items()]
    tried = [sum(len(run.goals) for run in of) for of in runs.values()]
    rows.append(["Not tried any more", *(str(asked(of) - n) for of, n in zip(runs.values(), tried, strict=True))])
    return table(HEADING, rows)


def drives(runs: Runs) -> str:
    """How the drives went on which both arrived."""
    common = in_common(runs).values()
    seconds = [[went.seconds for went in of] for of in common]
    off = [[100 * went.off_m for went in of] for of in common]
    nearest = [[100 * went.nearest_m for went in of] for of in common]
    rows = [
        ["Time, median", *(f"{np.median(of):.1f} s" for of in seconds)],
        ["Time, all together", *(f"{sum(of) / 60:.1f} min" for of in seconds)],
        ["Off the goal at the end, mean", *(f"{np.mean(of):.1f} cm" for of in off)],
        ["Off the goal at the end, worst", *(f"{max(of):.1f} cm" for of in off)],
        ["Nearest to anything on a drive, median", *(f"{np.median(of):.1f} cm" for of in nearest)],
        ["Nearest to anything on all drives", *(f"{min(of):.1f} cm" for of in nearest)],
    ]
    return table(HEADING, rows)


def costs(runs: Runs) -> str:
    """What each needed."""
    driven = {name: sum(went.seconds for run in of for went in run.goals) for name, of in runs.items()}
    used = {name: sum(run.cost.processor_s for run in of) for name, of in runs.items()}
    rows = [
        ["Processor time for each second of driving", *(f"{used[name] / driven[name]:.2f} s" for name in runs)],
        [
            "Memory: the most of each process, added up",
            *(f"{max(run.cost.memory_mb for run in of):.0f} MB" for of in runs.values()),
        ],
    ]
    return table(HEADING, rows)


def write(runs: Runs, page: Path = PAGE) -> None:
    """Brings the tables of the page up to date. The text around them is written by hand."""
    parts = {"Arrivals": arrivals(runs), "Drives": drives(runs), "Costs": costs(runs)}
    page.write_text(fill(page.read_text(), parts, "just driving-scoreboard"))

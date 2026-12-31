"""Writes the page that compares maps."""

from pathlib import Path

from brant_scoreboard.filters import BRANT
from brant_scoreboard.page import fill, table
from brant_scoreboard.slam import PROGRAMS, Drive
from brant_scoreboard.ways import WayScore

PAGE = BRANT / "docs/reference/mapping-scoreboard.md"


def both(scores: list[WayScore]) -> list[str]:
    """The RMS of each in cm, with the smaller one in bold, and the largest error."""
    best = min(round(100 * score.rms) for score in scores)
    texts = []
    for score in scores:
        rms = round(100 * score.rms)
        texts.append(f"{f'**{rms}**' if rms == best else rms} ({100 * score.worst:.0f})")
    return texts


def errors(drives: list[Drive]) -> str:
    """How far off each was, with one row for each recording."""
    rows = []
    for drive in drives:
        live = both([drive.results[program].live for program in PROGRAMS])
        final = both([drive.results[program].final for program in PROGRAMS])
        rows.append([f"`{drive.name}`", f"{drive.way_m:.0f} m", f"{100 * drive.wheels.rms:.0f}", *live, *final])
    heading = [
        "Recording",
        "Way",
        "Wheels alone",
        "On the way: Brant",
        "slam_toolbox",
        "At the end: Brant",
        "slam_toolbox",
    ]
    return f"{table(heading, rows)}\n\n{coverage(drives)}"


def coverage(drives: list[Drive]) -> str:
    """How much of the way at the end each program knows."""
    parts = []
    for program, name in PROGRAMS.items():
        covered = [100 * drive.results[program].covered for drive in drives]
        parts.append(f"that of {name} {min(covered):.1f} to {max(covered):.1f}%")
    return f"Of the times that count in a recording, the finished way covers these parts: {' and '.join(parts)}."


def costs(drives: list[Drive]) -> str:
    """What each needed."""
    rows = []
    for drive in drives:
        of = [drive.results[program].cost for program in PROGRAMS]
        times = [f"{cost.processor_s:.0f} s" for cost in of]
        rows.append(
            [f"`{drive.name}`", f"{drive.minutes:.0f} min", *times, *(f"{cost.memory_mb:.0f} MB" for cost in of)]
        )
    heading = ["Recording", "Lasts", "Processor time: Brant", "slam_toolbox", "Memory: Brant", "slam_toolbox"]
    return table(heading, rows)


def write(drives: list[Drive], page: Path = PAGE) -> None:
    """Brings the tables of the page up to date. The text around them is written by hand."""
    parts = {"Errors": errors(drives), "Costs": costs(drives)}
    page.write_text(fill(page.read_text(), parts, "just mapping-scoreboard"))

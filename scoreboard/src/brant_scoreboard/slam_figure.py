"""Draws how far off each program was on each recording."""

import math
from pathlib import Path

from brant_scoreboard.filters import BRANT
from brant_scoreboard.slam import PROGRAMS, Drive

FIGURE = BRANT / "docs/figures/mapping-scoreboard.svg"
COLORS = {"brant": "#1a73e8", "slam_toolbox": "#e8710a"}
"""The first two of the guide's figures."""
INK, GRID = "#5f6368", "#d9dce0"
WIDTH, ROW, LEFT, RIGHT, TOP, BOTTOM = 800, 34, 235, 30, 44, 52
FROM_CM, TO_CM = 2.0, 1000.0
TICKS_CM = (2, 5, 10, 20, 50, 100, 200, 500, 1000)


def across(error_cm: float) -> float:
    """Where an error is on the logarithmic axis."""
    part = math.log(error_cm / FROM_CM) / math.log(TO_CM / FROM_CM)
    return LEFT + part * (WIDTH - LEFT - RIGHT)


def text(x: float, y: float, words: str, anchor: str = "start", color: str = INK) -> str:
    """A label."""
    return f'<text x="{x:.1f}" y="{y:.1f}" text-anchor="{anchor}" fill="{color}">{words}</text>'


def mark(program: str, x: float, y: float) -> str:
    """The sign of a program: a dot or a square, so that it doesn't take colors to tell them apart."""
    if program == "brant":
        return f'<circle cx="{x:.1f}" cy="{y:.1f}" r="6" fill="{COLORS[program]}"/>'
    return f'<rect x="{x - 5:.1f}" y="{y - 5:.1f}" width="10" height="10" fill="{COLORS[program]}"/>'


def row(drive: Drive, y: float) -> list[str]:
    """What there is of one recording."""
    errors = {program: across(100 * drive.results[program].final.rms) for program in PROGRAMS}
    low, high = min(errors.values()), max(errors.values())
    return [
        text(LEFT - 12, y + 4, f"{drive.name}, {drive.way_m:.0f} m", "end"),
        f'<line x1="{low:.1f}" x2="{high:.1f}" y1="{y}" y2="{y}" stroke="{INK}" stroke-width="2"/>',
        *(mark(program, x, y) for program, x in errors.items()),
    ]


def draw(drives: list[Drive]) -> str:
    """The figure as SVG."""
    bottom = TOP + ROW * len(drives)
    height = bottom + BOTTOM
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {WIDTH} {height}" width="{WIDTH}" height="{height}" '
        'font-family="sans-serif" font-size="13">',
        f'<rect width="{WIDTH}" height="{height}" fill="#ffffff"/>',
    ]
    for tick in TICKS_CM:
        x = across(tick)
        parts += [f'<line x1="{x:.1f}" x2="{x:.1f}" y1="{TOP}" y2="{bottom}" stroke="{GRID}"/>']
        parts += [text(x, bottom + 18, str(tick), "middle")]
    parts += [
        text((LEFT + WIDTH - RIGHT) / 2, bottom + 40, "RMS error of the finished way (cm, logarithmic)", "middle")
    ]
    for number, (program, name) in enumerate(PROGRAMS.items()):
        x = LEFT + 6 + 110 * number
        parts += [mark(program, x, 22), text(x + 14, 26, name)]
    for number, drive in enumerate(drives):
        parts += row(drive, TOP + ROW * (number + 0.5))
    return "\n".join([*parts, "</svg>"]) + "\n"


def save(drives: list[Drive], path: Path = FIGURE) -> None:
    """Writes the figure."""
    path.write_text(draw(drives))

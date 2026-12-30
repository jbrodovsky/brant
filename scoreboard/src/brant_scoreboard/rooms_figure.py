"""Draws at how many goals each program had arrived after which time."""

from pathlib import Path

from brant_scoreboard.filters import BRANT
from brant_scoreboard.rooms import PROGRAMS, Run, Runs, asked

FIGURE = BRANT / "docs/figures/driving-scoreboard.svg"
COLORS = {"brant": "#1a73e8", "nav2": "#e8710a"}
"""The first two of the guide's figures."""
DASHES = {"brant": "none", "nav2": "7 4"}
"""So that it doesn't take colors to tell them apart."""
INK, GRID = "#5f6368", "#d9dce0"
WIDTH, HEIGHT, LEFT, RIGHT, TOP, BOTTOM = 800, 400, 70, 110, 24, 56
LONGEST_S = 120.0


def across(seconds: float) -> float:
    """Where a time is."""
    return LEFT + seconds / LONGEST_S * (WIDTH - LEFT - RIGHT)


def up(share: float) -> float:
    """Where a share of all goals is."""
    return HEIGHT - BOTTOM - share * (HEIGHT - TOP - BOTTOM)


def text(x: float, y: float, words: str, anchor: str = "middle", color: str = INK) -> str:
    """A label."""
    return f'<text x="{x:.1f}" y="{y:.1f}" text-anchor="{anchor}" fill="{color}">{words}</text>'


def steps(runs: list[Run]) -> list[tuple[float, float]]:
    """After which time which share of the goals was reached."""
    times = sorted(went.seconds for run in runs for went in run.goals if went.how == "arrived")
    corners = [(0.0, 0.0)]
    for number, time in enumerate(time for time in times if time <= LONGEST_S):
        corners += [(time, number / asked(runs)), (time, (number + 1) / asked(runs))]
    return [*corners, (LONGEST_S, corners[-1][1])]


def draw(runs: Runs) -> str:
    """The figure as SVG."""
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {WIDTH} {HEIGHT}" width="{WIDTH}" height="{HEIGHT}" '
        'font-family="sans-serif" font-size="13">',
        f'<rect width="{WIDTH}" height="{HEIGHT}" fill="#ffffff"/>',
    ]
    for percent in range(0, 101, 20):
        y = up(percent / 100)
        parts.append(f'<line x1="{LEFT}" x2="{WIDTH - RIGHT}" y1="{y:.1f}" y2="{y:.1f}" stroke="{GRID}"/>')
        parts.append(text(LEFT - 8, y + 4, f"{percent} %", "end"))
    parts += [text(across(tick), HEIGHT - BOTTOM + 20, str(tick)) for tick in range(0, int(LONGEST_S) + 1, 20)]
    parts.append(text(across(LONGEST_S / 2), HEIGHT - 12, "Seconds since it set out for the goal"))
    ends = {}
    for name, of in runs.items():
        corners = steps(of)
        ends[name] = up(corners[-1][1])
        line = " ".join(f"{across(time):.1f},{up(share):.1f}" for time, share in corners)
        style = f'stroke="{COLORS[name]}" stroke-width="2.5" stroke-dasharray="{DASHES[name]}"'
        parts.append(f'<polyline points="{line}" fill="none" {style}/>')
    # The names stand beside the ends of the lines, but not on each other.
    lowest = TOP
    for name in sorted(ends, key=ends.__getitem__):
        lowest = max(lowest, ends[name])
        parts.append(text(WIDTH - RIGHT + 8, lowest + 4, PROGRAMS[name], "start", COLORS[name]))
        lowest += 18
    return "\n".join([*parts, "</svg>"]) + "\n"


def save(runs: Runs, path: Path = FIGURE) -> None:
    """Writes the figure."""
    path.write_text(draw(runs))

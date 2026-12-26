"""Runs both filters on the flights, and says on how many each did better."""

import math
import shlex
import subprocess
from collections import Counter
from collections.abc import Iterable
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from statistics import median

FILTERS = {"brant": "strapdown, all", "ekf2": "EKF2, all"}
"""What the program calls the two filters with every sensor. Brant navigates with strapdown."""

CONDITIONS = {
    "all sensors": (),
    "no magnetometer": ("--without-mag",),
    "noisy IMU": ("--noisy-imu",),
    "late GNSS": ("--late-gnss", "0.3"),
}
"""What is wrong with the sensors, as arguments of the program."""

EVERY_FIX = ("--every-fix",)
OUTAGES = ("--outage", "120", "60")
TIE = 0.02
"""Two errors are a tie if they differ by less than this share of the larger one, and two log scores by less than it."""


@dataclass(frozen=True)
class Score:
    """How far one filter was from the fixes on one flight. The errors are horizontal and in metres."""

    median: float
    rms: float
    position_log_score: float | None = None
    velocity_log_score: float | None = None


def parse(output: str, with_log_scores: bool) -> dict[str, Score | None]:
    """The scores of both filters in what the program printed, or `None` for a filter of which it says that it failed.

    Raises a `ValueError` if there is no line on a filter, or one that is neither.
    """
    scores: dict[str, Score | None] = {}
    for key, name in FILTERS.items():
        line = next((line for line in output.splitlines() if line.strip().startswith(name)), None)
        if line is None:
            raise ValueError(f"nothing on {name}")
        rest = line.split(name, 1)[1]
        if rest.strip().startswith("failed:"):
            scores[key] = None
            continue
        try:
            numbers = [float(word) for word in rest.replace("%", "").split()]
            logs = (numbers[5], numbers[7]) if with_log_scores else ()
            scores[key] = Score(numbers[1], numbers[2], *logs)
        except (IndexError, ValueError) as error:
            raise ValueError(f"not the scores of a filter: {line}") from error
    return scores


def score(program: Path, log: Path, condition: str, schedule: tuple[str, ...]) -> dict[str, Score | None]:
    """Runs both filters over `log`. A filter that fails has no score, and the other still has one.

    Raises a `RuntimeError` with what the program printed if it didn't get to both filters, or if both failed:
    then it is the log or the command that is wrong, and nothing was compared.
    """
    command = [program, log, "--all-sensors", *schedule, *CONDITIONS[condition], "--threads", "1"]
    done = subprocess.run(command, capture_output=True, text=True, check=False)
    printed = f"{shlex.join(map(str, command))} ended with {done.returncode}:\n{done.stdout}{done.stderr}"
    try:
        both = parse(done.stdout, schedule == EVERY_FIX)
    except ValueError as error:
        raise RuntimeError(f"{error}. {printed}") from error
    # It ends with 1 if any filter failed, also one that isn't on the page.
    if done.returncode not in (0, 1) or not any(both.values()):
        raise RuntimeError(printed)
    return both


def score_all(
    program: Path, converted: Path, names: list[str], threads: int
) -> dict[tuple[str, tuple[str, ...]], dict[str, dict[str, Score | None]]]:
    """The scores by condition and schedule, and then by flight."""
    jobs = [
        (name, condition, schedule) for condition in CONDITIONS for schedule in (EVERY_FIX, OUTAGES) for name in names
    ]
    results: dict = {(condition, schedule): {} for _, condition, schedule in jobs}
    with ThreadPoolExecutor(threads) as pool:
        scored = pool.map(lambda job: score(program, converted / f"{job[0]}.mcap", job[1], job[2]), jobs)
        for number, ((name, condition, schedule), both) in enumerate(zip(jobs, scored, strict=True), 1):
            results[condition, schedule][name] = both
            print(f"run {number} of {len(jobs)}: {name}, {condition}, {' '.join(schedule)}", flush=True)
    return results


def better(brant: float | None, ekf2: float | None, is_log_score: bool = False) -> str:
    """Which filter has the lower number: `brant`, `ekf2` or `tie`. One that failed loses."""
    if brant is None or ekf2 is None:
        return "tie" if brant is ekf2 else "ekf2" if brant is None else "brant"
    margin = TIE if is_log_score else TIE * max(brant, ekf2)
    if abs(brant - ekf2) < margin:
        return "tie"
    return "brant" if brant < ekf2 else "ekf2"


@dataclass(frozen=True)
class Tally:
    """On how many flights each filter did better."""

    brant: int
    ekf2: int
    ties: int
    ratio: float
    """The median over the flights of Brant's error over EKF2's. NaN for log scores, which can be negative."""


def tally(flights: Iterable[dict[str, Score | None]], measure: str) -> Tally:
    """Counts who did better by the field of [`Score`] that `measure` names."""
    pairs = [tuple(getattr(both[key], measure, None) for key in FILTERS) for both in flights]
    is_log_score = measure.endswith("log_score")
    counts = Counter(better(*pair, is_log_score) for pair in pairs)
    ratios = [brant / ekf2 for brant, ekf2 in pairs if brant is not None and ekf2]
    ratio = math.nan if is_log_score or not ratios else median(ratios)
    return Tally(counts["brant"], counts["ekf2"], counts["tie"], ratio)

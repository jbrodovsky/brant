"""How far a way through a building is from the published places, and what it took to find it."""

import os
import subprocess
from dataclasses import dataclass
from pathlib import Path

import numpy as np

FORWARD_M = 0.275
"""How far in front of the middle of the robot the lidar is. The published places are those of the lidar."""
WINDOW_S = 2.0
DOUBTFUL_M = 0.1
MARGIN_S = 5.0
"""See [`trusted`]."""
AROUND = 5
"""So many places before and after a piece of a way show how the axes of the wheels are turned there."""


@dataclass(frozen=True)
class WayScore:
    """How far off the robot was, in m, after the whole way was laid over the published one as well as possible."""

    rms: float
    worst: float


@dataclass(frozen=True)
class Cost:
    """What a program needed."""

    processor_s: float
    """The time on all cores together."""
    memory_mb: float
    """The most memory at one time."""


def middle_of(lidar: np.ndarray) -> np.ndarray:
    """The time, x, y and heading of the robot, from those of the lidar."""
    heading = np.unwrap(lidar[:, 3])
    x, y = lidar[:, 1] - FORWARD_M * np.cos(heading), lidar[:, 2] - FORWARD_M * np.sin(heading)
    return np.column_stack([lidar[:, 0], x, y, heading])


def at(times: np.ndarray, poses: np.ndarray) -> np.ndarray:
    """The x, y and heading at these times, on straight lines between two poses."""
    return np.column_stack([np.interp(times, poses[:, 0], poses[:, column]) for column in (1, 2, 3)])


def moved(poses: np.ndarray, times: np.ndarray) -> np.ndarray:
    """How far forward and to the left the robot went in the time around each of `times`."""
    before, after = (at(times + side * WINDOW_S / 2, poses) for side in (-1, 1))
    (x, y), heading = (after - before)[:, :2].T, before[:, 2]
    return np.column_stack([np.cos(heading) * x + np.sin(heading) * y, np.cos(heading) * y - np.sin(heading) * x])


def trusted(times: np.ndarray, reference: np.ndarray, wheels: np.ndarray) -> np.ndarray:
    """At which of `times` the published places can be right.

    Here and there they slide along a corridor and jump back. Over two seconds the wheels are good to a few centimetres,
    so where the two are far apart, the places are wrong. Nothing within [`MARGIN_S`] of that counts for anybody.
    """
    every = np.arange(reference[0, 0] + WINDOW_S / 2, reference[-1, 0] - WINDOW_S / 2, 0.1)
    apart = np.linalg.norm(moved(reference, every) - moved(wheels, every), axis=1)
    wrong = every[apart > DOUBTFUL_M]
    near = np.searchsorted(wrong, times - MARGIN_S) < np.searchsorted(wrong, times + MARGIN_S)
    inside = (times >= reference[0, 0]) & (times <= reference[-1, 0])
    return inside & ~near


def laid_over(points: np.ndarray, truth: np.ndarray) -> np.ndarray:
    """`points`, turned and moved so that the squares of the distances to `truth` are as small as possible."""
    return (points - points.mean(0)) @ rotation(points, truth) + truth.mean(0)


def filled_in(places: np.ndarray, times: np.ndarray, wheels: np.ndarray) -> np.ndarray:
    """The x and y at `times` of a way of which only some `places` are known, each with its time.

    Before the first and after the last, they aren't numbers. A robot that stands for a minute and then drives to its
    next place wasn't halfway there after half that time. So in between, it goes as its wheels say, turned and moved so
    that it comes to both places.
    """
    known, there, here = places[:, 1:3], at(places[:, 0], wheels)[:, :2], at(times, wheels)[:, :2]
    before = np.clip(np.searchsorted(places[:, 0], times, side="right") - 1, 0, len(places) - 2)
    pieces = [slice(max(0, k - AROUND), k + AROUND + 2) for k in range(len(places) - 1)]
    turns = np.array([rotation(there[piece], known[piece]) for piece in pieces])
    # What is left when the wheels have gone from one place to the next is spread over the way between them.
    left = np.diff(known, axis=0) - np.einsum("ni,nij->nj", np.diff(there, axis=0), turns)
    gone = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(wheels[:, 1:3], axis=0), axis=1))])
    now, begin, end = (
        np.interp(when, wheels[:, 0], gone) for when in (times, places[before, 0], places[before + 1, 0])
    )
    share = np.divide(now - begin, end - begin, out=np.zeros(len(times)), where=end > begin)
    way = np.einsum("ni,nij->nj", here - there[before], turns[before])
    filled = known[before] + way + share[:, None] * left[before]
    filled[(times < places[0, 0]) | (times > places[-1, 0])] = np.nan
    return filled


def rotation(points: np.ndarray, onto: np.ndarray) -> np.ndarray:
    """What turns `points` around their middle so that they lie as well as possible on those of `onto`."""
    left, _, right = np.linalg.svd((points - points.mean(0)).T @ (onto - onto.mean(0)))
    mirror = np.diag([1.0, np.sign(np.linalg.det(left @ right))])
    return left @ mirror @ right


def score(poses: np.ndarray, reference: np.ndarray, wheels: np.ndarray) -> WayScore:
    """The score of a way. Each row has the time in s, x and y, and of the reference and the wheels the heading, too."""
    known = poses[trusted(poses[:, 0], reference, wheels)]
    return score_at(known[:, 0], known[:, 1:3], reference)


def score_at(times: np.ndarray, points: np.ndarray, reference: np.ndarray) -> WayScore:
    """The score of the x and y at these times."""
    truth = at(times, reference)[:, :2]
    errors = np.linalg.norm(laid_over(points, truth) - truth, axis=1)
    return WayScore(float(np.sqrt(np.mean(errors**2))), float(errors.max()))


def measure(command: list[str | Path], **options) -> Cost:
    """Runs a program to its end, and fails if it does."""
    process = subprocess.Popen(command, **options)
    return finish(process)


def finish(process: subprocess.Popen) -> Cost:
    """Waits for a program to end."""
    _, status, usage = os.wait4(process.pid, 0)
    process.returncode = os.waitstatus_to_exitcode(status)
    if process.returncode:
        raise subprocess.CalledProcessError(process.returncode, process.args)
    # Linux counts in KiB.
    return Cost(usage.ru_utime + usage.ru_stime, usage.ru_maxrss * 1024 / 1e6)

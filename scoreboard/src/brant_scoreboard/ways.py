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
    middle, true_middle = points.mean(0), truth.mean(0)
    left, _, right = np.linalg.svd((points - middle).T @ (truth - true_middle))
    mirror = np.diag([1.0, np.sign(np.linalg.det(left @ right))])
    return (points - middle) @ (left @ mirror @ right) + true_middle


def score(poses: np.ndarray, reference: np.ndarray, wheels: np.ndarray) -> WayScore:
    """The score of a way. Each row has the time in s, x and y, and of the reference and the wheels the heading, too."""
    known = poses[trusted(poses[:, 0], reference, wheels)]
    truth = at(known[:, 0], reference)[:, :2]
    errors = np.linalg.norm(laid_over(known[:, 1:3], truth) - truth, axis=1)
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

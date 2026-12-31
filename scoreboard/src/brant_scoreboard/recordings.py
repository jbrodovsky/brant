"""Recordings of a 2D lidar on a robot in an office building, with the places where the robot was.

They are of the MIT Stata Center Data Set, under CC BY 3.0. Its authors found the places by laying each scan over the
floor plans of the building. The scans and the places are small files, while the odometry of the wheels is only in bags
of 7 to 50 GB that are mostly pictures. So only the odometry is read out of these.
"""

import csv
import struct
import urllib.request
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from brant_scoreboard import bags
from brant_scoreboard.flights import again_if_busy, checksum, fetch

LIST = Path(__file__).parents[2] / "recordings.csv"
ADDRESS = "https://drive.usercontent.google.com/download?id={}&export=download&confirm=t"
ODOMETRY, SCANS = "/base_odometry/odom", "/base_scan"
PAUSE_S = 0.1
"""Between two poses of the wheels. The robot hardly changes its speed in that time."""
SCAN_LATENCY_S = 0.045
"""How long after its first beam a scan is recorded, on every day on which the clocks agree."""
SAME_CLOCK_S = 0.01


@dataclass(frozen=True)
class Recording:
    """One drive, or the part of it that has places."""

    name: str
    """The day and the time at which it began, and which part of it this is."""
    bag: str
    """The ids of the files on Google Drive."""
    scans: str
    poses: str
    scans_sha256: str
    poses_sha256: str


def read_list(path: Path = LIST) -> list[Recording]:
    """The recordings in the list at `path`."""
    with path.open(newline="") as file:
        return [Recording(**row) for row in csv.DictReader(file)]


def fetch_checked(id: str, sha256: str, path: Path) -> None:
    """Downloads a file that isn't there yet, and checks it against the list."""
    if path.exists():
        return
    fetch(ADDRESS.format(id), path)
    if checksum(path) != sha256:
        path.unlink()
        raise ValueError(f"{path.name} isn't the file that the list means")


def read_range(address: str, start: int, end: int) -> tuple[bytes, int]:
    """The bytes from `start` up to `end` of a file on a server, and the size of the file."""
    request = urllib.request.Request(address, headers={"Range": f"bytes={start}-{end - 1}"})

    def download() -> tuple[bytes, int]:
        with urllib.request.urlopen(request, timeout=60) as response:
            return response.read(), int(response.headers["Content-Range"].split("/")[1])

    return again_if_busy(download)


def stamp(message: bytes) -> float:
    """The time in the header of a message."""
    return bags.time(message[4:12])


def pose_of_odometry(message: bytes) -> tuple[float, float, float, float]:
    """The time, the place and the heading in a `nav_msgs/Odometry`, to the front, the left and counterclockwise."""
    position = 12
    for _ in range(2):  # The names of its two frames.
        (size,) = struct.unpack_from("<I", message, position)
        position += 4 + size
    x, y, _, _, _, z, w = struct.unpack_from("<7d", message, position)
    return stamp(message), x, y, 2 * np.arctan2(z, w)


def clock_lag(scans: list[bags.Message]) -> float:
    """How far the clock of the lidar is behind that of the wheels, in s. On one day it was 82 s."""
    lag = float(np.median([scan.recorded_s - stamp(scan.data) for scan in scans])) - SCAN_LATENCY_S
    return lag if abs(lag) > SAME_CLOCK_S else 0.0


def fetch_odometry(recording: Recording, start_s: float, end_s: float, path: Path) -> None:
    """Writes the odometry of the wheels between two times to `path`. All times are by the clock of the lidar."""
    address = ADDRESS.format(recording.bag)
    _, size = read_range(address, 0, 1)

    def read(start: int, end: int) -> bytes:
        return read_range(address, start, end)[0]

    lag_s = clock_lag(bags.now_and_then(read, size, SCANS, 0.0, np.inf, 60.0))
    messages = bags.now_and_then(read, size, ODOMETRY, start_s + lag_s, end_s + lag_s, PAUSE_S)
    poses = np.array([pose_of_odometry(message.data) for message in messages])
    poses[:, 0] -= lag_s
    poses[:, 3] = np.unwrap(poses[:, 3])
    partial = path.with_suffix(".partial")
    np.savetxt(partial, poses, fmt=("%.6f", "%.6f", "%.6f", "%.7f"), delimiter=",")
    partial.replace(path)


def read_poses(path: Path) -> np.ndarray:
    """Time in s, x, y and heading, from the published places, whose times are in microseconds."""
    poses = np.loadtxt(path, delimiter=",")
    poses[:, 0] *= 1e-6
    return poses


def download(recordings: list[Recording], folder: Path) -> None:
    """Downloads what `folder` doesn't have yet, each recording into a folder of its own."""
    for number, recording in enumerate(recordings, 1):
        place = folder / recording.name
        print(f"recording {number} of {len(recordings)}: {recording.name}", flush=True)
        fetch_checked(recording.scans, recording.scans_sha256, place / "scans.csv")
        fetch_checked(recording.poses, recording.poses_sha256, place / "reference.csv")
        if not (place / "odometry.csv").exists():
            times = read_poses(place / "reference.csv")[:, 0]
            fetch_odometry(recording, times[0], times[-1], place / "odometry.csv")

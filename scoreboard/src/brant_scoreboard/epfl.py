"""Two flights of a fixed-wing drone whose track is known better than by the fixes that the filters get.

EPFL published them with raw GNSS data and a track that was post-processed against a base station, under CC BY 4.0. The
filters get fixes that are calculated here from the raw GPS data, and nothing of that track.
"""

import csv
import io
import subprocess
import urllib.request
import zipfile
from dataclasses import dataclass
from email.message import Message
from pathlib import Path

import numpy as np

from brant_scoreboard.flights import again_if_busy
from brant_scoreboard.positioning import fixes
from brant_scoreboard.scores import OUTAGES, Score, parse

ANTENNA_M = ("0.329", "-0.021", "-0.065")
"""How far forward, right and down of the IMU the antenna is, by the notes on the flights."""

GYRO_BIAS_WALK = "1e-5"
"""For the IMU of these flights, a NavChip, in rad/s per root second. Its stated bias stability is 12 degrees/h."""


@dataclass(frozen=True)
class Source:
    """Where a flight is, and what its notes say about its start."""

    name: str
    address: str
    record: str
    start_s: float
    """When the vehicle lies still and points north, in seconds of the GPS week."""


SOURCES = (
    Source("flight 6", "https://zenodo.org/records/4705381/files/ign6XL.zip", "4705381", 372612.0),
    Source("flight 8", "https://zenodo.org/records/4476489/files/IGN_8.zip", "4476489", 201180.0),
)


class RemoteFile(io.RawIOBase):
    """A file on a server, of which only what is read gets downloaded. The archives are mostly photographs."""

    def __init__(self, address: str) -> None:
        self.address, self.position = address, 0
        _, headers = self._get(0, 0)
        self.size = int(headers["Content-Range"].split("/")[1])

    def _get(self, first: int, last: int) -> tuple[bytes, Message]:
        request = urllib.request.Request(self.address, headers={"Range": f"bytes={first}-{last}"})

        def download() -> tuple[bytes, Message]:
            with urllib.request.urlopen(request, timeout=120) as response:
                return response.read(), response.headers

        return again_if_busy(download)

    def readable(self) -> bool:
        """It can be read."""
        return True

    def seekable(self) -> bool:
        """It can be read from anywhere."""
        return True

    def tell(self) -> int:
        """Where the next byte is read from."""
        return self.position

    def seek(self, offset: int, whence: int = io.SEEK_SET) -> int:
        """Goes to another place."""
        self.position = offset + {io.SEEK_SET: 0, io.SEEK_CUR: self.position, io.SEEK_END: self.size}[whence]
        return self.position

    def readinto(self, buffer) -> int:
        """Reads as much as fits into `buffer`."""
        if self.position >= self.size:
            return 0
        data, _ = self._get(self.position, min(self.position + len(buffer), self.size) - 1)
        buffer[: len(data)] = data
        self.position += len(data)
        return len(data)


def fetch_parts(source: Source, folder: Path) -> dict[str, Path]:
    """Downloads the IMU, the raw GNSS data, the orbits and the track from the archive."""
    parts = {}
    archive = None
    for part, fits in {
        "imu": lambda name: "/Raw/" in name and name.endswith("_0.csv"),
        "observations": lambda name: "/Rover/" in name and name.endswith(".18o"),
        "navigation": lambda name: "/Rover/" in name and name.endswith(".18n"),
        "track": lambda name: name.endswith("AntennaPos_WGS84.txt"),
    }.items():
        parts[part] = folder / part
        if parts[part].exists():
            continue
        archive = archive or zipfile.ZipFile(io.BufferedReader(RemoteFile(source.address), 1 << 20))
        name = next(name for name in archive.namelist() if fits(name))
        folder.mkdir(parents=True, exist_ok=True)
        partial = parts[part].with_suffix(".partial")
        with archive.open(name) as packed, partial.open("wb") as file:
            while block := packed.read(1 << 20):
                file.write(block)
        partial.replace(parts[part])
    return parts


def read_track(path: Path) -> np.ndarray:
    """Time, latitude, longitude and height of the points at which the receiver's ambiguities were resolved well."""
    rows = []
    for line in path.read_text(errors="replace").splitlines():
        words = line.split()
        if len(words) == 12 and words[0][0].isdigit():
            time, *angles, height = (float(word) for word in words[:8])
            quality = float(words[11])
            if quality <= 2:
                degrees = [np.dot(angles[k : k + 3], [1, 1 / 60, 1 / 3600]) for k in (0, 3)]
                rows.append([time, *degrees, height])
    return np.array(rows)


def with_whole_seconds_mended(times: np.ndarray) -> np.ndarray:
    """Now and then the whole second of some samples is wrong, while they go on every 2 ms."""
    steps = np.diff(times)
    return times[0] + np.concatenate([[0], np.cumsum(steps - np.round(steps))])


def write(path: Path, heading: str, rows: np.ndarray) -> None:
    """Writes a table."""
    with path.open("w", newline="") as file:
        file.write(heading + "\n")
        csv.writer(file, lineterminator="\n").writerows(
            [f"{number:.10g}" if abs(number) < 1 else f"{number:.10f}" for number in row] for row in rows
        )


def prepare(source: Source, folder: Path) -> None:
    """Writes the tables that strapdown's `log_from_tables` makes a log from, and the track."""
    parts = fetch_parts(source, folder / "source")
    imu = np.loadtxt(parts["imu"], delimiter=",")
    imu[:, 0] = with_whole_seconds_mended(imu[:, 0])
    resting = imu[(imu[:, 0] >= source.start_s - 5) & (imu[:, 0] < source.start_s + 2), 4:].mean(0)
    roll = np.degrees(np.arctan2(-resting[1], -resting[2]))
    pitch = np.degrees(np.arctan2(resting[0], np.hypot(resting[1], resting[2])))
    solved = np.array([list(vars(fix).values()) for fix in fixes(parts["observations"], parts["navigation"])])
    place = np.median(solved[abs(solved[:, 0] - source.start_s) < 5, 1:4], axis=0)
    write(folder / "imu.csv", "time_s,gyro_x,gyro_y,gyro_z,acc_x,acc_y,acc_z", imu[imu[:, 0] >= source.start_s])
    columns = "time_s,lat,lon,height,sigma_h,sigma_v,vn,ve,vd,sigma_vel"
    write(folder / "fixes.csv", columns, solved[solved[:, 0] > source.start_s])
    start = np.array([[source.start_s, *place, roll, pitch, 0.0]])
    write(folder / "start.csv", "time_s,lat,lon,height,roll,pitch,heading", start)
    write(folder / "track.csv", "time_s,lat,lon,height", read_track(parts["track"]))


@dataclass(frozen=True)
class TrackScore:
    """How far a filter was from the track, in m: the median with fixes, and what [`Score`] has without."""

    with_fixes: float
    without_fixes: Score


def parse_track(output: str) -> dict[str, TrackScore]:
    """The scores in what the program printed."""
    scores = {}
    for key, score in parse(output, with_log_scores=False).items():
        if score is None:
            raise ValueError(f"{key} failed:\n{output}")
        # Of the columns, the first three are with fixes and the others without.
        name = {"brant": "strapdown, all", "ekf2": "EKF2, all"}[key]
        line = next(line for line in output.splitlines() if line.strip().startswith(name))
        numbers = [float(word) for word in line.split(name, 1)[1].split()]
        scores[key] = TrackScore(numbers[1], Score(numbers[4], numbers[5]))
    return scores


def score_flights(program: Path, log_from_tables: Path, folder: Path) -> dict[str, dict[str, TrackScore]]:
    """Runs both filters over each flight, with outages, against the track."""
    results = {}
    for source in SOURCES:
        tables = folder / source.record
        log = tables / "flight.mcap"
        if not log.exists():
            print(f"preparing EPFL's {source.name}", flush=True)
            prepare(source, tables)
            subprocess.run([log_from_tables, tables, log], check=True)
        command = [program, log, "--all-sensors", *OUTAGES, "--reference", tables / "track.csv"]
        command += ["--lever-arm", *ANTENNA_M, "--gyro-bias-walk", GYRO_BIAS_WALK, "--threads", "1"]
        done = subprocess.run(command, capture_output=True, text=True, check=True)
        results[source.name] = parse_track(done.stdout)
    return results

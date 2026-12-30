"""Maps from the scans of a 2D lidar: Brant's `Mapper` and slam_toolbox on the same recordings.

slam_toolbox is under the LGPL. It runs in ROS 2 as a program of its own, which `ros/play.py` starts with the Python of
ROS 2.
"""

import json
import shlex
import subprocess
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from brant_scoreboard import recordings, ways
from brant_scoreboard.filters import BRANT
from brant_scoreboard.filters import run as run_command
from brant_scoreboard.results import FOLDER
from brant_scoreboard.ways import Cost, WayScore

RESULTS = FOLDER / "slam.json"
PLAY = Path(__file__).parents[2] / "ros/play.py"
PROGRAMS = {"brant": "Brant", "slam_toolbox": "slam_toolbox"}


@dataclass(frozen=True)
class Result:
    """How a program did on a recording."""

    live: WayScore
    """Where it had the robot at each scan, as it knew then."""
    final: WayScore
    """Where it had the places of the way at the end, after its last correction."""
    cost: Cost


@dataclass(frozen=True)
class Drive:
    """A recording, and how everybody did on it."""

    name: str
    minutes: float
    way_m: float
    trusted: float
    """Which part of the published places counts, from 0 to 1."""
    wheels: WayScore
    """The odometry of the wheels alone."""
    results: dict[str, Result]


def table(path: Path) -> np.ndarray:
    """The numbers in a file."""
    return np.loadtxt(path, delimiter=",")


def build() -> Path:
    """Builds the program that runs Brant's `Mapper`, and says where it is."""
    run_command("cargo", "build", "--release", "-p", "brant-map", "--example", "recording", folder=BRANT)
    metadata = ("cargo", "metadata", "--format-version=1", "--no-deps")
    text = subprocess.run(metadata, cwd=BRANT, capture_output=True, check=True, text=True).stdout
    return Path(json.loads(text)["target_directory"]) / "release/examples/recording"


def run_all(folder: Path, ros: str) -> None:
    """Runs both on every recording, but slam_toolbox only where it has no results yet.

    `ros` is what comes before `python3` to get that of ROS 2.
    """
    program = build()
    for recording in recordings.read_list():
        of = folder / "recordings" / recording.name
        out = folder / "slam_toolbox" / recording.name
        print(f"mapping {recording.name}", flush=True)
        run_brant(program, of, folder / "brant" / recording.name)
        if not (out / "cost.json").exists():
            run_command(*shlex.split(ros), "python3", PLAY.resolve(), of.resolve(), out.resolve())


def run_brant(program: Path, recording: Path, out: Path) -> None:
    """Runs Brant on one recording."""
    cost = ways.measure([program, recording, out])
    (out / "cost.json").write_text(json.dumps(asdict(cost)))


def score_all(folder: Path) -> list[Drive]:
    """Scores what [`run_all`] left."""
    return [score(folder, recording.name) for recording in recordings.read_list()]


def score(folder: Path, name: str) -> Drive:
    """Scores one recording."""
    reference = ways.middle_of(recordings.read_poses(folder / "recordings" / name / "reference.csv"))
    wheels = table(folder / "recordings" / name / "odometry.csv")
    results = {}
    for program in PROGRAMS:
        out = folder / program / name
        live, final = (ways.score(table(out / file), reference, wheels) for file in ("live.csv", "final.csv"))
        results[program] = Result(live, final, Cost(**json.loads((out / "cost.json").read_text())))
    return Drive(
        name,
        minutes=float(reference[-1, 0] - reference[0, 0]) / 60,
        way_m=float(np.linalg.norm(np.diff(wheels[:, 1:3], axis=0), axis=1).sum()),
        trusted=float(ways.trusted(reference[:, 0], reference, wheels).mean()),
        wheels=ways.score(wheels, reference, wheels),
        results=results,
    )


def save(drives: list[Drive], path: Path = RESULTS) -> None:
    """Writes the scores to `path`."""
    path.write_text(json.dumps([asdict(drive) for drive in drives], indent=1) + "\n")


def load(path: Path = RESULTS) -> list[Drive]:
    """What [`save`] wrote."""
    drives = json.loads(path.read_text())
    for drive in drives:
        drive["wheels"] = WayScore(**drive["wheels"])
        drive["results"] = {
            name: Result(WayScore(**of["live"]), WayScore(**of["final"]), Cost(**of["cost"]))
            for name, of in drive["results"].items()
        }
    return [Drive(**drive) for drive in drives]

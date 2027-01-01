"""Driving from room to room: Brant and Nav2 with the same simulated robot.

The example `rooms` of brant simulates the robot, and starts the program that drives it. For Nav2, that is
`ros/drive.py`, which starts Nav2 in ROS 2 as a program of its own.
"""

import csv
import json
import shlex
import subprocess
from dataclasses import asdict, dataclass
from pathlib import Path

from brant_scoreboard.courses import ROOMS, Course, course
from brant_scoreboard.filters import BRANT
from brant_scoreboard.filters import run as run_command
from brant_scoreboard.results import FOLDER
from brant_scoreboard.ways import Cost

RESULTS = FOLDER / "rooms.json"
DRIVE = Path(__file__).parents[2] / "ros/drive.py"
PROGRAMS = {"brant": "Brant", "nav2": "Nav2"}
COURSES = 10


@dataclass(frozen=True)
class Went:
    """How the drive to one goal went."""

    how: str
    """`arrived`, `gave-up`, `too-long` or `touched`."""
    seconds: float
    off_m: float
    """How far from the goal the robot truly was at the end."""
    nearest_m: float
    """The least room between the robot and anything on the way."""


@dataclass(frozen=True)
class Run:
    """How a program did on a course."""

    goals: list[Went]
    """Fewer than the course has if the robot touched something, as that ends it."""
    cost: Cost


Runs = dict[str, list[Run]]
"""For each program, one for each course."""


def build() -> Path:
    """Builds the simulator, and says where it is."""
    run_command("cargo", "build", "--release", "-p", "brant", "--features", "world", "--example", "rooms", folder=BRANT)
    metadata = ("cargo", "metadata", "--format-version=1", "--no-deps")
    text = subprocess.run(metadata, cwd=BRANT, capture_output=True, check=True, text=True).stdout
    return Path(json.loads(text)["target_directory"]) / "release/examples/rooms"


def run_all(folder: Path, ros: str, count: int = COURSES) -> Runs:
    """Has both drive each course, one after the other, as Nav2 needs the computer for itself.

    `ros` is what comes before `python3` to get that of ROS 2.
    """
    simulator = build()
    programs = {"brant": [simulator, "drive"], "nav2": [*shlex.split(ros), "python3", DRIVE.resolve()]}
    runs: Runs = {name: [] for name in PROGRAMS}
    for seed in range(1, count + 1):
        for name, program in programs.items():
            print(f"course {seed}: {PROGRAMS[name]}", flush=True)
            runs[name].append(run(simulator, course(seed), folder.resolve() / "rooms" / f"{seed}-{name}", program))
    return runs


def run(simulator: Path, course: Course, out: Path, program: list[str | Path]) -> Run:
    """Has a program drive a course."""
    out.mkdir(parents=True, exist_ok=True)
    (out / "course.txt").write_text(course.text())
    run_command(simulator, "simulate", out / "course.txt", out, *program)
    return read(out)


def read(out: Path) -> Run:
    """What the simulator and the program have written."""
    with (out / "goals.csv").open() as file:
        goals = [
            Went(row["how"], float(row["seconds"]), float(row["off_m"]), float(row["nearest_m"]))
            for row in csv.DictReader(file)
        ]
    return Run(goals, Cost(**json.loads((out / "cost.json").read_text())))


def count(runs: list[Run], how: str) -> int:
    """How many drives ended like this."""
    return sum(went.how == how for run in runs for went in run.goals)


def asked(runs: list[Run]) -> int:
    """To how many goals the robot should have driven."""
    return len(ROOMS) * len(runs)


def in_common(runs: Runs) -> dict[str, list[Went]]:
    """The drives to the goals at which every program arrived, so that hard ones don't count against who made them."""
    by_goal = zip(*([went for run in of for went in padded(run)] for of in runs.values()), strict=True)
    common = [each for each in by_goal if all(went is not None and went.how == "arrived" for went in each)]
    return {name: [each[k] for each in common] for k, name in enumerate(runs)}


def padded(run: Run) -> list[Went | None]:
    """The drives to all goals of a course, with `None` for those that it didn't get to try."""
    return [*run.goals, *[None] * (len(ROOMS) - len(run.goals))]


def save(runs: Runs, path: Path = RESULTS) -> None:
    """Writes the results to `path`."""
    path.write_text(json.dumps({name: [asdict(run) for run in of] for name, of in runs.items()}, indent=1) + "\n")


def load(path: Path = RESULTS) -> Runs:
    """What [`save`] wrote."""
    saved = json.loads(path.read_text())
    return {
        name: [Run([Went(**went) for went in run["goals"]], Cost(**run["cost"])) for run in of]
        for name, of in saved.items()
    }

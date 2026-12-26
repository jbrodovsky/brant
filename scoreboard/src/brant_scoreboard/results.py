"""The results as a file, so that the page can be written again without another run."""

import json
from dataclasses import asdict
from pathlib import Path

from brant_scoreboard.epfl import TrackScore
from brant_scoreboard.scores import Score

FOLDER = Path(__file__).parents[2] / "results"
SCORES, SURVEY = FOLDER / "scores.json", FOLDER / "survey.csv"

FlightScores = dict[str, dict[str, Score | None]]


def save(scores: dict[tuple[str, tuple[str, ...]], FlightScores], tracks: dict, path: Path = SCORES) -> None:
    """Writes the scores to `path`."""
    flights = [
        {"condition": condition, "schedule": schedule, "scores": {name: as_dicts(both) for name, both in of.items()}}
        for (condition, schedule), of in scores.items()
    ]
    path.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps({"flights": flights, "tracks": {name: as_dicts(both) for name, both in tracks.items()}}, indent=1)
    path.write_text(text + "\n")


def as_dicts(both: dict) -> dict:
    """The scores of both filters as plain data."""
    return {key: score and asdict(score) for key, score in both.items()}


def load(path: Path = SCORES) -> tuple[dict[tuple[str, tuple[str, ...]], FlightScores], dict]:
    """What [`save`] wrote."""
    data = json.loads(path.read_text())
    scores = {
        (of["condition"], tuple(of["schedule"])): {
            name: {key: score and Score(**score) for key, score in both.items()} for name, both in of["scores"].items()
        }
        for of in data["flights"]
    }
    tracks = {
        name: {key: TrackScore(of["with_fixes"], Score(**of["without_fixes"])) for key, of in both.items()}
        for name, both in data["tracks"].items()
    }
    return scores, tracks

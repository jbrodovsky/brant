"""Rooms with boxes in the way, for robots that drive from room to room."""

import tomllib
from dataclasses import dataclass
from itertools import pairwise

import numpy as np

from brant_scoreboard.filters import BRANT

OFFICE = BRANT / "crates/brant-world/plans/office.toml"
ROOMS = ((3.0, 2.5), (3.7, 8.0), (3.0, 13.5), (8.0, 3.5), (7.5, 9.5), (8.0, 12.5))
"""A place in each of the six rooms, north and east in metres."""
CORRIDOR = ((4.6, 2.0), (6.4, 15.0))
BUILDING = ((0.0, 0.0), (11.0, 16.0))
IN_CORRIDOR, ANYWHERE = 3, 3
"""How many boxes there are."""
SIDES = (0.3, 0.7)
"""How long the sides of a box are."""
CLEAR = 0.6
"""No box is nearer than this to the start or a goal."""
RADIUS, SPARE = 0.12, 0.10
"""The robot, and the room that it has on each side on some way to every goal."""
CELL = 0.05

Box = tuple[float, float, float, float]
"""South, west, north and east."""


@dataclass(frozen=True)
class Course:
    """What a robot has to do."""

    seed: int
    boxes: tuple[Box, ...]
    goals: tuple[tuple[float, float], ...]

    def text(self) -> str:
        """As the example `rooms` of brant-route reads it."""
        boxes = [f"box {' '.join(map(str, box))}" for box in self.boxes]
        goals = [f"goal {north} {east}" for north, east in self.goals]
        return "\n".join([f"seed {self.seed}", *boxes, *goals]) + "\n"


def office() -> tuple[tuple[float, float], np.ndarray]:
    """The start, and the walls as rows with both ends."""
    plan = tomllib.loads(OFFICE.read_text())
    walls = [(*start, *end) for wall in plan["walls"] for start, end in pairwise(wall)]
    return (plan["start"]["north"], plan["start"]["east"]), np.array(walls)


def sides(box: Box) -> np.ndarray:
    """The four walls of a box."""
    south, west, north, east = box
    corners = [(south, west), (south, east), (north, east), (north, west), (south, west)]
    return np.array([(*start, *end) for start, end in pairwise(corners)])


def distance(points: np.ndarray, walls: np.ndarray) -> np.ndarray:
    """How far each point is from the nearest wall."""
    start, along = walls[:, :2], walls[:, 2:] - walls[:, :2]
    from_start = points[..., None, :] - start
    part = np.clip((from_start * along).sum(-1) / np.maximum((along**2).sum(-1), 1e-12), 0, 1)
    return np.linalg.norm(from_start - part[..., None] * along, axis=-1).min(-1)


def reached(start: tuple[float, float], walls: np.ndarray, room: float) -> np.ndarray:
    """The cells of the building to which the middle of a robot can get if it stays this far from everything."""
    north, east = (np.arange(0, end + CELL / 2, CELL) for end in BUILDING[1])
    free = distance(np.stack(np.meshgrid(north, east, indexing="ij"), axis=-1), walls) > room
    known = np.zeros_like(free)
    known[cell(start)] = free[cell(start)]
    while True:
        spread = known.copy()
        spread[1:] |= known[:-1]
        spread[:-1] |= known[1:]
        spread[:, 1:] |= known[:, :-1]
        spread[:, :-1] |= known[:, 1:]
        spread &= free
        if (spread == known).all():
            return known
        known = spread


def cell(place: tuple[float, float]) -> tuple[int, int]:
    """Which cell a place is in."""
    return round(place[0] / CELL), round(place[1] / CELL)


def some_box(random: np.random.Generator, area: tuple[tuple[float, float], tuple[float, float]]) -> Box:
    """A box with its middle in an area."""
    middle, half = random.uniform(*area), random.uniform(*SIDES, 2) / 2
    return tuple(round(float(side), 2) for side in (*(middle - half), *(middle + half)))


def is_clear(box: Box, places: np.ndarray) -> bool:
    """Whether a box leaves the start and the goals alone."""
    low, high = np.array(box[:2]), np.array(box[2:])
    away = np.maximum(np.maximum(low - places, places - high), 0)
    return bool((np.linalg.norm(away, axis=1) > CLEAR).all())


def course(seed: int) -> Course:
    """The course with this number: all six rooms in some order, and boxes that leave a way to each."""
    random = np.random.default_rng(seed)
    start, walls = office()
    places = np.array([start, *ROOMS])
    while True:
        areas = [CORRIDOR] * IN_CORRIDOR + [BUILDING] * ANYWHERE
        boxes = tuple(some_box(random, area) for area in areas)
        if not all(is_clear(box, places) for box in boxes):
            continue
        known = reached(start, np.concatenate([walls, *map(sides, boxes)]), RADIUS + SPARE)
        if all(known[cell(room)] for room in ROOMS):
            break
    return Course(seed, boxes, tuple(ROOMS[k] for k in random.permutation(len(ROOMS))))

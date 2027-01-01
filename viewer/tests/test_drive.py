"""Shows the log of a drive through the office. `just viewer` drives there, so a change of the log fails here."""

import numpy as np
import pytest
import rerun as rr
from rerun.chunk import RrdReader
from strapdown_viewer.command import show
from strapdown_viewer.geometry import Plane
from test_flight import DEMO

from brant_viewer.command import DASHBOARD
from brant_viewer.drive import add_map_frame, add_scans

LOG = DEMO / "drive" / "drive.mcap"
START = np.array([5.5, 1.0])
"""Where the office has its start, north and east in metres. The 3D view has its origin there."""


@pytest.fixture(scope="module")
def shown(tmp_path_factory) -> dict[str, list]:
    """The points, the lines, the meshes and the maps of the 3D view, by their names."""
    assert LOG.is_file(), "run `just viewer`, which drives there"
    output = tmp_path_factory.mktemp("shown") / "drive.rrd"
    recording = rr.RecordingStream("test")
    recording.save(output)
    with LOG.open("rb") as file:
        show(file, recording, DASHBOARD)
    recording.disconnect()
    found: dict[str, list] = {}
    for chunk in RrdReader(output).stream().to_chunks():
        batch = chunk.to_record_batch()
        for name in ("Points3D:positions", "LineStrips3D:strips", "Mesh3D:vertex_positions", "GridMap:data"):
            if name in batch.schema.names:
                rows = [row for row in batch.column(name).to_pylist() if row]
                found.setdefault(str(chunk.entity_path).lstrip("/"), []).extend(rows)
    return found


def test_the_lidar_shows_the_walls_of_the_office(shown):
    points = np.concatenate([np.array(row) for row in shown["world/vehicle_0/scan"]])[:, :2] + START
    assert len(points) > 10_000
    # The office has 11 m to the north and 16 m to the east. The lidar and the map are a few centimetres off.
    assert np.allclose(points.min(axis=0), [0.0, 0.0], atol=0.15)
    assert np.allclose(points.max(axis=0), [11.0, 16.0], atol=0.15)
    assert "world/vehicle_0/fixes/lidar" not in shown, "the map shows what was seen before"


def test_the_walls_the_goals_and_the_map_are_in_the_office(shown):
    [walls] = [np.array(row) for row in shown["world/vehicle_0/walls"]]
    assert np.allclose(walls.min(axis=0)[:2] + START, [0.0, 0.0], atol=1e-6)
    assert np.allclose(walls.max(axis=0)[:2] + START, [11.0, 16.0], atol=1e-6)
    assert (walls[:, 2].min(), walls[:, 2].max()) == (-2.5, 0.0), "they stand on the floor, and down is positive"
    [goals] = [np.array(row) for row in shown["world/vehicle_0/mission/places"]]
    assert np.allclose(goals[:, :2] + START, [[7.5, 9.5], [3.0, 13.5]], atol=1e-6)
    maps = shown["world/vehicle_0/map"]
    assert len(maps) > 10 and "world/vehicle_0/truth/hull" in shown


def test_the_way_on_the_map_is_the_true_one(shown):
    ways = {
        name: np.concatenate([np.array(strip) for row in shown[f"world/vehicle_0/{name}_track"] for strip in row])
        for name in ("on_the_map", "truth")
    }
    for way in ways.values():
        assert np.allclose(way[-1, :2] + START, [3.0, 13.5], atol=0.15)
    assert np.allclose(ways["on_the_map"].min(axis=0), ways["truth"].min(axis=0), atol=0.05)


def test_the_way_that_it_has_in_mind_leads_to_each_goal(shown):
    ways = [np.array(strip)[:, :2] + START for row in shown["world/vehicle_0/way"] for strip in row]
    assert len(ways) > 20
    for goal in ([7.5, 9.5], [3.0, 13.5]):
        assert any(np.allclose(way[-1], goal, atol=1e-6) for way in ways), goal


class Sheet:
    """Takes the place of a vehicle in the viewer, and keeps the points that it is to show."""

    def __init__(self, plane: Plane | None = None) -> None:
        self.plane = plane or Plane.local_at(np.zeros(3))
        self.shown: set[str] = set()
        self.seen: list[np.ndarray] = []
        self.way: list[np.ndarray] = []

    def track(self, _name, _times, positions, _colour) -> None:
        self.way.append(positions)

    def points(self, _name, times, positions, _colour) -> None:
        self.seen.append(np.column_stack([times, positions]))


def scan(end: float, north: float, east: float) -> dict:
    """One without points, which put the robot there on its map."""
    return {
        "time_us": 1e6 * end,
        "started_at_us": 1e6 * (end - 0.1),
        "duration_us": 1e5,
        "north_m": north,
        "east_m": east,
        "heading_rad": 0.0,
        "first_angle_rad": 0.0,
        "angle_step_rad": 0.5,
        "ranges_m": [None],
    }


def test_the_map_has_the_origin_of_the_local_frame():
    sheet = Sheet(Plane.local_at(np.array([5.5, 1.0, 0.0])))
    add_scans(sheet, [scan(0.1, 6.0, 1.0), scan(0.2, 7.5, 3.0)])
    add_scans(sheet, [scan(0.3, 5.5, 1.0)])
    assert np.allclose(np.concatenate(sheet.way), [[0.5, 0.0, 0.0], [2.0, 2.0, 0.0], [0.0, 0.0, 0.0]])


def test_the_map_of_an_older_log_begins_where_the_robot_does():
    # Older logs of a drive were on the Earth, and said nowhere where the map was on it.
    sheet = Sheet(Plane.at(np.array([4.2e6, 7.0e5, 4.7e6])))
    add_scans(sheet, [scan(0.1, 6.0, 1.0), scan(0.2, 7.5, 3.0)])
    add_scans(sheet, [scan(0.3, 5.5, 1.0)])
    assert np.allclose(np.concatenate(sheet.way), [[0.0, 0.0, 0.0], [1.5, 2.0, 0.0], [-0.5, 0.0, 0.0]])


def test_a_recorded_map_frame_turns_both_track_and_beams():
    # A 90° clockwise turn of the floor plan's axes relative to the viewer's plane, plus an offset origin.
    sheet = Sheet(Plane.local_at(np.array([5.5, 1.0, 0.0])))
    half = np.pi / 4.0
    add_map_frame(
        sheet,
        [
            {
                "time_us": 0.0,
                "origin_ecef_m": [0.0, 0.0, 0.0],
                "axes_map_to_ecef_wxyz": [float(np.cos(half)), 0.0, 0.0, float(np.sin(half))],
            }
        ],
    )
    row = scan(0.1, 2.0, 1.0)
    row["ranges_m"] = [3.0]
    add_scans(sheet, [row])
    # Map (2, 1, 0) rotated 90° CW -> (-1, 2, 0), minus view origin (5.5, 1.0, 0.0) -> (-6.5, 1.0, 0.0).
    assert np.allclose(np.concatenate(sheet.way), [[-6.5, 1.0, 0.0]])
    # Beam 3 m along map north -> map (5, 1, 0) -> rotated (-1, 5, 0) -> view (-6.5, 4.0, 0.0).
    assert np.allclose(np.concatenate(sheet.seen)[:, 1:], [[-6.5, 4.0, 0.0]])


@pytest.mark.parametrize("length", [1, 3, 7])
def test_the_walls_do_not_depend_on_how_the_scans_are_split(length):
    # 10 scans a second. The robot drives at 0.5 m/s and turns past south, where the heading jumps by a whole turn.
    ends = np.arange(1, 36) / 10
    rows = [
        {
            "time_us": 1e6 * end,
            "started_at_us": 1e6 * (end - 0.1),
            "duration_us": 1e5,
            "north_m": 0.5 * end,
            "east_m": 0.0,
            "heading_rad": (3.0 + 0.2 * end + np.pi) % (2 * np.pi) - np.pi,
            "first_angle_rad": 0.0,
            "angle_step_rad": 0.5,
            "ranges_m": [2.0, None, 3.0, 4.0],
        }
        for end in ends
    ]
    whole, parts = Sheet(), Sheet()
    add_scans(whole, rows)
    for begin in range(0, len(rows), length):
        add_scans(parts, rows[begin : begin + length])
    points = np.concatenate(whole.seen)
    assert len(points) == 3 * 4, "three beams of the first scan in each second"
    assert np.allclose(np.concatenate(parts.seen), points, atol=1e-9)

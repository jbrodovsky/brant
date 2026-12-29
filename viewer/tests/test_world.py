"""Shows records of the world that are written by hand."""

import numpy as np
import pytest
import rerun as rr
from strapdown_viewer.geometry import Plane

from brant_viewer import world

HERE = {"origin_m": [0.0, 0.0, 0.0], "axes_wxyz": [1.0, 0.0, 0.0, 0.0]}


class Sheet:
    """Takes the place of a vehicle in the viewer, and keeps what it is to show."""

    def __init__(self) -> None:
        self.plane = Plane.local_at(np.array([1.0, 0.0, 0.0]))
        self.shown: dict[str, rr.AsComponents] = {}

    def show(self, name, _time, what) -> None:
        self.shown[name.removeprefix("world/")] = what

    def corners(self, name) -> np.ndarray:
        """The lowest and the highest coordinates of a mesh, without the sign of zero."""
        points = np.array(self.shown[name].vertex_positions.as_arrow_array().to_pylist())
        return np.array([points.min(axis=0), points.max(axis=0)]) + 0.0


def fences(**changed) -> dict:
    square = [[2.0, 0.0], [4.0, 0.0], [4.0, 2.0], [2.0, 2.0]]
    fence = {"is_keep_in": False, "corners_m": square, "bottom_m": None, "top_m": None}
    record = {"time_us": 0, "version": 1, "frame": HERE, "floor_m": None, "ceiling_m": None, "fences": [fence]}
    return record | changed


@pytest.mark.parametrize(
    ("floor", "ceiling", "heights"), [(None, None, [-50.0, 0.0]), (1.0, 6.0, [-6.0, -1.0]), (None, 6.0, [-6.0, 0.0])]
)
def test_a_fence_goes_from_the_floor_to_the_ceiling(floor, ceiling, heights):
    sheet = Sheet()
    world.add_fences(sheet, [fences(floor_m=floor, ceiling_m=ceiling)])
    low, high = sheet.corners("fences/1")
    # The origin of the view is 1 m to the north.
    assert np.allclose([low, high], [[1.0, 0.0, heights[0]], [3.0, 2.0, heights[1]]])
    assert ("fences/ceiling" in sheet.shown) == (ceiling is not None)


def test_the_frame_of_a_record_turns_it():
    sheet = Sheet()
    quarter_to_the_right = {"origin_m": [1.0, 0.0, 0.0], "axes_wxyz": [np.sqrt(0.5), 0.0, 0.0, np.sqrt(0.5)]}
    world.add_fences(sheet, [fences(frame=quarter_to_the_right)])
    low, high = sheet.corners("fences/1")
    assert np.allclose([low[:2], high[:2]], [[-2.0, 2.0], [0.0, 4.0]], atol=1e-6)


def test_a_record_of_a_newer_version_is_passed_over():
    sheet = Sheet()
    world.add_fences(sheet, [fences(version=2)])
    assert not sheet.shown


@pytest.mark.parametrize("turn", [0.0, 0.3, np.pi / 2.0, np.pi, -2.0])
def test_the_quaternion_of_a_map_is_that_of_its_axes(turn):
    ahead, aside = np.cos(turn), np.sin(turn)
    axes = np.array([[ahead, -aside, 0.0], [aside, ahead, 0.0], [0.0, 0.0, 1.0]]) @ np.array(
        [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]]
    )
    x, y, z, w = world._quaternion(axes).xyzw
    vector = np.array([x, y, z])
    turned = np.array([v + 2.0 * np.cross(vector, np.cross(vector, v) + w * v) for v in np.eye(3)]).T
    assert np.allclose(turned, axes, atol=1e-6)


def test_items_above_one_another_have_one_label():
    places = np.array([[0.0, 0.0, 10.0], [50.0, 0.0, 10.0], [0.0, 0.0, 80.0], [0.0, 0.5, 0.0]])
    labels = world._labels(["take_off", "waypoint", "return", "land"], places)
    assert labels == ["1. take off, 3. return, 4. land", "2. waypoint", "", ""]

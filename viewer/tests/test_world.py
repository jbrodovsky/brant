"""Shows records of the world that are written by hand."""

import base64
from io import BytesIO

import numpy as np
import pytest
import rerun as rr
from PIL import Image
from strapdown_viewer.geometry import Plane

from brant_viewer import shapes, world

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


def environment(**changed) -> dict:
    body = {"outline_m": [[0.5, 0.2], [-0.5, 0.2], [-0.5, -0.2], [0.5, -0.2]], "below_m": 0.1, "above_m": 0.2}
    record = {"time_us": 0, "version": 1, "frame": HERE, "surroundings": {}, "hills": [], "water_level_m": None}
    return record | {"body": body} | changed


def test_still_water_is_level():
    sheet = Sheet()
    world.add_environment(sheet, [environment(water_level_m=0.5, surroundings={"water": {"current": {}}})])
    low, high = sheet.corners("water")
    assert np.allclose([low, high], [[-501.0, -500.0, -0.5], [499.0, 500.0, -0.5]])


@pytest.mark.parametrize(
    "changed", [{}, {"water_level_m": 0.0, "surroundings": {"water": {"waves": {"height_m": 1.0}}}}]
)
def test_there_is_no_still_water_on_land_or_among_waves(changed):
    sheet = Sheet()
    world.add_environment(sheet, [environment(**changed)])
    assert "water" not in sheet.shown


def test_a_record_without_a_version_is_passed_over():
    sheet = Sheet()
    record = fences()
    del record["version"]
    world.add_fences(sheet, [record])
    assert not sheet.shown


@pytest.mark.parametrize("count", [0, 1, 2])
def test_too_few_corners_enclose_nothing(count):
    corners = np.array([[0.0, 0.0], [1.0, 0.0]]).reshape(-1, 2)[:count]
    vertices, triangles = shapes.solid(corners, 0.0, 1.0)
    shapes.mesh(vertices, triangles, world.BLOCK)
    assert len(shapes.triangulated(corners)) == 0


@pytest.mark.parametrize("rows", [[], [""]])
def test_an_empty_map_is_passed_over(rows):
    sheet = Sheet()
    record = {"time_us": 0, "version": 1, "frame": HERE, "south_west_m": [0.0, 0.0], "cell_m": 0.1, "rows": rows}
    world.add_map(sheet, [record])
    assert not sheet.shown


def terrain(**changed) -> dict:
    ground = {"south_west_m": [-10.0, -20.0], "step_m": [20.0, 10.0], "heights_m": [[0.0, 0.0], [5.0, 5.0]]}
    body = {"outline_m": [[0.1, 0.1], [-0.1, 0.1], [-0.1, -0.1]], "above_m": 0.1, "below_m": 0.1}
    record = {"time_us": 0, "version": 1, "frame": HERE, "surroundings": {}, "hills": [], "body": body}
    return record | {"terrain": ground | changed}


def test_real_ground_lies_where_the_record_says():
    sheet = Sheet()
    world.add_environment(sheet, [terrain()])
    # The origin of the view is 1 m to the north, and down is positive.
    assert np.allclose(sheet.corners("terrain"), [[-11.0, -20.0, -5.0], [9.0, -10.0, 0.0]])


def test_the_north_of_the_ground_has_the_top_of_its_picture():
    sheet, jpeg = Sheet(), BytesIO()
    Image.new("RGB", (3, 2)).save(jpeg, "JPEG")
    world.add_environment(sheet, [terrain(picture_jpeg=base64.b64encode(jpeg.getvalue()).decode())])
    ground = sheet.shown["terrain"]
    assert ground.vertex_texcoords.as_arrow_array().to_pylist() == [[0.0, 1.0], [1.0, 1.0], [0.0, 0.0], [1.0, 0.0]]
    assert len(ground.albedo_texture_buffer.as_arrow_array().to_pylist()[0]) == 3 * 2 * 3


def test_a_camera_that_looks_down_is_drawn_so():
    sheet = Sheet()
    # Its axes are right, down in the picture and ahead. It looks down with the north at its top.
    down = {"camera_to_ned_wxyz": [np.sqrt(0.5), 0.0, 0.0, np.sqrt(0.5)], "place_m": [3.0, 2.0, 10.0]}
    lens = {"size_px": [640, 480], "focal_px": 457.0, "file": "camera/000001.jpg"}
    world.add_camera(sheet, [{"time_us": 0, "version": 1, "frame": HERE} | down | lens])
    place = sheet.shown["camera"]
    # The origin of the view is 1 m to the north.
    assert place.translation.as_arrow_array().to_pylist() == [[2.0, 2.0, -10.0]]
    turn = np.array(place.quaternion.as_arrow_array().to_pylist()[0])
    assert np.allclose(turn, [0.0, 0.0, np.sqrt(0.5), np.sqrt(0.5)])
    assert sheet.shown["camera/lens"].resolution.as_arrow_array().to_pylist() == [[640.0, 480.0]]

import numpy as np
import pytest

from brant_viewer import shapes


def area(vertices: np.ndarray, triangles: np.ndarray) -> float:
    first, second, third = (vertices[triangles[:, side]] for side in range(3))
    return float(np.linalg.norm(np.cross(second - first, third - first), axis=1).sum() / 2.0)


L_SHAPE = np.array([[0, 0], [4, 0], [4, 1], [1, 1], [1, 3], [0, 3]], dtype=float)


@pytest.mark.parametrize("corners", [L_SHAPE, L_SHAPE[::-1], np.roll(L_SHAPE, 2, axis=0)])
def test_a_solid_has_the_area_of_its_sides_and_of_both_lids(corners):
    vertices, triangles = shapes.solid(corners, 1.0, 3.0)
    assert area(vertices, triangles) == pytest.approx(14.0 * 2.0 + 2.0 * 6.0)
    # No triangle of a lid is where the dent is.
    middles = vertices[triangles].mean(axis=1)
    flat = np.ptp(vertices[triangles][:, :, 2], axis=1) == 0.0
    assert not any(north > 1.0 and east > 1.0 for north, east, _ in middles[flat])


def test_a_wall_that_is_not_closed_ends_at_its_last_corner():
    vertices, triangles = shapes.upright(np.array([[0.0, 0.0], [3.0, 0.0], [3.0, 4.0]]), 0.0, 2.0, is_closed=False)
    assert area(vertices, triangles) == pytest.approx(14.0)


def test_a_surface_has_each_height_at_its_place():
    heights = np.array([[0.0, 0.0, 0.0], [0.0, 0.0, 5.0]])
    vertices, triangles = shapes.surface(np.array([10.0, 20.0]), 2.0, heights)
    assert vertices[5].tolist() == [12.0, 24.0, 5.0]
    assert len(triangles) == 4
    level, _ = shapes.surface(np.array([10.0, 20.0]), 2.0, np.zeros((2, 3)))
    assert area(level, triangles) == pytest.approx(8.0)


def test_joined_meshes_keep_their_triangles():
    one = shapes.solid(L_SHAPE, 0.0, 1.0)
    vertices, triangles = shapes.joined([one, one, one])
    assert area(vertices, triangles) == pytest.approx(3.0 * area(*one))

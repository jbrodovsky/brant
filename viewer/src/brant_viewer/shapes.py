"""Meshes for what a log has to draw, in metres north, east and up of its frame."""

from io import BytesIO
from itertools import pairwise

import numpy as np
import rerun as rr
from PIL import Image
from strapdown_viewer.geometry import Array


def upright(corners: Array, bottom: float, top: float, is_closed: bool = True) -> tuple[Array, Array]:
    """The vertices and the triangles of walls from each corner to the next, and to the first if `is_closed`."""
    around = np.vstack([corners, corners[:1]]) if is_closed else corners
    vertices = np.concatenate([np.column_stack([around, np.full(len(around), height)]) for height in (bottom, top)])
    count = len(around)
    sides = [
        [[here, there, here + count], [there, there + count, here + count]] for here, there in pairwise(range(count))
    ]
    return vertices, np.array(sides, dtype=np.intp).reshape(-1, 3)


def level(corners: Array, height: float) -> tuple[Array, Array]:
    """A level area between corners whose sides don't cross."""
    return np.column_stack([corners, np.full(len(corners), height)]), triangulated(corners)


def solid(corners: Array, bottom: float, top: float) -> tuple[Array, Array]:
    """The same with a level lid at the bottom and at the top."""
    vertices, triangles = upright(corners, bottom, top)
    lid = triangulated(corners)
    return vertices, np.concatenate([triangles, lid, lid + len(corners) + 1])


def triangulated(corners: Array) -> Array:
    """Triangles between the corners of a polygon whose sides don't cross, by cutting off one ear after another."""
    if len(corners) < 3:
        return np.empty((0, 3), dtype=np.intp)
    left = list(range(len(corners)))
    if _turn(corners, left) < 0.0:
        left.reverse()
    triangles = []
    while len(left) > 3:
        ear = next((at for at in range(len(left)) if _is_ear(corners, left, at)), 0)
        triangles.append([left[ear - 1], left[ear], left[(ear + 1) % len(left)]])
        del left[ear]
    return np.array([*triangles, left])


def surface(south_west: Array, step: float | list[float], heights: Array) -> tuple[Array, Array]:
    """The mesh of heights on a grid, row by row from the south, each from the west."""
    rows, columns = heights.shape
    step_north, step_east = np.broadcast_to(step, 2)
    north, east = np.meshgrid(np.arange(rows), np.arange(columns), indexing="ij")
    vertices = np.column_stack(
        [south_west[0] + step_north * north.ravel(), south_west[1] + step_east * east.ravel(), heights.ravel()]
    )
    corner = (np.arange(rows - 1)[:, None] * columns + np.arange(columns - 1)).ravel()
    lower = np.column_stack([corner, corner + 1, corner + columns])
    upper = np.column_stack([corner + 1, corner + columns + 1, corner + columns])
    return vertices, np.concatenate([lower, upper])


def circle(middle: Array, radius: float) -> Array:
    """Corners that stand for a circle."""
    angles = np.linspace(0.0, 2.0 * np.pi, 32, endpoint=False)
    return middle + radius * np.column_stack([np.cos(angles), np.sin(angles)])


def joined(meshes: list[tuple[Array, Array]]) -> tuple[Array, Array]:
    """Several meshes as one."""
    starts = np.cumsum([0, *(len(vertices) for vertices, _ in meshes)])
    triangles = [triangles + start for (_, triangles), start in zip(meshes, starts, strict=False)]
    return np.concatenate([vertices for vertices, _ in meshes]), np.concatenate(triangles)


def mesh(vertices: Array, triangles: Array, colour: int) -> rr.Mesh3D:
    """A mesh in one colour, whose last two digits say how much one sees through it.

    Each triangle is flat, and lit for itself.
    """
    faces = vertices[triangles]
    normals = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
    # Down is positive, and the light comes from above.
    normals[normals[:, 2] > 0.0] *= -1.0
    return rr.Mesh3D(
        vertex_positions=faces.reshape(-1, 3), vertex_normals=np.repeat(normals, 3, axis=0), albedo_factor=colour
    )


def pictured(vertices: Array, triangles: Array, places_on_it: Array, jpeg: bytes) -> rr.Mesh3D:
    """A mesh with a picture on it.

    The places on the picture go from 0 to 1, right and down from its upper left. The sun shines on it already, so
    it gets no more light here.
    """
    picture = np.asarray(Image.open(BytesIO(jpeg)).convert("RGB"))
    return rr.Mesh3D(
        vertex_positions=vertices,
        triangle_indices=triangles,
        vertex_texcoords=places_on_it,
        albedo_texture=picture,
    )


def _turn(corners: Array, order: list[int]) -> float:
    """More than zero if the corners go round to the right as seen from above."""
    north, east = corners[order].T
    return float(np.sum(north * np.roll(east, -1) - np.roll(north, -1) * east))


def _is_ear(corners: Array, left: list[int], at: int) -> bool:
    """Whether the corner can be cut off: it isn't a dent, and no other corner is in its triangle."""
    ear = [left[at - 1], left[at], left[(at + 1) % len(left)]]
    if _turn(corners, ear) <= 0.0:
        return False
    others = [corner for corner in left if corner not in ear]
    sides = [(ear[0], ear[1]), (ear[1], ear[2]), (ear[2], ear[0])]
    return not any(all(_turn(corners, [begin, end, other]) >= 0.0 for begin, end in sides) for other in others)

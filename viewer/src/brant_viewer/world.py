"""What is around a vehicle: walls, hills and water, its fences, its mission, and the map that it makes."""

import base64
from dataclasses import dataclass

import numpy as np
import rerun as rr
from strapdown_viewer import geometry
from strapdown_viewer.geometry import Array
from strapdown_viewer.scene import WORLD, Handler, Row, Vehicle

from brant_viewer import shapes
from brant_viewer.drive import HULL

VERSION = 1
"""The version of the records that this program can show."""

WALL_HEIGHT = 2.5
"""How high a wall is drawn that has no height, in metres."""
SKY = 50.0
"""How far above its bottom a fence is drawn that reaches to the sky, in metres."""
ROOM_AROUND = 50.0
"""How far beyond the origin and the fences the planes of the floor and the ceiling are drawn, in metres."""

STILL_WATER = 500.0
"""How far still water is drawn on each side of the origin, in metres."""

CAMERA = f"{WORLD}/camera"
SEEN = 5.0
"""How far from the camera its picture is drawn, in metres."""

WALL = 0x8D99A6B0
BLOCK = 0xA8B4C0FF
HILL = 0x6E8F5EFF
GROUND = 0x7C8B6AFF
WATER = 0x3F7FB0A0
BODY = 0x257DE0FF
KEEP_IN = 0x00B89430
KEEP_OUT = 0xEC464748
LIMIT = 0xF2A60028
PLANNED = 0xF47230FF

CELLS = {"?": 0x00000000, ".": 0x5B7083A0, "#": 0xF2F5F8FF}
"""The colours of what is unknown, free and taken on a map."""


@dataclass(frozen=True)
class _Frame:
    """Where the origin of a record sits in the 3D view, and how its axes are turned there."""

    origin: Array
    axes: Array

    def places(self, points: Array) -> Array:
        """Points north, east and up from the origin, in the 3D view, where down is positive."""
        return self.origin + (points * [1.0, 1.0, -1.0]) @ self.axes.T


def add_environment(vehicle: Vehicle, rows: list[Row]) -> None:
    """Show what stands around the vehicle, the hills, still water, and the room that the vehicle takes up."""
    for row in filter(_is_known, rows):
        time, frame, around = row["time_us"] / 1e6, _frame(vehicle, row), row["surroundings"]
        solids = [_block(block) for block in around.get("block", [])] + [
            _pillar(one) for one in around.get("pillar", [])
        ]
        meshes = {
            "walls": ([_wall(wall) for wall in around.get("wall", [])], WALL),
            "solids": (solids, BLOCK),
            "hills": ([_surface(hill) for hill in row["hills"]], HILL),
        }
        for name, (parts, colour) in meshes.items():
            if parts:
                _show(vehicle, name, time, frame, shapes.joined(parts), colour)
        level = row.get("water_level_m")
        # Waves are drawn around the boat, where they are.
        if level is not None and not around.get("water", {}).get("waves"):
            corners = STILL_WATER * np.array([[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]])
            _show(vehicle, "water", time, frame, shapes.level(corners, level), WATER)
        if row.get("terrain"):
            _show_terrain(vehicle, time, frame, row["terrain"])
        _show_hull(vehicle, time, row["body"])


def add_fences(vehicle: Vehicle, rows: list[Row]) -> None:
    """Show the fences as curtains that one sees through, and the lowest and the highest height as planes."""
    for row in filter(_is_known, rows):
        time, frame = row["time_us"] / 1e6, _frame(vehicle, row)
        for number, fence in enumerate(row["fences"], 1):
            corners = np.array(fence["corners_m"], dtype=np.float64)
            bottom = _or(fence["bottom_m"], _or(row["floor_m"], 0.0))
            top = _or(fence["top_m"], _or(row["ceiling_m"], bottom + SKY))
            if fence["is_keep_in"]:
                volume, colour = shapes.upright(corners, bottom, top), KEEP_IN
            else:
                volume, colour = shapes.solid(corners, bottom, top), KEEP_OUT
            _show(vehicle, f"fences/{number}", time, frame, volume, colour)
        all_corners = [corner for fence in row["fences"] for corner in fence["corners_m"]]
        square = _square_around(np.array([[0.0, 0.0], *all_corners]))
        for name in ("floor", "ceiling"):
            height = row[f"{name}_m"]
            if height is not None:
                _show(vehicle, f"fences/{name}", time, frame, shapes.level(square, height), LIMIT)


def add_mission(vehicle: Vehicle, rows: list[Row]) -> None:
    """Show the way of the mission, and what the vehicle does at each of its places."""
    for row in filter(_is_known, rows):
        time, frame, items = row["time_us"] / 1e6, _frame(vehicle, row), row["items"]
        if not items:
            continue
        places = np.array([[item["north_m"], item["east_m"], item["height_m"]] for item in items], dtype=np.float64)
        # What comes after a return leads back over the waypoints, as they were flown.
        out = [index for index, item in enumerate(items) if item["kind"] not in ("return", "land")]
        ends_away = items[-1]["kind"] == "land" and all(item["kind"] != "return" for item in items)
        way = np.concatenate([places[out], places[-1:]]) if ends_away else places[out]
        labels = _labels([item["kind"] for item in items], places)
        line = rr.LineStrips3D([frame.places(way)], colors=PLANNED, radii=rr.Radius.ui_points(1.0))
        vehicle.show(f"{WORLD}/mission/way", time, line)
        marks = rr.Points3D(frame.places(places), labels=labels, colors=PLANNED, radii=rr.Radius.ui_points(4.0))
        vehicle.show(f"{WORLD}/mission/places", time, marks)


def add_way(vehicle: Vehicle, rows: list[Row]) -> None:
    """Show the way that a robot has in mind to its next goal."""
    for row in filter(_is_known, rows):
        way = np.array(row["way_m"], dtype=np.float64).reshape(-1, 2)
        strips = [_frame(vehicle, row).places(np.column_stack([way, np.zeros(len(way))]))] if len(way) else []
        line = rr.LineStrips3D(strips, colors=PLANNED, radii=rr.Radius.ui_points(2.0))
        vehicle.show(f"{WORLD}/way", row["time_us"] / 1e6, line)


def _labels(kinds: list[str], places: np.ndarray) -> list[str]:
    """What to write at each place. Items above one another are written at the first, so that they can be read."""
    labels = [""] * len(kinds)
    for number, (kind, place) in enumerate(zip(kinds, places, strict=True), 1):
        first = int(np.argmax(np.hypot(*(places - place)[:, :2].T) < 1.0))
        labels[first] += f"{', ' if labels[first] else ''}{number}. {kind.replace('_', ' ')}"
    return labels


def add_water(vehicle: Vehicle, rows: list[Row]) -> None:
    """Show the waves around a boat."""
    for row in filter(_is_known, rows):
        _show(vehicle, "water", row["time_us"] / 1e6, _frame(vehicle, row), _surface(row), WATER)


def add_map(vehicle: Vehicle, rows: list[Row]) -> None:
    """Show the map of a robot on its floor."""
    for row in filter(_is_known, rows):
        cells, frame = row["rows"], _frame(vehicle, row)
        if not cells or not cells[0]:
            continue
        # The picture has the north at its top, and lies with its lower left corner in the south-west.
        letters = np.frombuffer("".join(reversed(cells)).encode("ascii"), dtype=np.uint8)
        colours = np.zeros((128, 4), dtype=np.uint8)
        for letter, colour in CELLS.items():
            colours[ord(letter)] = list(colour.to_bytes(4, "big"))
        corner = frame.places(np.array([[*row["south_west_m"], 0.0]]))[0]
        # Along the picture is east, and up in it is north, so its face is up.
        east_north_up = frame.axes @ np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
        shown = rr.GridMap(
            data=colours[letters].tobytes(),
            format=rr.components.ImageFormat(
                width=len(cells[0]), height=len(cells), color_model="RGBA", channel_datatype="U8"
            ),
            cell_size=row["cell_m"],
            translation=corner,
            quaternion=_quaternion(east_north_up),
        )
        vehicle.show(f"{WORLD}/map", row["time_us"] / 1e6, shown)


def add_points(vehicle: Vehicle, rows: list[Row]) -> None:
    """Show what the lidar sees now."""
    for row in filter(_is_known, rows):
        points = np.array(row["points_m"], dtype=np.float64).reshape(-1, 2)
        places = _frame(vehicle, row).places(np.column_stack([points, np.zeros(len(points))]))
        shown = rr.Points3D(places, colors=KEEP_OUT | 0xFF, radii=rr.Radius.ui_points(2.5))
        vehicle.show(f"{WORLD}/scan", row["time_us"] / 1e6, shown)


def add_camera(vehicle: Vehicle, rows: list[Row]) -> None:
    """Show from where a camera has taken its pictures, and how much it saw. The pictures are files beside the log."""
    for row in filter(_is_known, rows):
        frame, time = _frame(vehicle, row), row["time_us"] / 1e6
        turned = frame.axes @ geometry.matrices(np.array([row["camera_to_ned_wxyz"]], dtype=np.float64))[0]
        place = frame.places(np.array([row["place_m"]], dtype=np.float64))[0]
        vehicle.show(CAMERA, time, rr.Transform3D(translation=place, quaternion=_quaternion(turned)))
        lens = rr.Pinhole(
            focal_length=row["focal_px"], resolution=row["size_px"], image_plane_distance=SEEN, color=PLANNED
        )
        vehicle.show(f"{CAMERA}/lens", time, lens)


HANDLERS: dict[str, Handler] = {
    "/extra/environment": add_environment,
    "/extra/fences": add_fences,
    "/extra/mission": add_mission,
    "/extra/way": add_way,
    "/extra/water": add_water,
    "/extra/map": add_map,
    "/extra/points": add_points,
    "/extra/camera": add_camera,
}


def _is_known(row: Row) -> bool:
    """Whether this program can show the record. A log of a newer Brant still shows all else."""
    return row.get("version") == VERSION


def _frame(vehicle: Vehicle, row: Row) -> _Frame:
    origin, axes = (np.array(row["frame"][field], dtype=np.float64)[None] for field in ("origin_m", "axes_wxyz"))
    return _Frame(vehicle.plane.positions(origin)[0], vehicle.plane.attitudes(geometry.matrices(axes))[0])


def _show(vehicle: Vehicle, name: str, time: float, frame: _Frame, parts: tuple[Array, Array], colour: int) -> None:
    vertices, triangles = parts
    vehicle.show(f"{WORLD}/{name}", time, shapes.mesh(frame.places(vertices), triangles, colour))


def _show_terrain(vehicle: Vehicle, time: float, frame: _Frame, terrain: Row) -> None:
    """Real ground, with the picture that lies on it."""
    heights = np.array(terrain["heights_m"], dtype=np.float64)
    vertices, triangles = shapes.surface(np.array(terrain["south_west_m"]), terrain["step_m"], heights)
    places, picture = frame.places(vertices), terrain.get("picture_jpeg")
    if picture is None:
        ground = shapes.mesh(places, triangles, GROUND)
    else:
        # The first row of a picture is in the north.
        north, east = np.meshgrid(*(np.linspace(0.0, 1.0, count) for count in heights.shape), indexing="ij")
        ground = shapes.pictured(
            places, triangles, np.column_stack([east.ravel(), 1.0 - north.ravel()]), base64.b64decode(picture)
        )
    vehicle.show(f"{WORLD}/terrain", time, ground)


def _show_hull(vehicle: Vehicle, time: float, shape: Row) -> None:
    """The room that the vehicle takes up, where it truly is."""
    vertices, triangles = shapes.solid(np.array(shape["outline_m"]), -shape["below_m"], shape["above_m"])
    vehicle.show(HULL, time, shapes.mesh(vertices * [1.0, 1.0, -1.0], triangles, BODY))


def _wall(wall: Row) -> tuple[Array, Array]:
    bottom, top = _heights(wall)
    return shapes.upright(np.array(wall["corners_m"], dtype=np.float64), bottom, top, is_closed=False)


def _block(block: Row) -> tuple[Array, Array]:
    return shapes.solid(np.array(block["corners_m"], dtype=np.float64), *_heights(block))


def _pillar(pillar: Row) -> tuple[Array, Array]:
    middle = np.array([pillar["north_m"], pillar["east_m"]])
    return shapes.solid(shapes.circle(middle, pillar["radius_m"]), *_heights(pillar))


def _heights(part: Row) -> tuple[float, float]:
    bottom = _or(part.get("bottom_m"), 0.0)
    return bottom, _or(part.get("top_m"), bottom + WALL_HEIGHT)


def _surface(row: Row) -> tuple[Array, Array]:
    return shapes.surface(np.array(row["south_west_m"]), row["step_m"], np.array(row["heights_m"], dtype=np.float64))


def _square_around(points: Array) -> Array:
    (south, west), (north, east) = points.min(axis=0) - ROOM_AROUND, points.max(axis=0) + ROOM_AROUND
    return np.array([[south, west], [north, west], [north, east], [south, east]])


def _or(number: float | None, otherwise: float) -> float:
    return otherwise if number is None else number


def _quaternion(rotation: Array) -> rr.Quaternion:
    """The quaternion of a rotation, from its angle and its axis."""
    vector = np.array(
        [rotation[2, 1] - rotation[1, 2], rotation[0, 2] - rotation[2, 0], rotation[1, 0] - rotation[0, 1]]
    )
    twice_real = np.sqrt(max(1.0 + np.trace(rotation), 0.0))
    if twice_real > 1e-3:
        return rr.Quaternion(xyzw=[*(vector / (2.0 * twice_real)), twice_real / 2.0])
    # Half a turn, whose axis is the direction that stays: the largest column of this.
    stays = rotation + np.eye(3)
    axis = stays[:, np.argmax(np.linalg.norm(stays, axis=0))]
    return rr.Quaternion(xyzw=[*(axis / np.linalg.norm(axis)), 0.0])

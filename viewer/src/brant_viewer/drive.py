"""What the lidar of a robot saw in its rooms, and where that put it on its map."""

from dataclasses import dataclass
from weakref import WeakKeyDictionary

import numpy as np
from strapdown_viewer import geometry, style
from strapdown_viewer.scene import WORLD, Handler, Row, Vehicle, column, times_of

SCAN_SPACING = 1.0
"""The least time between two scans whose points are shown, in seconds. All of them are more than anybody can see."""

HULL = f"{WORLD}/truth/hull"
"""The name of the room that the robot takes up, which newer logs have."""


@dataclass(frozen=True)
class _MapFrame:
    """Where the floor plan sits in the 3D view, and how its axes are turned."""

    origin: geometry.Array
    axes: geometry.Array

    def points(self, on_the_map: geometry.Array) -> geometry.Array:
        """Points in the floor plan's north-east-down axes, in the 3D view."""
        return self.origin + on_the_map @ self.axes.T


@dataclass
class _Last:
    """The last scan of a robot that has been shown. The next rows go on from there."""

    second: float
    """When it was, counted in `SCAN_SPACING`."""
    ended_at_us: float
    on_the_map: geometry.Array
    heading: float
    frame: _MapFrame
    """Where the floor plan sits in the 3D view."""


_FRAME: WeakKeyDictionary[Vehicle, _MapFrame] = WeakKeyDictionary()
_LAST: WeakKeyDictionary[Vehicle, _Last] = WeakKeyDictionary()


def add_map_frame(vehicle: Vehicle, rows: list[Row]) -> None:
    """Remember where the floor plan sits on the Earth, so scans project onto the same axes as the truth."""
    row = rows[-1]
    origin_ecef = np.asarray(row["origin_ecef_m"], dtype=np.float64)[None]
    axes_wxyz = np.asarray(row["axes_map_to_ecef_wxyz"], dtype=np.float64)[None]
    origin = vehicle.plane.positions(origin_ecef)[0]
    axes = vehicle.plane.attitudes(geometry.matrices(axes_wxyz))[0]
    _FRAME[vehicle] = _MapFrame(origin, axes)


def add_scans(vehicle: Vehicle, rows: list[Row]) -> None:
    """Show the way of the robot on its map, and the points at which its lidar saw something.

    The rows of one robot may come in any number of parts, as they do while the log is written.
    """
    times = times_of(rows)
    on_the_map = np.column_stack([column(rows, "north_m"), column(rows, "east_m"), np.zeros(len(rows))])
    last = _LAST.get(vehicle)
    frame = _FRAME.get(vehicle)
    if frame is None:
        frame = _MapFrame(_origin(vehicle, on_the_map[0]), np.eye(3)) if last is None else last.frame
    place = frame.points(on_the_map)
    vehicle.track(f"{WORLD}/on_the_map_track", times, place, style.WANTED)
    if HULL in vehicle.shown:
        # A log that says what is around the robot also has its map, and all points of each scan.
        return
    seconds = np.floor(times / SCAN_SPACING)
    first_of_each = np.flatnonzero(np.diff(seconds, prepend=-1.0 if last is None else last.second))
    ended_at = column(rows, "started_at_us") + column(rows, "duration_us")
    way = _Way(ended_at, on_the_map, column(rows, "heading_rad"), last)
    points = [frame.points(way.points(rows[index])) for index in first_of_each]
    at = np.repeat(times[first_of_each], [len(some) for some in points])
    # The 3D view keeps all points under this name on the screen.
    vehicle.points(f"{WORLD}/fixes/lidar", at, np.concatenate([np.empty((0, 3)), *points]), style.NEUTRAL)
    _LAST[vehicle] = _Last(seconds[-1], ended_at[-1], on_the_map[-1], float(rows[-1]["heading_rad"]), frame)


def _origin(vehicle: Vehicle, first: geometry.Array) -> geometry.Array:
    """Where the origin of the map is in the 3D view, if the `first` scan was taken there on the map."""
    if vehicle.plane.is_local:
        # The map has the origin of the local frame.
        return vehicle.plane.positions(np.zeros((1, 3)))[0]
    # An older log on the Earth doesn't say where the origin of its map is. But the first scan is over
    # while the robot still stands at its start, which is the origin of the view.
    return -first


class _Way:
    """Where the robot was on its map, since the end of the `last` scan that was shown before these."""

    def __init__(
        self, times: geometry.Array, on_the_map: geometry.Array, heading: geometry.Array, last: _Last | None
    ) -> None:
        if last is not None:
            times = np.concatenate([[last.ended_at_us], times])
            on_the_map = np.concatenate([[last.on_the_map], on_the_map])
            heading = np.concatenate([[last.heading], heading])
        self._times = times
        self._on_the_map = on_the_map
        self._heading = np.unwrap(heading)

    def points(self, row: Row) -> geometry.Array:
        """Where the beams of a scan ended, in the floor plan's axes. The robot moves and turns while the lidar does."""
        # A beam that didn't come back has no range, which becomes a NaN.
        ranges = np.array(row["ranges_m"], dtype=np.float64)
        beams = np.arange(len(ranges))
        at = row["started_at_us"] + row["duration_us"] * beams / len(ranges)
        angles = row["first_angle_rad"] + row["angle_step_rad"] * beams + np.interp(at, self._times, self._heading)
        ways = np.column_stack([np.cos(angles), np.sin(angles), np.zeros(len(ranges))]) * ranges[:, None]
        place = np.column_stack([np.interp(at, self._times, along) for along in self._on_the_map.T])
        return (place + ways)[np.isfinite(ranges)]


HANDLERS: dict[str, Handler] = {"/extra/map_frame": add_map_frame, "/extra/scan": add_scans}

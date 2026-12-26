"""What the lidar of a robot saw in its rooms, and where that put it on its map."""

from dataclasses import dataclass
from weakref import WeakKeyDictionary

import numpy as np
from strapdown_viewer import geometry, style
from strapdown_viewer.scene import WORLD, Handler, Row, Vehicle, column, times_of

ROOMS_ORIGIN = np.array([[6378137.0, 0.0, 0.0]])
"""Where the simulated rooms are on Earth, as `brant_world::plane` says. The poses on the map are from there."""

SCAN_SPACING = 1.0
"""The least time between two scans whose points are shown, in seconds. All of them are more than anybody can see."""


@dataclass
class _Last:
    """The last scan of a robot that has been shown. The next rows go on from there."""

    second: float
    """When it was, counted in `SCAN_SPACING`."""
    ended_at_us: float
    place: geometry.Array
    heading: float


_LAST: WeakKeyDictionary[Vehicle, _Last] = WeakKeyDictionary()


def add_scans(vehicle: Vehicle, rows: list[Row]) -> None:
    """Show the way of the robot on its map, and the points at which its lidar saw something.

    The rows of one robot may come in any number of parts, as they do while the log is written.
    """
    times = times_of(rows)
    [origin] = vehicle.plane.positions(ROOMS_ORIGIN)
    place = np.column_stack([column(rows, "north_m"), column(rows, "east_m"), np.zeros(len(rows))]) + origin
    vehicle.track(f"{WORLD}/on_the_map_track", times, place, style.WANTED)
    seconds = np.floor(times / SCAN_SPACING)
    last = _LAST.get(vehicle)
    first_of_each = np.flatnonzero(np.diff(seconds, prepend=-1.0 if last is None else last.second))
    ended_at = column(rows, "started_at_us") + column(rows, "duration_us")
    way = _Way(ended_at, place, column(rows, "heading_rad"), last)
    points = [way.points(rows[index]) for index in first_of_each]
    at = np.repeat(times[first_of_each], [len(some) for some in points])
    # The 3D view keeps all points under this name on the screen.
    vehicle.points(f"{WORLD}/fixes/lidar", at, np.concatenate([np.empty((0, 3)), *points]), style.NEUTRAL)
    _LAST[vehicle] = _Last(seconds[-1], ended_at[-1], place[-1], float(rows[-1]["heading_rad"]))


class _Way:
    """Where the robot was on its map, from the end of the `last` scan that was shown before, or else of the first one."""

    def __init__(
        self, times: geometry.Array, place: geometry.Array, heading: geometry.Array, last: _Last | None
    ) -> None:
        if last is not None:
            times = np.concatenate([[last.ended_at_us], times])
            place = np.concatenate([[last.place], place])
            heading = np.concatenate([[last.heading], heading])
        self._times = times
        self._place = place
        self._heading = np.unwrap(heading)

    def points(self, row: Row) -> geometry.Array:
        """Where the beams of a scan ended. The robot moves and turns while the lidar does."""
        # A beam that didn't come back has no range, which becomes a NaN.
        ranges = np.array(row["ranges_m"], dtype=np.float64)
        beams = np.arange(len(ranges))
        at = row["started_at_us"] + row["duration_us"] * beams / len(ranges)
        angles = row["first_angle_rad"] + row["angle_step_rad"] * beams + np.interp(at, self._times, self._heading)
        ways = np.column_stack([np.cos(angles), np.sin(angles), np.zeros(len(ranges))]) * ranges[:, None]
        place = np.column_stack([np.interp(at, self._times, along) for along in self._place.T])
        return (place + ways)[np.isfinite(ranges)]


HANDLERS: dict[str, Handler] = {"/extra/scan": add_scans}

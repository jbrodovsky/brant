"""What the autopilot says, as lanes and plots, and the tab that shows it."""

from collections import defaultdict
from collections.abc import Iterable

import numpy as np
import rerun.blueprint as rrb
from strapdown_viewer import geometry, style
from strapdown_viewer.layout import Part, grid, lanes, map_view, plot
from strapdown_viewer.scene import WORLD, Handler, Row, Vehicle, column, times_of, titled

from brant_viewer import words

JUMP = 5.0
"""The path goes on elsewhere if its closest point is this much further away after one step, in metres."""

EARTH_RADIUS = 6.371e6

DOING = ["flight/mode", "flight/manoeuvre", "flight/failsafe", "flight/parts"]
"""The lanes with what the vehicle does."""

GOOD_WORDS = dict.fromkeys(
    [words.TRUSTED, words.ALL_WORK, words.NO_FAILSAFE, words.IN_USE, words.USED, "GNSS"],
    style.GOOD,
)
"""What is as it should be."""

KNOWN_WORDS = GOOD_WORDS | dict.fromkeys([words.IN_RESERVE, words.LEFT_OUT], style.NEUTRAL)
"""These have the same colour in every lane. The others are bad in some lanes, and neither good nor bad in the rest."""


def add_status(vehicle: Vehicle, rows: list[Row]) -> None:
    """Show the mode, the failsafe, the doubts and the failures."""
    armed = [row | row["commander"]["Armed"] for row in rows if "Armed" in row["commander"]]
    if not armed:
        return
    times = times_of(armed)
    lane = _lanes(vehicle, times)
    lane("mode", (words.word(row["stage"]["mode"]) for row in armed))
    lane("manoeuvre", (f"{words.word(row['stage']['manoeuvre'])} (item {row['stage']['item']})" for row in armed))
    lane("failsafe", (words.failsafe(row["failsafe"]) for row in armed), bad=True)
    lane("parts", (words.failures(row["failures"], row["refused_leg"]) for row in armed), bad=True)
    for quantity in words.DOUBTED:
        lane(f"doubts/{quantity}", (words.doubt(row["doubts"][quantity]) for row in armed), bad=True)


def add_sources(vehicle: Vehicle, rows: list[Row]) -> None:
    """Show where the position comes from, and how each source is getting on."""
    leads = [words.source(row["position_source"]) for row in rows]
    vehicle.states("flight/position_from", times_of(rows), leads, GOOD_WORDS | {words.NO_SOURCE: style.BAD})
    heard = [row for row in rows if row["gnss"] is not None]
    if heard:
        _lanes(vehicle, times_of(heard))(
            "sources/gnss_last_fix", (words.last_fix(row["gnss"]) for row in heard), bad=True
        )
    aids = defaultdict(list)
    for row in rows:
        for aid in filter(None, row["aids"]):
            aids[f"sources/source_{aid['source']}_{words.word(aid['aid'])}"].append((row["time_us"] / 1e6, aid))
    for name, said in aids.items():
        times = np.array([time for time, _ in said])
        _lanes(vehicle, times)(name, (words.aid(aid) for _, aid in said), bad=True)


def add_path(vehicle: Vehicle, rows: list[Row]) -> None:
    """Show what the path asked for: its course, speed, height and climb, and its closest point in the 3D view."""
    times = times_of(rows)
    height = column(rows, "closest_height_m")
    asked = {
        "course": np.degrees(column(rows, "course_rad")) % 360.0,
        "speed": column(rows, "speed_m_s"),
        "climb_rate": column(rows, "climb_rate_m_s"),
        "height": height,
    }
    for quantity, values in asked.items():
        vehicle.scalars(f"flight/asked/{quantity}", times, values[:, None], ["asked for"], [style.WANTED])
    vehicle.scalars("flight/cross_track", times, column(rows, "cross_track_m")[:, None], ["to the right (m)"])
    ground = np.stack([column(rows, "closest_north_m"), column(rows, "closest_east_m")], axis=1)
    [origin_height] = vehicle.plane.heights(vehicle.plane.origin[None])
    down = origin_height - height
    if not vehicle.plane.is_local:
        # A line at one height goes down from the plane as the Earth is round.
        down += np.sum(ground**2, axis=1) / (2.0 * EARTH_RADIUS)
    positions = np.column_stack([ground, down])
    vehicle.track(f"{WORLD}/path_track", times, positions, style.WANTED, longest_step=JUMP)


HANDLERS: dict[str, Handler] = {
    "/extra/status": add_status,
    "/extra/sources": add_sources,
    "/extra/path": add_path,
}


def tabs(vehicle: Vehicle) -> list[Part]:
    """The tab for the autopilot, if the log has a flight in it."""
    if not any(name.startswith("flight/") for name in vehicle.shown):
        return []
    sources = sorted(name for name in vehicle.shown if name.startswith("flight/sources/"))
    doubts = [f"flight/doubts/{quantity}" for quantity in words.DOUBTED]
    does = lanes(vehicle, "What the autopilot does", *DOING)
    trusts = lanes(vehicle, "What it can trust", *doubts, "flight/position_from", "sensors/gnss/heard", *sources)
    moves = ["truth", *(f"estimate/{estimator}" for estimator in vehicle.estimators)]

    def follows(title: str, asked: str, moved: str) -> Part | None:
        name = f"flight/asked/{asked}"
        return plot(vehicle, title, name, *(f"{move}/{moved}" for move in moves)) if name in vehicle.shown else None

    # The rotors share a plot. The four of a fixed-wing would leave too little room, and have a tab of their own.
    actuators = _actuators(vehicle)
    tracking = grid(
        follows("Height (m)", "height", "height"),
        # The speed that was asked for is one through the air for a fixed-wing.
        follows("Airspeed (m/s)", "speed", "airspeed") if _has_wings(vehicle) else None,
        follows("Speed over the ground (m/s)", "speed", "ground_speed") if not _has_wings(vehicle) else None,
        follows("Climb rate (m/s)", "climb_rate", "climb_rate"),
        follows("Course (deg)", "course", "course"),
        plot(vehicle, "Off the path, to the right (m)", "flight/cross_track"),
        plot(vehicle, titled(actuators[0].removeprefix("extra/actuators/")), *actuators)
        if len(actuators) == 1
        else None,
        columns=2,
    )
    # So much of the height for each. A flight without a mission has no mode and no doubts.
    parts = [(part, share) for part, share in ((does, 22), (trusts, 41), (tracking, 37)) if part]
    right = rrb.Vertical(*(part for part, _ in parts), row_shares=[share for _, share in parts])
    return [rrb.Horizontal(map_view([vehicle]), right, column_shares=[2, 3], name="Flight")]


def colours_of(states: Iterable[str], bad: bool) -> dict[str, int]:
    """The colours of a lane's states. With `bad`, what isn't known to be well is a fault."""
    return KNOWN_WORDS | {state: style.BAD for state in states if bad and state not in KNOWN_WORDS}


def _actuators(vehicle: Vehicle) -> list[str]:
    return sorted(name for name in vehicle.shown if name.startswith("extra/actuators/"))


def _has_wings(vehicle: Vehicle) -> bool:
    return any("elevator" in name for name in _actuators(vehicle))


def _lanes(vehicle: Vehicle, times: geometry.Array):
    def lane(name: str, states: Iterable[str], bad: bool = False) -> None:
        said = list(states)
        vehicle.states(f"flight/{name}", times, said, colours_of(said, bad))

    return lane

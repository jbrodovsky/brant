"""Reads what PX4 logged of its own position over many flights: its local frame, its filters, and how it did over time.

What it writes has no place in it: only distances, times and counts.
"""

import csv
import hashlib
import sys
import time
import urllib.error
from collections.abc import Iterator
from dataclasses import asdict, dataclass, fields
from pathlib import Path

import numpy as np
from pyulog import ULog

from brant_scoreboard.flights import LOG_ADDRESS, PAUSE_S, fetch
from brant_scoreboard.pick import RELEASES, degrees, read_index

EARTH_RADIUS, FLATTENING = 6378137.0, 1 / 298.257223563
SQUARED_ECCENTRICITY = FLATTENING * (2 - FLATTENING)
PX4_RADIUS = 6371000.0
"""PX4's map takes the Earth to be a sphere of this radius."""

LONG_S, LONGEST_S, SHORTEST_S = 3600, 14400, 600


@dataclass(frozen=True)
class Survey:
    """One flight. The distances are in m unless the name says km."""

    id: str
    vehicle: str
    px4_release: str
    flight_min: float
    flown_km: float
    farthest_km: float
    """From the origin that the local frame had at the end."""
    map_error_m: float
    """How far off the flat map is there."""
    origin_moves: int
    largest_move_m: float
    filter_switches: int
    position_resets: int
    largest_error_m: float
    """The largest distance of PX4's position from the receiver's."""
    first_quarter_m: float
    """The median of that distance in the first quarter of the flight, and in the last."""
    last_quarter_m: float


def metres(latitude: np.ndarray, longitude: np.ndarray, origin: tuple) -> tuple[np.ndarray, np.ndarray]:
    """How far north and east of `origin` places in degrees are, on the ellipsoid. Good to centimetres over 50 km."""
    middle = np.radians((latitude + origin[0]) / 2)
    root = np.sqrt(1 - SQUARED_ECCENTRICITY * np.sin(middle) ** 2)
    north = EARTH_RADIUS * (1 - SQUARED_ECCENTRICITY) / root**3 * np.radians(latitude - origin[0])
    return north, EARTH_RADIUS / root * np.cos(middle) * np.radians(longitude - origin[1])


def on_px4_map(latitude: float, longitude: float, origin: tuple) -> tuple[float, float]:
    """Where a place is on PX4's flat map: an azimuthal equidistant projection of a sphere."""
    here, there, turn = np.radians(origin[0]), np.radians(latitude), np.radians(longitude - origin[1])
    cosine = np.sin(here) * np.sin(there) + np.cos(here) * np.cos(there) * np.cos(turn)
    angle = np.arccos(np.clip(cosine, -1, 1))
    stretch = PX4_RADIUS * (angle / np.sin(angle) if angle > 1e-9 else 1.0)
    north = np.cos(here) * np.sin(there) - np.sin(here) * np.cos(there) * np.cos(turn)
    return stretch * north, stretch * np.cos(there) * np.sin(turn)


def changes(values: np.ndarray) -> np.ndarray:
    """After which samples a counter changes."""
    return np.flatnonzero(np.diff(values.astype(np.int64)) != 0)


def stamps(data: dict) -> np.ndarray:
    """When the data were measured, in s, or else when they were published."""
    sampled = data.get("timestamp_sample")
    return (sampled if sampled is not None and sampled.min() > 0 else data["timestamp"]) / 1e6


def in_the_air(landed: dict | None, start: float, end: float) -> tuple[float, float]:
    """The part of `start` to `end` between the first take-off and the last landing."""
    if landed is None:
        return start, end
    times, flying = landed["timestamp"] / 1e6, np.flatnonzero(landed["landed"] == 0)
    if len(flying) == 0:
        raise ValueError("it never flew")
    after = np.flatnonzero(landed["landed"][flying[-1] :] == 1)
    last = times[flying[-1] + after[0]] if len(after) else end
    return max(start, times[flying[0]]), min(end, last)


def survey(path: Path, vehicle: str, release: str) -> Survey:
    """What the log at `path` says."""
    names = ["vehicle_local_position", "vehicle_global_position", "vehicle_gps_position"]
    log = ULog(str(path), [*names, "estimator_selector_status", "vehicle_land_detected"])
    first = {topic.name: topic.data for topic in reversed(log.data_list) if topic.multi_id == 0}
    gnss = first["vehicle_gps_position"]
    fixed = gnss["fix_type"] >= 3
    times = stamps(gnss)[fixed]
    latitude, longitude = (degrees(gnss, name)[fixed].astype(float) for name in ("latitude", "longitude"))
    start, end = in_the_air(first.get("vehicle_land_detected"), times[0], times[-1])
    during = (times >= start) & (times <= end)
    times, latitude, longitude = times[during], latitude[during], longitude[during]
    local = cut(first["vehicle_local_position"], start, end)
    moved = changes(local["ref_timestamp"])
    moved = moved[local["ref_timestamp"][moved] > 0]
    origins = [local["ref_lat"], local["ref_lon"]]
    moves = np.hypot(*metres(*(o[moved + 1] for o in origins), tuple(o[moved] for o in origins)))
    origin = (float(origins[0][-1]), float(origins[1][-1]))
    north, east = metres(latitude, longitude, origin)
    farthest = int(np.hypot(north, east).argmax())
    on_map = on_px4_map(latitude[farthest], longitude[farthest], origin)
    errors = distances(cut(first["vehicle_global_position"], start, end), times, latitude, longitude)
    quarters = [float(np.median(part)) for part in np.array_split(errors, 4)]
    selector = first.get("estimator_selector_status")
    switches = 0 if selector is None else len(changes(cut(selector, start, end)["primary_instance"]))
    steps = np.hypot(np.diff(north), np.diff(east))
    return Survey(
        path.stem,
        vehicle,
        release,
        round(float(end - start) / 60, 1),
        round(float(steps[(steps > 0.3) & (steps < 200)].sum() / 1e3), 1),
        round(float(np.hypot(north, east)[farthest] / 1e3), 2),
        round(float(np.hypot(on_map[0] - north[farthest], on_map[1] - east[farthest])), 2),
        len(moved),
        round(float(np.nanmax(moves)), 2) if len(moved) else 0.0,
        switches,
        len(changes(local["xy_reset_counter"])),
        round(float(errors.max()), 1),
        round(quarters[0], 2),
        round(quarters[-1], 2),
    )


def cut(data: dict, start: float, end: float) -> dict:
    """The samples from `start` to `end`."""
    during = (data["timestamp"] / 1e6 >= start) & (data["timestamp"] / 1e6 <= end)
    return {name: values[during] for name, values in data.items()}


def distances(solution: dict, times: np.ndarray, latitude: np.ndarray, longitude: np.ndarray) -> np.ndarray:
    """How far PX4's position was from the receiver's at each fix."""
    solved = stamps(solution)
    covered = (times > solved[0]) & (times < solved[-1])
    here = [np.interp(times[covered], solved, solution[name].astype(float)) for name in ("lat", "lon")]
    return np.hypot(*metres(*here, (latitude[covered], longitude[covered])))


def candidates(index: list[dict], count: int) -> Iterator[dict]:
    """As many long flights as short ones, `count` each, in the order of a hash of the id. One for each vehicle."""
    fitting = [log for log in index if RELEASES.match(log.get("ver_sw_release") or "")]
    fitting = [log for log in fitting if log.get("sys_hw") and "SITL" not in log["sys_hw"].upper()]
    fitting.sort(key=lambda log: hashlib.sha256(log["log_id"].encode()).hexdigest())
    vehicles, kinds = set(), []
    for shortest, longest in ((LONG_S, LONGEST_S), (SHORTEST_S, LONG_S)):
        kind = []
        for log in fitting:
            fits = shortest <= (log.get("duration_s") or 0) < longest and log.get("vehicle_uuid") not in vehicles
            if fits and len(kind) < count:
                vehicles.add(log.get("vehicle_uuid"))
                kind.append(log)
        kinds.append(kind)
    for pair in zip(*kinds, strict=False):
        yield from pair


def survey_all(folder: Path, table: Path, count: int) -> None:
    """Surveys flights and writes them to `table`. Each log is deleted again before the next is downloaded."""
    with table.open("w", newline="") as file:
        rows = csv.DictWriter(file, [field.name for field in fields(Survey)], lineterminator="\n")
        rows.writeheader()
        for log in candidates(read_index(), count):
            path = folder / f"{log['log_id']}.ulg"
            time.sleep(PAUSE_S)
            try:
                fetch(LOG_ADDRESS.format(id=log["log_id"]), path)
                rows.writerow(asdict(survey(path, log["mav_type"], log["ver_sw_release"].split()[0])))
                file.flush()
            except urllib.error.HTTPError as error:
                print(log["log_id"], f"can't be downloaded: {error.code}", file=sys.stderr)
            except Exception as error:  # pyulog raises whatever a broken file leads to.
                print(log["log_id"], f"has no use: {type(error).__name__} {error}", file=sys.stderr)
            finally:
                path.unlink(missing_ok=True)


def read(table: Path) -> list[Survey]:
    """The flights in `table`."""
    kinds = {field.name: field.type for field in fields(Survey)}
    with table.open(newline="") as file:
        return [Survey(**{name: kinds[name](text) for name, text in row.items()}) for row in csv.DictReader(file)]

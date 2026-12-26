"""Picks flights for the next comparison, by what is in a log and never by how a filter does on it."""

import csv
import gzip
import hashlib
import json
import re
import sys
import time
import urllib.error
import urllib.request
from collections.abc import Iterator
from pathlib import Path

import numpy as np
from pyulog import ULog

from brant_scoreboard import ground
from brant_scoreboard.flights import LOG_ADDRESS, PAUSE_S, Flight, checksum, fetch, read_list

INDEX_ADDRESS = "https://review.px4.io/dbinfo"
WANTED = {
    "plane": (6, ["Fixed Wing"]),
    "VTOL": (
        5,
        [
            "VTOL Standard",
            "Tiltrotor VTOL",
            "Quad-rotor VTOL (Tailsitter)",
            "Two-rotor VTOL (Tailsitter)",
            "VTOL Tailsitter",
        ],
    ),
    "quadrotor": (6, ["Quadrotor"]),
    "other multirotor": (
        5,
        ["Hexarotor", "Octorotor", "Coaxial helicopter", "Tricopter", "Decarotor", "Dodecarotor"],
    ),
    "helicopter": (1, ["Normal helicopter with tail rotor"]),
    "rover": (2, ["Ground Rover"]),
    "boat": (1, ["Surface Vessel, Boat, Ship"]),
}
"""How many flights of each kind of vehicle, and what PX4's index calls the kind."""

RELEASES = re.compile(r"v1\.1[4-9]")
SHORTEST_S, LONGEST_S = 300, 5400
SLOWEST_IMU_HZ = 100
SLOWEST_GNSS_HZ = 1.8
SIMULATED_IMU = 0x14
"""The type in the device id of a sensor that PX4 simulates."""

LONGEST_STEP_S = 0.05
"""A longer time between two samples of the IMU is a hole."""


def read_index() -> list[dict]:
    """PX4's index of the public logs."""
    request = urllib.request.Request(INDEX_ADDRESS, headers={"Accept-Encoding": "gzip"})
    with urllib.request.urlopen(request, timeout=600) as response:
        data = response.read()
    return json.loads(gzip.decompress(data) if data[:2] == b"\x1f\x8b" else data)


def candidates(index: list[dict], known: set[str], names: list[str]) -> Iterator[dict]:
    """The logs of one kind of vehicle in the order of a hash of the id, which nobody can steer; one for a vehicle."""
    vehicles = {log.get("vehicle_uuid") for log in index if log["log_id"] in known}
    fitting = [log for log in index if log.get("mav_type") in names and log["log_id"] not in known and is_real(log)]
    for log in sorted(fitting, key=lambda log: hashlib.sha256(log["log_id"].encode()).hexdigest()):
        if log.get("vehicle_uuid") not in vehicles:
            vehicles.add(log.get("vehicle_uuid"))
            yield log


def is_real(log: dict) -> bool:
    """Whether the index says that `log` is of a real flight of a fitting length, with a recent PX4."""
    hardware = log.get("sys_hw") or ""
    return (
        bool(hardware)
        and "SITL" not in hardware.upper()
        and RELEASES.match(log.get("ver_sw_release") or "") is not None
        and SHORTEST_S <= (log.get("duration_s") or 0) <= LONGEST_S
    )


def imu_holes(imu_times_s: np.ndarray, start_s: float, end_s: float) -> int:
    """How many holes the IMU data have from `start_s` to `end_s`."""
    steps = np.diff(imu_times_s)
    during = (imu_times_s[1:] > start_s) & (imu_times_s[:-1] < end_s)
    return int((steps[during] > LONGEST_STEP_S).sum())


def time_in_flight(log: ULog, imu_times_s: np.ndarray) -> tuple[float, float]:
    """The first take-off and the last landing, or the ends of the log where it doesn't tell."""
    start, end = float(imu_times_s[0]), float(imu_times_s[-1])
    for topic in log.data_list:
        if topic.name == "vehicle_land_detected" and topic.multi_id == 0:
            landed, times = topic.data["landed"], topic.data["timestamp"] / 1e6
            flying = np.flatnonzero(landed == 0)
            if len(flying):
                start = max(start, float(times[flying[0]]))
                after = np.flatnonzero(landed[flying[-1] :] == 1)
                end = min(end, float(times[flying[-1] + after[0]])) if len(after) else end
    return start, end


def count_holes(path: Path) -> int:
    """How many holes the IMU data of the log at `path` have in flight."""
    log = ULog(str(path), ["sensor_combined", "vehicle_land_detected"])
    imu = next(topic.data for topic in log.data_list if topic.name == "sensor_combined")
    times = imu["timestamp"] / 1e6
    return imu_holes(times, *time_in_flight(log, times))


def degrees(gnss: dict, name: str) -> np.ndarray:
    """The `latitude` or `longitude` of fixes. Older releases have it in 1e-7 degrees under a shorter name."""
    new, old = f"{name}_deg", name[:3]
    return gnss[new] if new in gnss else gnss[old] * 1e-7


def reason_against(path: Path) -> str | None:
    """Why the log at `path` can't be scored, or `None` if it can."""
    names = ["sensor_combined", "vehicle_gps_position", "sensor_gps", "sensor_selection", "vehicle_imu"]
    topics: dict[str, list[dict]] = {}
    for topic in ULog(str(path), names).data_list:
        topics.setdefault(topic.name, []).append(topic.data)
    fixes = topics.get("vehicle_gps_position") or topics.get("sensor_gps")
    if "sensor_combined" not in topics or not fixes:
        return "no IMU or no GNSS"
    devices = {
        int(device) >> 16 & 0xFF
        for name in ("sensor_selection", "vehicle_imu")
        for data in topics.get(name, [])
        for device in np.unique(data["accel_device_id"])
    }
    if SIMULATED_IMU in devices:
        return "simulated sensors"
    imu_times = topics["sensor_combined"][0]["timestamp"] / 1e6
    return reason_against_sensors(imu_times, fixes[0]) or ("holes in the IMU data" if count_holes(path) else None)


def reason_against_sensors(imu_times_s: np.ndarray, gnss: dict) -> str | None:
    """Why this IMU and these fixes don't do, or `None` if they do."""
    times = gnss["timestamp"] / 1e6
    has_position = gnss["fix_type"] >= 3
    if has_position.sum() < 100 or times[has_position][-1] - times[has_position][0] < 240:
        return "less than 4 minutes of fixes"
    if 1 / np.median(np.diff(imu_times_s)) < SLOWEST_IMU_HZ or 1 / np.median(np.diff(times)) < SLOWEST_GNSS_HZ:
        return "the IMU or GNSS is too slow"
    latitude, longitude = (degrees(gnss, name)[has_position] for name in ("latitude", "longitude"))
    north = (latitude - latitude[0]) * 111e3
    east = (longitude - longitude[0]) * 111e3 * np.cos(np.radians(latitude[0]))
    speed = np.hypot(gnss["vel_n_m_s"], gnss["vel_e_m_s"])
    if np.hypot(north, east).max() < 100 or (np.diff(times) * (speed[1:] > 3)).sum() < 60:
        return "it hardly moves"
    return None


def pick(folder: Path) -> list[Flight]:
    """Downloads candidates to `folder` until there are enough of each kind. Those that don't fit are deleted again."""
    known = {flight.id for flight in read_list()} | {drive.name for drive in ground.read()}
    index = read_index()
    picked = []
    for kind, (wanted, names) in WANTED.items():
        found = 0
        for log in candidates(index, known, names):
            if found == wanted:
                break
            path = folder / f"{log['log_id']}.ulg"
            reason = why_not(log["log_id"], path)
            print(kind, log["log_id"], reason or "picked", sep="\t", file=sys.stderr, flush=True)
            if reason:
                path.unlink(missing_ok=True)
                continue
            found += 1
            release = log["ver_sw_release"].split()[0]
            picked.append(Flight("score", log["log_id"], checksum(path), log["mav_type"], release, 0))
    return picked


def why_not(log_id: str, path: Path) -> str | None:
    """Downloads a log to `path`, and says why it doesn't fit, if so."""
    time.sleep(PAUSE_S)
    try:
        fetch(LOG_ADDRESS.format(id=log_id), path)
        return reason_against(path)
    except urllib.error.HTTPError as error:
        return f"it can't be downloaded: {error.code}"
    except Exception as error:  # pyulog raises whatever a broken file leads to.
        return f"it can't be read: {type(error).__name__}"


def print_list(flights: list[Flight]) -> None:
    """Prints rows for `flights.csv`."""
    rows = csv.writer(sys.stdout, lineterminator="\n")
    rows.writerows([f.use, f.id, f.sha256, f.vehicle, f.px4_release, f.imu_holes] for f in flights)

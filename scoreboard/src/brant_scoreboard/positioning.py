"""Finds where a receiver was from its raw GPS data, each epoch by itself, as an ordinary receiver does.

It uses the C/A code and the Doppler of L1, with the broadcast orbits and models of the ionosphere (Klobuchar) and the
troposphere. The equations are those of the GPS interface specification, IS-GPS-200. The files are RINEX 2.11.
"""

from collections.abc import Iterator
from dataclasses import dataclass
from datetime import date
from pathlib import Path

import numpy as np

LIGHT = 299792458.0
GRAVITATION = 3.986005e14
EARTH_RATE = 7.2921151467e-5
L1_HZ = 1575.42e6
RELATIVITY = -4.442807633e-10

EARTH_RADIUS = 6378137.0
FLATTENING = 1 / 298.257223563
SQUARED_ECCENTRICITY = FLATTENING * (2 - FLATTENING)

ORBIT_NAMES = [
    "clock_offset",
    "clock_drift",
    "clock_ageing",
    "issue",
    "radius_sine",
    "motion_difference",
    "mean_anomaly",
    "latitude_cosine",
    "eccentricity",
    "latitude_sine",
    "root_axis",
    "time_of_orbit",
    "inclination_cosine",
    "node",
    "inclination_sine",
    "inclination",
    "radius_cosine",
    "perigee",
    "node_rate",
    "inclination_rate",
    "codes",
    "week",
    "flag",
    "accuracy",
    "health",
    "group_delay",
    "clock_issue",
    "sent",
    "fit",
]

LOWEST_ELEVATION = np.radians(10)
LARGEST_RANGE_ERROR, LARGEST_SPEED_ERROR = 8.0, 0.5
"""A satellite that doesn't fit the others by this much, in m and m/s, is left out."""

FEWEST_SATELLITES = 6
RANGE_SIGMA, SPEED_SIGMA = 1.0, 0.05
"""How good the measurements of a satellite overhead are taken to be, in m and m/s."""


@dataclass
class Fix:
    """A position and velocity from one epoch, with standard deviations, in degrees, m and m/s."""

    time: float
    latitude: float
    longitude: float
    height: float
    horizontal_sigma: float
    vertical_sigma: float
    north: float
    east: float
    down: float
    speed_sigma: float


def read_orbits(path: Path) -> tuple[dict[int, list[dict]], list[np.ndarray]]:
    """The orbits by satellite, and the two rows of numbers for the ionosphere."""
    lines = path.read_text().splitlines()
    end = next(number for number, line in enumerate(lines) if "END OF HEADER" in line)
    lines = [line.replace("D", "E") for line in lines]  # Fortran writes 1D-3 for 1e-3.
    ionosphere = [
        np.array([float(line[2 + 12 * k : 14 + 12 * k]) for k in range(4)])
        for line in lines[:end]
        if "ION ALPHA" in line or "ION BETA" in line
    ]
    orbits: dict[int, list[dict]] = {}
    body = lines[end + 1 :]
    for start in range(0, len(body) - 7, 8):
        first, *others = body[start : start + 8]
        numbers = [float(first[22 + 19 * k : 41 + 19 * k]) for k in range(3)]
        for line in others:
            numbers += [float(line[3 + 19 * k : 22 + 19 * k].strip() or 0) for k in range(4)]
        orbit = dict(zip(ORBIT_NAMES, numbers, strict=False))
        hours, minutes, seconds = int(first[12:14]), int(first[15:17]), float(first[17:22])
        day = np.floor(orbit["time_of_orbit"] / 86400) * 86400
        orbit["time_of_clock"] = day + hours * 3600 + minutes * 60 + seconds
        if orbit["health"] == 0:
            orbits.setdefault(int(first[:2]), []).append(orbit)
    return orbits, ionosphere


def position_and_clock(orbit: dict, time: float) -> tuple[np.ndarray, float]:
    """Where a satellite is at `time`, in m, and by how many seconds its clock is ahead."""
    axis, eccentricity = orbit["root_axis"] ** 2, orbit["eccentricity"]
    since = time - orbit["time_of_orbit"]
    mean = orbit["mean_anomaly"] + (np.sqrt(GRAVITATION / axis**3) + orbit["motion_difference"]) * since
    eccentric = mean
    for _ in range(12):
        eccentric = mean + eccentricity * np.sin(eccentric)
    true = np.arctan2(np.sqrt(1 - eccentricity**2) * np.sin(eccentric), np.cos(eccentric) - eccentricity)
    angle = true + orbit["perigee"]
    sine, cosine = np.sin(2 * angle), np.cos(2 * angle)
    latitude = angle + orbit["latitude_sine"] * sine + orbit["latitude_cosine"] * cosine
    radius = axis * (1 - eccentricity * np.cos(eccentric))
    radius += orbit["radius_sine"] * sine + orbit["radius_cosine"] * cosine
    inclination = orbit["inclination"] + orbit["inclination_rate"] * since
    inclination += orbit["inclination_sine"] * sine + orbit["inclination_cosine"] * cosine
    node = orbit["node"] + (orbit["node_rate"] - EARTH_RATE) * since - EARTH_RATE * orbit["time_of_orbit"]
    x, y = radius * np.cos(latitude), radius * np.sin(latitude)
    position = np.array(
        [
            x * np.cos(node) - y * np.cos(inclination) * np.sin(node),
            x * np.sin(node) + y * np.cos(inclination) * np.cos(node),
            y * np.sin(inclination),
        ]
    )
    age = time - orbit["time_of_clock"]
    clock = orbit["clock_offset"] + orbit["clock_drift"] * age + orbit["clock_ageing"] * age**2
    clock += RELATIVITY * eccentricity * orbit["root_axis"] * np.sin(eccentric) - orbit["group_delay"]
    return position, clock


def geodetic(position: np.ndarray) -> tuple[float, float, float]:
    """Latitude and longitude in rad, and height in m."""
    longitude = np.arctan2(position[1], position[0])
    from_axis = np.hypot(position[0], position[1])
    latitude, height = np.arctan2(position[2], from_axis * (1 - SQUARED_ECCENTRICITY)), 0.0
    for _ in range(6):
        normal = EARTH_RADIUS / np.sqrt(1 - SQUARED_ECCENTRICITY * np.sin(latitude) ** 2)
        height = from_axis / np.cos(latitude) - normal
        ratio = 1 - SQUARED_ECCENTRICITY * normal / (normal + height)
        latitude = np.arctan2(position[2], from_axis * ratio)
    return latitude, longitude, height


def to_east_north_up(latitude: float, longitude: float) -> np.ndarray:
    """The rotation from Earth-fixed axes to those at a place."""
    sin_lat, cos_lat, sin_lon, cos_lon = np.sin(latitude), np.cos(latitude), np.sin(longitude), np.cos(longitude)
    return np.array(
        [
            [-sin_lon, cos_lon, 0],
            [-sin_lat * cos_lon, -sin_lat * sin_lon, cos_lat],
            [cos_lat * cos_lon, cos_lat * sin_lon, sin_lat],
        ]
    )


def ionosphere_delay(rows: list[np.ndarray], place: tuple, elevation: float, azimuth: float, time: float) -> float:
    """Klobuchar's delay of the code on L1, in m."""
    half_circles = elevation / np.pi
    away = 0.0137 / (half_circles + 0.11) - 0.022
    latitude = np.clip(place[0] / np.pi + away * np.cos(azimuth), -0.416, 0.416)
    longitude = place[1] / np.pi + away * np.sin(azimuth) / np.cos(latitude * np.pi)
    magnetic = latitude + 0.064 * np.cos((longitude - 1.617) * np.pi)
    local_time = (43200 * longitude + time) % 86400
    powers = magnetic ** np.arange(4)
    amplitude, period = max(0.0, rows[0] @ powers), max(72000.0, rows[1] @ powers)
    phase = 2 * np.pi * (local_time - 50400) / period
    day = amplitude * (1 - phase**2 / 2 + phase**4 / 24) if abs(phase) < 1.57 else 0.0
    return LIGHT * (1 + 16 * (0.53 - half_circles) ** 3) * (5e-9 + day)


def troposphere_delay(height: float, elevation: float) -> float:
    """The delay in a standard atmosphere, in m."""
    return 2.31 * np.exp(-height / 8000) * 1.05 / np.sin(np.sqrt(elevation**2 + np.radians(1.5) ** 2))


def read_epochs(path: Path) -> Iterator[tuple[float, dict[int, tuple[float, float]]]]:
    """The time in the GPS week of each epoch, with the code in m and the Doppler in Hz by satellite."""
    with path.open() as file:
        kinds: list[str] = []
        for line in file:
            if "TYPES OF OBS" in line:
                kinds = line[6:60].split()
            if "END OF HEADER" in line:
                break
        code, doppler = kinds.index("C1"), kinds.index("D1")
        rows = (len(kinds) + 4) // 5
        for line in file:
            count = int(line[29:32])
            if int(line[28]) > 1:
                for _ in range(count):
                    next(file)
                continue
            satellites = line[32:68]
            for _ in range((count - 1) // 12):
                satellites += next(file)[32:68]
            observed = {}
            for number in range(count):
                text = "".join(next(file).rstrip("\n").ljust(80)[:80] for _ in range(rows))
                values = [text[16 * kind : 16 * kind + 14].strip() for kind in (code, doppler)]
                if satellites[3 * number] in "G " and all(values):
                    observed[int(satellites[3 * number + 1 : 3 * number + 3])] = (float(values[0]), float(values[1]))
            yield seconds_of_week(line), observed


def seconds_of_week(line: str) -> float:
    """The time at the head of an epoch."""
    year, month, day, hour, minute = (int(line[start : start + 3]) for start in (0, 3, 6, 9, 12))
    weekday = (date(2000 + year, month, day) - date(1980, 1, 6)).days % 7
    return weekday * 86400 + hour * 3600 + minute * 60 + float(line[15:26])


@dataclass
class Solution:
    """A position and velocity along Earth-fixed axes, and how well each satellite fits."""

    position: np.ndarray
    velocity: np.ndarray
    cofactors: np.ndarray
    range_errors: np.ndarray
    speed_errors: np.ndarray
    satellites: list[int]


def solve(
    time: float, observed: dict, orbits: dict, ionosphere: list, near: np.ndarray, left_out: set[int]
) -> Solution | None:
    """Least squares from the satellites that aren't left out, beginning at a position `near` by."""
    seen = []
    for satellite, (code, doppler) in observed.items():
        if satellite in left_out or satellite not in orbits:
            continue
        orbit = min(orbits[satellite], key=lambda orbit: abs(orbit["time_of_orbit"] - time))
        sent = time - code / LIGHT
        sent -= position_and_clock(orbit, sent)[1]
        (before, clock_before), (after, clock_after) = (position_and_clock(orbit, sent + half) for half in (-0.5, 0.5))
        position, clock = position_and_clock(orbit, sent)
        seen.append((satellite, code, doppler, position, clock, after - before, clock_after - clock_before))
    position, clock = near.copy(), 0.0
    for step in range(7):
        rows, ranges, weights, speeds, used = [], [], [], [], []
        place = geodetic(position) if np.linalg.norm(position) > 1e6 else (0.0, 0.0, 0.0)
        axes = to_east_north_up(place[0], place[1])
        for satellite, code, doppler, at, ahead, moving, drifting in seen:
            turn = EARTH_RATE * np.linalg.norm(at - position) / LIGHT
            turned = np.array([[np.cos(turn), np.sin(turn), 0], [-np.sin(turn), np.cos(turn), 0], [0, 0, 1]])
            line = turned @ at - position
            distance = np.linalg.norm(line)
            direction = line / distance
            east, north, up = axes @ direction
            elevation, weight, delay = np.arcsin(up), 1.0, 0.0
            if step > 2:  # From here on the position is good enough for the elevation to mean something.
                if elevation < LOWEST_ELEVATION:
                    continue
                delay = ionosphere_delay(ionosphere, place, elevation, np.arctan2(east, north), time)
                delay += troposphere_delay(place[2], elevation)
                weight = np.sin(max(elevation, 0.1))
            rows.append([*-direction, 1.0])
            ranges.append(code + LIGHT * ahead - distance - delay - clock)
            speeds.append(-doppler * LIGHT / L1_HZ + LIGHT * drifting - direction @ (turned @ moving))
            weights.append(weight)
            used.append(satellite)
        if len(used) < 5:
            return None
        matrix, weight = np.array(rows), np.array(weights)
        weighted = (matrix * weight[:, None] ** 2).T
        cofactors = np.linalg.inv(weighted @ matrix)
        change = cofactors @ (weighted @ np.array(ranges))
        position, clock = position + change[:3], clock + change[3]
    velocity = cofactors @ (weighted @ np.array(speeds))
    range_errors = (np.array(ranges) - matrix @ change) * weight
    speed_errors = (np.array(speeds) - matrix @ velocity) * weight
    return Solution(position, velocity[:3], cofactors[:3, :3], range_errors, speed_errors, used)


def solve_without_outliers(
    time: float, observed: dict, orbits: dict, ionosphere: list, near: np.ndarray
) -> Solution | None:
    """As [`solve`], but leaves out one after the other the satellites that don't fit."""
    left_out: set[int] = set()
    while True:
        solution = solve(time, observed, orbits, ionosphere, near, left_out)
        if solution is None or len(solution.satellites) < FEWEST_SATELLITES:
            return solution
        for errors, largest in (
            (solution.range_errors, LARGEST_RANGE_ERROR),
            (solution.speed_errors, LARGEST_SPEED_ERROR),
        ):
            worst = int(np.argmax(np.abs(errors)))
            if abs(errors[worst]) > largest:
                left_out.add(solution.satellites[worst])
                break
        else:
            return solution


def fixes(observations: Path, navigation: Path) -> Iterator[Fix]:
    """Five fixes a second, as the receiver of an autopilot gives them."""
    orbits, ionosphere = read_orbits(navigation)
    near = np.zeros(3)
    for time, observed in read_epochs(observations):
        if abs(time * 5 - round(time * 5)) > 1e-3:
            continue
        solution = solve_without_outliers(time, observed, orbits, ionosphere, near)
        if solution is None:
            continue
        near = solution.position
        latitude, longitude, height = geodetic(solution.position)
        axes = to_east_north_up(latitude, longitude)
        east, north, up = axes @ solution.velocity
        variances = np.diag(axes @ solution.cofactors @ axes.T)
        yield Fix(
            time,
            np.degrees(latitude),
            np.degrees(longitude),
            height,
            RANGE_SIGMA * np.sqrt(variances[:2].mean()),
            RANGE_SIGMA * np.sqrt(variances[2]),
            north,
            east,
            -up,
            SPEED_SIGMA * np.sqrt(variances.mean()),
        )

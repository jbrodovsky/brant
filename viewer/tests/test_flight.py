"""Shows the logs of the two demo flights. `just viewer` flies them, so a change of what `brant` logs fails here."""

from pathlib import Path

import numpy as np
import pytest
import rerun as rr
from rerun.chunk import RrdReader
from strapdown_viewer import run
from strapdown_viewer.command import show
from strapdown_viewer.geometry import Plane

from brant_viewer.command import DASHBOARD
from brant_viewer.flight import add_path

DEMO = Path(__file__).parents[2] / "target/demo"


class Shown:
    """The plots and the lanes that a file for the viewer has."""

    def __init__(self, path: Path) -> None:
        self._rows: dict[str, list] = {}
        for chunk in RrdReader(path).stream().to_chunks():
            batch = chunk.to_record_batch()
            for name in ("Scalars:scalars", "StateChange:state"):
                if name in batch.schema.names and "time" in batch.schema.names:
                    times = batch.column("time").cast("int64").to_numpy() / 1e9
                    rows = zip(times, batch.column(name).to_pylist(), strict=True)
                    self._rows.setdefault(str(chunk.entity_path).lstrip("/"), []).extend(rows)

    def lane(self, name: str) -> list[tuple[float, str]]:
        rows = sorted(self._rows[f"vehicle_0/{name}"], key=lambda row: row[0])
        return [(float(time), values[0]) for time, values in rows]

    def plot(self, name: str) -> tuple[np.ndarray, np.ndarray]:
        rows = sorted(self._rows[f"vehicle_0/{name}"], key=lambda row: row[0])
        return np.array([time for time, _ in rows]), np.array([values for _, values in rows])

    def between(self, name: str, times: np.ndarray) -> np.ndarray:
        own_times, values = self.plot(name)
        return np.interp(times, own_times, values[:, 0])


def show_flight(vehicle: str, output: Path) -> Shown:
    log = DEMO / vehicle / "flight.mcap"
    assert log.is_file(), "run `just viewer`, which flies the demos"
    recording = rr.RecordingStream("test")
    recording.save(output)
    with log.open("rb") as file:
        show(file, recording, DASHBOARD)
    recording.disconnect()
    return Shown(output)


@pytest.fixture(scope="module", params=["multirotor", "fixed-wing"])
def flight(request, tmp_path_factory) -> Shown:
    return show_flight(request.param, tmp_path_factory.mktemp("shown") / "flight.rrd")


def test_the_modes_of_the_mission_are_a_lane(flight):
    assert [mode for _, mode in flight.lane("flight/mode")] == ["take off", "mission", "return", "land"]


def test_the_outage_is_seen(flight):
    [(lost, _)] = [change for change in flight.lane("sensors/gnss/heard") if change[1] == "silent"]
    leads = flight.lane("flight/position_from")
    assert [lead for _, lead in leads] == ["no good one", "GNSS", "no good one", "GNSS"]
    # The autopilot notices after 3 s, and has its position back with the first fix after the 30 s.
    assert 0.0 <= leads[2][0] - lost < 4.0
    assert 25.0 < leads[3][0] - lost < 31.0
    doubts = [doubt for _, doubt in flight.lane("flight/doubts/position")]
    assert "not measured" in doubts
    assert doubts[-1] == "trusted"


def test_the_parts_work_in_the_air(flight):
    # On the ground, the airspeed sensor of the fixed-wing has nothing to measure.
    parts = flight.lane("flight/parts")
    [in_the_air] = [time for time, state in parts if state == "all work"][:1]
    landing = flight.lane("flight/mode")[-1][0]
    assert not [state for time, state in parts if in_the_air < time < landing]


def test_the_vehicle_flies_what_was_asked_for(flight):
    times, asked = flight.plot("flight/asked/height")
    off = np.abs(asked[:, 0] - flight.between("truth/height", times))
    # The climb is asked for by its rate, so the height is that of the path only for most of the time.
    assert np.median(off) < 3.0


@pytest.mark.parametrize(("vehicle", "speed"), [("multirotor", "ground_speed"), ("fixed-wing", "airspeed")])
def test_the_speed_is_compared_with_the_one_that_was_asked_for(vehicle, speed, tmp_path):
    shown = show_flight(vehicle, tmp_path / "flight.rrd")
    times, asked = shown.plot("flight/asked/speed")
    assert np.median(np.abs(asked[:, 0] - shown.between(f"truth/{speed}", times))) < 1.0


class Sheet:
    """Takes the place of a vehicle in the viewer, and keeps the path that it is to show."""

    def __init__(self, plane: Plane) -> None:
        self.plane = plane
        self.path = np.empty((0, 3))

    def scalars(self, *_) -> None:
        """The plots aren't looked at here."""

    def track(self, _name, _times, positions, _colour, longest_step) -> None:
        self.path = positions


def test_a_path_in_a_local_frame_is_flat():
    sheet = Sheet(Plane.local_at(np.array([5.0, 1.0, -2.0])))
    asked = dict.fromkeys(["course_rad", "speed_m_s", "climb_rate_m_s", "cross_track_m"], 0.0)
    far = {"closest_north_m": 3000.0, "closest_east_m": 4000.0, "closest_height_m": 12.0}
    add_path(sheet, [{"time_us": 0.0} | asked | far])
    # 5 km from the origin, the Earth would be 2 m lower.
    assert np.allclose(sheet.path, [[3000.0, 4000.0, -10.0]])


def test_a_file_that_is_no_log_is_an_error(tmp_path, capsys):
    text = tmp_path / "text.mcap"
    text.write_text("no log")
    assert run(DASHBOARD, "brant-view", [str(text), "--save", str(tmp_path / "a.rrd")]) == 1
    assert "isn't a log" in capsys.readouterr().err

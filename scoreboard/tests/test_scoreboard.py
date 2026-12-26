import io
import math
from urllib.error import HTTPError

import numpy as np
import pytest

from brant_scoreboard import epfl, filters, flights, ground, page, pick, positioning, results, scores, survey
from brant_scoreboard.scores import EVERY_FIX, OUTAGES, Score

FORECASTS = """a.mcap
  strapdown         5191     9.0       9.0       9.0       9.0       9.0       9.0       9.0
  strapdown, all    5191     0.150     0.229     0.474     0.012     2.081     0.111     0.308
  EKF2, all         5191     0.166     0.261     0.533     0.016     2.083     0.129     0.313
"""
ONE_FAILED = "\n".join([*FORECASTS.splitlines()[:3], "  EKF2, all    failed: it gave up"])


def program(folder, printed, complaint="", code=0):
    """A stand-in for the program with the filters."""
    path = folder / "program"
    path.write_text(f"#!/bin/sh\ncat <<'END'\n{printed}\nEND\necho '{complaint}' >&2\nexit {code}\n")
    path.chmod(0o755)
    return path


def test_the_list_has_every_flight_once_and_no_place():
    listed = flights.read_list()
    assert len({flight.short_id for flight in listed}) == len(listed)
    assert {flight.use for flight in listed} == {"tune", "score"}
    assert flights.LIST.read_text().splitlines()[0] == "use,id,sha256,vehicle,px4_release,imu_holes"


def test_scores_are_read_from_what_the_program_prints():
    both = scores.parse(FORECASTS, with_log_scores=True)
    assert both == {"brant": Score(0.150, 0.229, 2.081, 0.308), "ekf2": Score(0.166, 0.261, 2.083, 0.313)}
    assert scores.parse(ONE_FAILED, with_log_scores=True)["ekf2"] is None


def test_one_filter_that_fails_leaves_the_other_its_score(tmp_path):
    both = scores.score(program(tmp_path, ONE_FAILED, code=1), tmp_path, "all sensors", EVERY_FIX)
    assert both == {"brant": Score(0.150, 0.229, 2.081, 0.308), "ekf2": None}


@pytest.mark.parametrize(
    ("printed", "complaint", "code"),
    [
        ("", "error: unexpected argument", 2),
        (FORECASTS, "killed", 101),
        ("a.mcap", "thread panicked", 101),
        ("  strapdown, all  failed: not MCAP\n  EKF2, all  failed: not MCAP", "", 1),
        ("  strapdown, all  1 2\n  EKF2, all  1 2", "", 0),
    ],
)
def test_a_run_that_compared_nothing_is_no_tie(tmp_path, printed, complaint, code):
    with pytest.raises(RuntimeError) as failure:
        scores.score(program(tmp_path, printed, complaint, code), tmp_path, "all sensors", EVERY_FIX)
    assert complaint in str(failure.value)
    assert printed in str(failure.value)


def test_a_filter_that_fails_loses_and_a_small_difference_is_a_tie():
    assert scores.better(1.0, 1.03) == "brant"
    assert scores.better(1.0, 1.01) == "tie"
    assert scores.better(None, 100.0) == "ekf2"
    assert scores.better(None, None) == "tie"
    assert scores.better(-1.0, -1.01, is_log_score=True) == "tie"
    of = [{"brant": Score(1.0, 1.0), "ekf2": Score(2.0, 2.0)}, {"brant": Score(3.0, 3.0), "ekf2": None}]
    assert scores.tally(of, "rms") == scores.Tally(2, 0, 0, 0.5)


def test_a_track_score_has_the_columns_with_and_without_fixes():
    line = "  {}  9223   1.44   1.73   4317   8.21   25.92   59.07   74.35\n"
    scored = epfl.parse_track(line.format("strapdown, all") + line.format("EKF2, all"))
    assert scored["brant"] == epfl.TrackScore(1.44, Score(8.21, 25.92))


def test_results_come_back_as_they_were(tmp_path):
    scored = {("all sensors", EVERY_FIX): {"a": {"brant": Score(1.0, 2.0, 3.0, 4.0), "ekf2": None}}}
    tracks = {"flight 6": {"brant": epfl.TrackScore(1.0, Score(2.0, 3.0))}}
    results.save(scored, tracks, tmp_path / "scores.json")
    assert results.load(tmp_path / "scores.json") == (scored, tracks)


def test_the_page_is_what_the_results_say(tmp_path):
    listed = [flight for flight in flights.read_list() if flight.use == "score"]
    scored, tracks = results.load()
    assert set(scored["all sensors", OUTAGES]) == {flight.short_id for flight in listed}
    copy = tmp_path / "page.md"
    copy.write_text(page.PAGE.read_text())
    page.write(scored, tracks, survey.read(results.SURVEY), listed, ground.read(), copy)
    assert copy.read_text() == page.PAGE.read_text()


def test_drives_are_counted_against_each_other_filter():
    scored = {"brant": Score(2.0, 3.0), "ekf2": Score(1.0, 4.0), "ardupilot": Score(2.01, 1.0)}
    drives = [ground.Drive("1", "rover", is_simulated=True, scores=scored)]
    assert ground.against(drives, "ekf2", "median") == scores.Tally(0, 1, 0, 2.0)
    assert ground.against(drives, "ekf2", "rms") == scores.Tally(1, 0, 0, 0.75)
    assert ground.against(drives, "ardupilot", "median").ties == 1


def test_every_drive_has_every_filter_and_a_kind_with_a_row():
    drives = ground.read()
    assert {drive.kind for drive in drives} == {"rover", "boat"}
    assert all(set(drive.scores) == {"brant", *ground.OTHERS} for drive in drives)


def test_the_index_is_picked_from_by_kind_vehicle_and_hash():
    def log(number, **more):
        return {
            "log_id": f"log-{number}",
            "mav_type": "Quadrotor",
            "sys_hw": "PX4_FMU_V6X",
            "ver_sw_release": "v1.16.0 255",
            "duration_s": 600,
            "vehicle_uuid": f"vehicle-{number}",
            **more,
        }

    unfit = [
        log(1, sys_hw="PX4_SITL"),
        log(2, ver_sw_release="v1.13.0"),
        log(3, duration_s=60),
        log(4, mav_type="Bird"),
    ]
    index = [*unfit, log(5), log(6, vehicle_uuid="vehicle-5"), log(7), log(8, vehicle_uuid="vehicle-7")]
    picked = [log["log_id"] for log in pick.candidates(index, {"log-8"}, ["Quadrotor"])]
    assert len(picked) == 1 and picked[0] in {"log-5", "log-6"}
    assert picked == [log["log_id"] for log in pick.candidates(index[::-1], {"log-8"}, ["Quadrotor"])]


def test_only_holes_in_flight_count():
    times = np.array([0.0, 0.01, 0.2, 0.21, 0.4, 0.41])
    assert pick.imu_holes(times, 0.0, 1.0) == 2
    assert pick.imu_holes(times, 0.205, 1.0) == 1


def test_the_flat_map_is_off_by_what_the_earth_is_flattened():
    origin = (40.0, 10.0)
    place = (40.09, 10.0)
    north, east = survey.metres(np.array(place[0]), np.array(place[1]), origin)
    # 0.09 degrees along the meridian at 40 degrees north, where a degree is 111,035 m.
    assert north == pytest.approx(0.09 * 111_035.5, abs=2.0) and east == 0.0
    on_map = survey.on_px4_map(*place, origin)
    assert on_map[0] == pytest.approx(math.radians(0.09) * 6_371_000, abs=1e-3)


def test_a_place_comes_back_from_earth_fixed_axes():
    latitude, longitude, height = math.radians(46.5), math.radians(6.5), 500.0
    normal = 6378137.0 / math.sqrt(1 - positioning.SQUARED_ECCENTRICITY * math.sin(latitude) ** 2)
    across = (normal + height) * math.cos(latitude)
    up = (normal * (1 - positioning.SQUARED_ECCENTRICITY) + height) * math.sin(latitude)
    position = np.array([across * math.cos(longitude), across * math.sin(longitude), up])
    assert positioning.geodetic(position) == pytest.approx((latitude, longitude, height), abs=1e-6)


def test_a_receiver_is_found_from_the_ranges_to_its_satellites(monkeypatch):
    receiver = np.array([4_373_000.0, 498_000.0, 4_605_000.0])
    up = receiver / np.linalg.norm(receiver)
    east = np.array([-up[1], up[0], 0.0]) / np.hypot(up[0], up[1])
    north = np.cross(up, east)
    directions = [(0, 0), (60, 0), (50, 90), (55, 200), (40, 300), (65, 140), (30, 45), (70, 250), (62, 320), (45, 160)]
    satellites = {}
    for number, (zenith, azimuth) in enumerate(directions, 1):
        z, a = math.radians(zenith), math.radians(azimuth)
        direction = math.cos(z) * up + math.sin(z) * (math.sin(a) * east + math.cos(a) * north)
        satellites[number] = receiver + 2.2e7 * direction
    monkeypatch.setattr(positioning, "position_and_clock", lambda orbit, time: (satellites[orbit["number"]], 0.0))
    monkeypatch.setattr(positioning, "ionosphere_delay", lambda *_: 0.0)
    monkeypatch.setattr(positioning, "troposphere_delay", lambda *_: 0.0)
    monkeypatch.setattr(positioning, "EARTH_RATE", 0.0)
    orbits = {number: [{"number": number, "time_of_orbit": 0.0}] for number in satellites}
    clock_error = 1000.0
    observed = {number: (np.linalg.norm(at - receiver) + clock_error, 0.0) for number, at in satellites.items()}
    observed[4] = (observed[4][0] + 100.0, 0.0)  # A reflection, which has to be found out.
    solution = positioning.solve_without_outliers(0.0, observed, orbits, [], np.zeros(3))
    assert solution.position == pytest.approx(receiver, abs=1e-3)
    assert 4 not in solution.satellites and np.linalg.norm(solution.velocity) < 1e-9


def test_wrong_whole_seconds_are_mended():
    times = np.array([5.000, 5.002, 6.004, 6.006, 5.008])
    assert epfl.with_whole_seconds_mended(times) == pytest.approx([5.000, 5.002, 5.004, 5.006, 5.008])


def test_a_remote_file_reads_only_what_is_asked_for(monkeypatch):
    data = bytes(range(100))

    def get(_, first, last):
        return data[first : last + 1], {"Content-Range": f"bytes {first}-{last}/100"}

    monkeypatch.setattr(epfl.RemoteFile, "_get", get)
    file = epfl.RemoteFile("https://example.org/archive.zip")
    file.seek(-10, io.SEEK_END)
    assert file.read(5) == data[90:95] and file.tell() == 95
    assert file.read() == data[95:]


def test_ekf2_is_corrected_in_one_place(tmp_path, monkeypatch):
    monkeypatch.setattr(filters, "EKF2_SHA256", "0")

    def fetch(_, path):
        path.write_bytes(b"something else")

    monkeypatch.setattr(filters, "fetch", fetch)
    with pytest.raises(ValueError, match="isn't the file"):
        filters.fetch_ekf2(tmp_path)


def test_a_download_is_tried_again_if_the_server_is_busy_but_not_if_the_file_is_not_there(monkeypatch):
    pauses = []
    monkeypatch.setattr(flights.time, "sleep", pauses.append)
    answers = [HTTPError("", 504, "busy", {}, None), TimeoutError("slow"), "the file"]

    def download():
        answer = answers.pop(0)
        if isinstance(answer, Exception):
            raise answer
        return answer

    assert flights.again_if_busy(download) == "the file"
    assert pauses == [10.0, 30.0]
    answers.append(HTTPError("", 404, "not there", {}, None))
    with pytest.raises(HTTPError):
        flights.again_if_busy(download)
    assert len(pauses) == 2

"""Runs the program for real: it flies for some seconds, and its results come back as data frames."""

import math
import os
import sys
import tomllib
from importlib.metadata import distribution
from pathlib import Path

import polars as pl
import pytest

import brant
from brant.program import table

EXAMPLES = Path(__file__).parents[2] / "examples"


@pytest.fixture(scope="module")
def flight(tmp_path_factory) -> brant.Flight:
    return brant.fly(EXAMPLES / "multirotor.toml", tmp_path_factory.mktemp("flight"), seed=1)


@pytest.fixture(scope="module")
def log_file(flight) -> Path:
    return flight.folder / "flight.mcap"


def test_a_flight_says_how_it_went(flight):
    assert flight.summary["bad_end"] is None
    assert 100 < flight.summary["duration_s"] < 200
    assert 0 < flight.summary["position_error_rms_m"] < 3
    assert flight.legs.columns[0] == "end_s"
    assert flight.legs.height == 4
    assert flight.legs["distance_rms_m"].max() < 3
    assert set(flight.measurements["name"]) == {"barometer", "magnetometer", "GNSS position", "GNSS velocity"}


def test_the_names_of_the_columns_end_in_their_units(flight):
    log = flight.log()
    assert "velocity" in log
    assert "velocity.north" in log
    assert "veloc" not in log
    assert log["height"].columns == ["time_s", "height_m"]
    assert log["velocity.north"].columns == ["time_s", "velocity_north_m_per_s"]
    velocity = log["velocity"]
    assert velocity.columns == ["time_s", "north_m_per_s", "east_m_per_s", "down_m_per_s"]
    assert velocity["time_s"].is_sorted()
    assert velocity.null_count().sum_horizontal().item() == 0
    assert log["velocity.north"]["velocity_north_m_per_s"].to_list() == velocity["north_m_per_s"].to_list()
    assert {"latitude_deg", "velocity_north_m_per_s", "is_3d"} <= set(log["gnss.0"].columns)
    assert log["magnetic_strength"].columns == ["time_s", "magnetic_strength_0_gauss"]
    with pytest.raises(KeyError, match="the log has no airspeed"):
        log["airspeed"]


def test_a_config_can_be_a_dictionary(flight, tmp_path):
    config = tomllib.loads((EXAMPLES / "multirotor.toml").read_text())
    same = brant.fly(config, tmp_path, seed=1)
    assert same.results == flight.results


def test_many_flights_are_the_same_as_one_by_one(flight):
    flights = brant.fly_many(EXAMPLES / "multirotor.toml", [2, 1], at_once=2)
    assert flights["seed"].to_list() == [2, 1]
    assert flights["position_error_rms_m"][1] == flight.summary["position_error_rms_m"]
    assert flights["position_error_rms_m"][0] != flights["position_error_rms_m"][1]


def test_a_boat_sails_its_mission(tmp_path, monkeypatch):
    # The config names its mission from the root of the repository.
    monkeypatch.chdir(EXAMPLES.parent)
    trip = brant.sail(EXAMPLES / "sail.toml", tmp_path / "sail", seed=2)
    assert trip.summary["bad_end"] is None
    assert trip.legs["part"][-1] == "is moored"
    assert "velocity.north" in trip.log().names


def test_a_diagnosis_is_a_table_and_a_text(log_file):
    diagnosis = brant.diagnose(log_file)
    assert diagnosis.findings.columns == ["rule", "severity", "title", "evidence", "causes", "actions"]
    assert diagnosis.report["autopilot"] == "Brant"
    assert "Brant" in str(diagnosis)


def test_a_log_from_a_room_says_that_it_is_nowhere_on_the_earth(log_file, tmp_path):
    brant.run("drive", "--to", "5.5,3", "--output", tmp_path)
    drive = tmp_path / "drive.mcap"
    assert [brant.diagnose(log).report["is_local"] for log in (drive, log_file)] == [True, False]
    # The robot starts 5.5 m north of the origin and drives on the floor.
    assert set(brant.read(drive)["height"]["height_m"]) == {0.0}
    with pytest.raises(brant.BrantError, match="nowhere on the Earth"):
        brant.outage(drive)


def test_the_drift_grows_without_gnss(log_file):
    outages = brant.outage(log_file, length_s=20)
    assert outages.drift.columns == ["time_s", "median_m", "nine_in_ten_m", "largest_m", "stated_m"]
    assert outages.drift["time_s"].to_list() == [float(second) for second in range(1, 21)]
    assert outages.drift["median_m"][19] > outages.drift["median_m"][0]
    assert outages.count > 1
    assert 0 < outages.reference_m < 2


def test_filters_are_compared_on_one_log(log_file, tmp_path):
    withhold = {"kind": "outages", "on_s": 40.0, "off_s": 10.0}
    replay = brant.replay(log_file, tmp_path / "replay", [{"kind": "ekf"}, {"kind": "ukf"}], withhold=withhold)
    assert replay.filters["name"].to_list() == ["ekf", "ukf"]
    assert replay.filters["error_at_fixes_rms_m"].dtype == pl.Float64
    assert all(math.isfinite(number) for number in replay.filters["position_nis_per_degree_of_freedom"])
    assert (replay.folder / "replay.mcap").is_file()


def test_errors_are_those_of_the_program(tmp_path):
    with pytest.raises(brant.BrantError, match=r"nowhere\.ulg"):
        brant.read(tmp_path / "nowhere.ulg")
    with pytest.raises(brant.BrantError, match="unknown field"):
        brant.fly({"nonsense": {"a": 1}}, tmp_path)


def test_a_program_of_ones_own_can_be_named(monkeypatch):
    monkeypatch.setenv("BRANT", "/somewhere/brant")
    assert brant.find_program() == Path("/somewhere/brant")


def program(folder: Path, results: str) -> Path:
    """A stand-in for `brant` that writes these `results` where ``--json`` says, and fails."""
    script = folder / "brant.py"
    lines = [
        f"#!{sys.executable}",
        "import sys",
        "path = sys.argv[sys.argv.index('--json') + 1]",
        f"open(path, 'w').write({results!r})",
        "sys.exit('error: the disk is full')",
    ]
    script.write_text("\n".join(lines))
    script.chmod(0o755)
    return script


@pytest.mark.skipif(os.name == "nt", reason="Windows doesn't start a script by its first line")
def test_half_a_file_of_results_does_not_hide_the_error(monkeypatch, tmp_path):
    monkeypatch.setenv("BRANT", str(program(tmp_path, '{"format": 1, "bad_')))
    with pytest.raises(brant.BrantError, match="the disk is full"):
        brant.fly({}, tmp_path)


@pytest.mark.skipif(os.name == "nt", reason="Windows doesn't start a script by its first line")
@pytest.mark.parametrize("results", ['{"format": 2}', '{"bad_end": null}', "[]"])
def test_results_of_another_format_are_an_error(monkeypatch, tmp_path, results):
    monkeypatch.setenv("BRANT", str(program(tmp_path, results)))
    with pytest.raises(brant.BrantError, match="this package reads format 1"):
        brant.fly({}, tmp_path)


def test_a_column_without_any_number_is_still_one_of_numbers():
    frame = table([{"name": "ekf", "rms_m": None, "bad_end": None}])
    assert frame.schema == {"name": pl.String, "rms_m": pl.Float64, "bad_end": pl.String}


def test_the_package_has_the_licenses_of_the_crates_in_the_program():
    files = distribution("brant").files
    [notices] = [file for file in files if file.name == "THIRD-PARTY-LICENSES.txt"]
    text = notices.read_text(encoding="utf-8")
    assert "Apache License" in text
    assert "strapdown" in text

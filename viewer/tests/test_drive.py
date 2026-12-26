"""Shows the log of a drive through the office. `just viewer` drives there, so a change of the log fails here."""

import numpy as np
import pytest
import rerun as rr
from rerun.chunk import RrdReader
from strapdown_viewer.command import show
from test_flight import DEMO

from brant_viewer.command import DASHBOARD

LOG = DEMO / "drive" / "drive.mcap"
START = np.array([5.5, 1.0])
"""Where the office has its start, north and east in metres. The 3D view has its origin there."""


@pytest.fixture(scope="module")
def shown(tmp_path_factory) -> dict[str, list]:
    """The points and the lines of the 3D view, by their names."""
    assert LOG.is_file(), "run `just viewer`, which drives there"
    output = tmp_path_factory.mktemp("shown") / "drive.rrd"
    recording = rr.RecordingStream("test")
    recording.save(output)
    with LOG.open("rb") as file:
        show(file, recording, DASHBOARD)
    recording.disconnect()
    found: dict[str, list] = {}
    for chunk in RrdReader(output).stream().to_chunks():
        batch = chunk.to_record_batch()
        for name in ("Points3D:positions", "LineStrips3D:strips"):
            if name in batch.schema.names:
                rows = [row for row in batch.column(name).to_pylist() if row]
                found.setdefault(str(chunk.entity_path).lstrip("/"), []).extend(rows)
    return found


def test_the_lidar_shows_the_walls_of_the_office(shown):
    points = np.concatenate([np.array(row) for row in shown["world/vehicle_0/fixes/lidar"]])[:, :2] + START
    assert len(points) > 10_000
    # The office has 11 m to the north and 16 m to the east. The lidar and the map are a few centimetres off.
    assert np.allclose(points.min(axis=0), [0.0, 0.0], atol=0.1)
    assert np.allclose(points.max(axis=0), [11.0, 16.0], atol=0.1)


def test_the_way_on_the_map_is_the_true_one(shown):
    ways = {
        name: np.concatenate([np.array(strip) for row in shown[f"world/vehicle_0/{name}_track"] for strip in row])
        for name in ("on_the_map", "truth")
    }
    for way in ways.values():
        assert np.allclose(way[-1, :2] + START, [3.0, 13.5], atol=0.15)
    assert np.allclose(ways["on_the_map"].min(axis=0), ways["truth"].min(axis=0), atol=0.05)

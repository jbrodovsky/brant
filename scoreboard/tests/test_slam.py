import struct

import numpy as np
import pytest

from brant_scoreboard import bags, recordings, slam, slam_figure, slam_page, ways


def record(data, **fields):
    """A record of a bag."""
    header = b"".join(
        struct.pack("<I", len(name) + 1 + len(value)) + name.encode() + b"=" + value for name, value in fields.items()
    )
    return struct.pack("<I", len(header)) + header + struct.pack("<I", len(data)) + data


def number(of):
    return struct.pack("<I", of)


def bag(times, compression=b"none"):
    """A bag with a chunk for each time, which has a picture and then two messages."""
    chunks, infos = [], []
    position = 4096
    for time in times:
        stamp = struct.pack("<II", time, 0)
        messages = [
            record(b"picture" * 500, conn=number(0), op=b"\x02", time=stamp),
            record(f"first at {time}".encode(), conn=number(1), op=b"\x02", time=stamp),
            record(b"second", conn=number(1), op=b"\x02", time=stamp),
        ]
        inside = b"".join(messages)
        offsets = [0, len(messages[0]), len(messages[0]) + len(messages[1])]
        chunk = record(inside, compression=compression, op=b"\x05", size=number(len(inside)))
        for connection, of in ((0, offsets[:1]), (1, offsets[1:])):
            entries = b"".join(stamp + number(offset) for offset in of)
            chunk += record(entries, conn=number(connection), count=number(len(of)), op=b"\x04", ver=number(1))
        counts = struct.pack("<4I", 0, 1, 1, 2)
        fields = {"chunk_pos": struct.pack("<Q", position), "start_time": stamp, "end_time": stamp}
        infos.append(record(counts, op=b"\x06", **fields))
        chunks.append(chunk)
        position += len(chunk)
    topics = [record(b"", conn=number(k), op=b"\x07", topic=topic) for k, topic in enumerate((b"/picture", b"/odom"))]
    head = bags.MAGIC + record(b"", index_pos=struct.pack("<Q", position), op=b"\x03")
    return head.ljust(4096, b" ") + b"".join([*chunks, *topics, *infos])


def test_one_topic_is_read_out_of_a_bag_and_the_pictures_are_not():
    data, asked = bag(range(100, 110)), []

    def read(start, end):
        asked.append(end - start)
        return data[start:end]

    messages = bags.now_and_then(read, len(data), "/odom", 102.0, 106.0, 2.0)
    times = [100, 102, 104, 106, 108]
    assert [message.data for message in messages] == [f"first at {time}".encode() for time in times]
    assert [message.recorded_s for message in messages] == times
    assert max(asked[-8:]) <= bags.MESSAGE


def test_a_compressed_bag_is_refused():
    data = bag([100], compression=b"bz2.")
    with pytest.raises(ValueError, match="compressed"):
        bags.now_and_then(lambda start, end: data[start:end], len(data), "/odom", 100.0, 100.0, 1.0)


def test_the_list_has_every_recording_once():
    listed = recordings.read_list()
    assert len({recording.name for recording in listed}) == len(listed) == 7


def test_the_clock_of_the_lidar_is_corrected_only_if_it_is_wrong():
    def scan(recorded_s, stamped_s):
        nanoseconds = round((stamped_s % 1) * 1e9)
        return bags.Message(recorded_s, struct.pack("<III", 0, int(stamped_s), nanoseconds))

    assert recordings.clock_lag([scan(100.046, 100.0)]) == 0.0
    late = [scan(182.26, 100.0), scan(283.0, 200.0), scan(382.26, 300.0)]
    assert recordings.clock_lag(late) == pytest.approx(82.215)


def way(heading=0.0):
    """A robot that goes 1 m/s for a minute around bends, as the time, x, y and heading."""
    times = np.arange(0.0, 60.0, 0.1)
    headings = heading + np.sin(times / 5)
    steps = 0.1 * np.column_stack([np.cos(headings), np.sin(headings)])
    return np.column_stack([times, np.cumsum(steps, axis=0), headings])


def test_a_way_that_is_only_turned_and_moved_is_right():
    turned = way(heading=0.7) + np.array([0, 5.0, -3.0, 0])
    score = ways.score(turned, way(), way())
    assert score.rms < 1e-9 and score.worst < 1e-9


def test_a_way_that_is_mirrored_or_stretched_is_wrong():
    for stretch in ([1, 1, -1, -1], [1, 1.1, 1.1, 1]):
        assert ways.score(way() * stretch, way(), way()).rms > 0.1


def test_the_middle_of_the_robot_is_behind_its_lidar():
    middle = ways.middle_of(np.array([[0.0, 1.0, 2.0, np.pi / 2]]))
    assert middle[0] == pytest.approx([0.0, 1.0, 2.0 - ways.FORWARD_M, np.pi / 2])


def test_places_that_slide_and_jump_back_count_for_nobody():
    reference = way()
    slides = (reference[:, 0] > 20) & (reference[:, 0] < 30)
    reference[slides, 1] += 0.15 * (reference[slides, 0] - 20)
    trusted = ways.trusted(reference[:, 0], reference, way())
    assert not trusted[slides].any()
    assert trusted[reference[:, 0] < 13].all() and trusted[reference[:, 0] > 37].all()
    assert ways.score(way(), reference, way()).worst < 1e-9


def test_a_program_that_fails_is_no_result():
    assert ways.measure(["true"]).memory_mb > 0
    with pytest.raises(ways.subprocess.CalledProcessError):
        ways.measure(["false"])


def test_the_page_and_the_figure_are_those_of_the_results(tmp_path):
    drives = slam.load()
    copy = tmp_path / "page.md"
    copy.write_text(slam_page.PAGE.read_text())
    slam_page.write(drives, copy)
    assert copy.read_text() == slam_page.PAGE.read_text()
    assert slam_figure.draw(drives) == slam_figure.FIGURE.read_text()


def test_results_are_read_as_they_were_written(tmp_path):
    slam.save(slam.load(), tmp_path / "slam.json")
    assert (tmp_path / "slam.json").read_text() == slam.RESULTS.read_text()

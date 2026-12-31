"""Gets one small topic out of a large ROS 1 bag on a server, without downloading the pictures in it.

The end of a bag says where its chunks are, and the end of each chunk says where its messages are. So a few kilobytes of
each chunk are enough, as long as it isn't compressed.
"""

import struct
from collections.abc import Callable, Iterator
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from itertools import pairwise

Read = Callable[[int, int], bytes]
"""Gives the bytes from the first position up to, but not including, the second."""

MAGIC = b"#ROSBAG V2.0\n"
HEAD = 8192
"""The first record of a bag is filled up to this size or less."""
CHUNK_INFO, CONNECTION = b"\x06", b"\x07"
CHUNK_HEADER = 4 + sum(4 + len(field) for field in (b"compression=none", b"op=.", b"size=....")) + 4
"""The bytes before the messages of a chunk that isn't compressed."""
INDEX = 4 + sum(4 + len(field) for field in (b"conn=....", b"count=....", b"op=.", b"ver=....")) + 4
"""The bytes of an index without its entries. After each chunk there is one for each connection in it."""
INDEX_ENTRY = 12
MESSAGE = 8192
"""A message with its header is smaller than this."""
AT_ONCE = 16


@dataclass(frozen=True)
class Chunk:
    """A part of the bag."""

    position: int
    start_s: float
    end_s: float
    counts: dict[int, int]
    """How many messages it has of each connection."""


@dataclass(frozen=True)
class Message:
    """A message, with when it was recorded."""

    recorded_s: float
    data: bytes


@dataclass(frozen=True)
class Record:
    """A record of the bag, with where its data is."""

    fields: dict[str, bytes]
    start: int
    end: int


def record(data: bytes, position: int) -> Record:
    """The record that begins at `position`. Its data may go on after the end of `data`."""
    (size,) = struct.unpack_from("<I", data, position)
    position += 4
    header_end = position + size
    fields = {}
    while position < header_end:
        (size,) = struct.unpack_from("<I", data, position)
        name, value = data[position + 4 : position + 4 + size].split(b"=", 1)
        fields[name.decode()] = value
        position += 4 + size
    (size,) = struct.unpack_from("<I", data, header_end)
    return Record(fields, header_end + 4, header_end + 4 + size)


def records(data: bytes) -> Iterator[Record]:
    """Every record in `data`."""
    position = 0
    while position < len(data):
        found = record(data, position)
        yield found
        position = found.end


def number(value: bytes) -> int:
    """An unsigned number of any size."""
    return int.from_bytes(value, "little")


def time(value: bytes) -> float:
    """A time in seconds."""
    seconds, nanoseconds = struct.unpack("<II", value)
    return seconds + nanoseconds * 1e-9


def read_end(read: Read, size: int) -> tuple[dict[int, str], list[Chunk], int]:
    """The topics of the connections, the chunks, and where the last chunk ends."""
    head = read(0, min(HEAD, size))
    if not head.startswith(MAGIC):
        raise ValueError("this isn't a bag of ROS 1")
    index_position = number(record(head, len(MAGIC)).fields["index_pos"])
    end = read(index_position, size)
    topics, chunks = {}, []
    for found in records(end):
        fields = found.fields
        if fields["op"] == CONNECTION:
            topics[number(fields["conn"])] = fields["topic"].decode()
        elif fields["op"] == CHUNK_INFO:
            counts = dict(struct.iter_unpack("<II", end[found.start : found.end]))
            position = number(fields["chunk_pos"])
            chunks.append(Chunk(position, time(fields["start_time"]), time(fields["end_time"]), counts))
    return topics, chunks, index_position


def first_message(read: Read, chunk: Chunk, chunk_end: int, connection: int) -> Message:
    """The first message of `connection` in the chunk. `chunk_end` is where the next chunk begins."""
    indexes = read(chunk_end - sum(INDEX + INDEX_ENTRY * count for count in chunk.counts.values()), chunk_end)
    index = next(index for index in records(indexes) if number(index.fields["conn"]) == connection)
    # An entry has the time and then where the message is.
    recorded_s = time(indexes[index.start : index.start + 8])
    (offset,) = struct.unpack_from("<I", indexes, index.start + 8)
    start = chunk.position + CHUNK_HEADER + offset
    beginning = read(start, start + MESSAGE)
    message = record(beginning, 0)
    if message.end > len(beginning):
        raise ValueError("the message is longer than this reads")
    return Message(recorded_s, beginning[message.start : message.end])


def now_and_then(read: Read, size: int, topic: str, start_s: float, end_s: float, pause_s: float) -> list[Message]:
    """Messages of `topic` from one time to another, about `pause_s` apart, with one before and one after.

    A chunk gives at most one.
    """
    topics, chunks, end = read_end(read, size)
    connection = next(number for number, name in topics.items() if name == topic)
    ends = [after.position for _, after in pairwise(chunks)] + [end]
    header = record(read(chunks[0].position, chunks[0].position + CHUNK_HEADER), 0)
    if header.fields["compression"] != b"none":
        raise ValueError("the bag is compressed")
    wanted, next_s = [], start_s - pause_s
    for chunk, chunk_end in zip(chunks, ends, strict=True):
        if chunk.counts.get(connection) and next_s <= chunk.start_s <= end_s + pause_s:
            wanted.append((chunk, chunk_end))
            next_s = chunk.start_s + pause_s
    with ThreadPoolExecutor(AT_ONCE) as pool:
        return list(pool.map(lambda of: first_message(read, *of, connection), wanted))

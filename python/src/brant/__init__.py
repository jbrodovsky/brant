"""Flight logs, diagnoses, replays and simulated flights of Brant as Polars data frames.

Each function runs the program `brant`, which comes with this package, and reads what it wrote. The name of each column
ends in its unit, such as ``height_m``, ``velocity_north_m_per_s`` or ``time_s``.
"""

from brant.flights import Flight, fly, fly_many, sail
from brant.logs import Diagnosis, Log, Outages, convert, diagnose, outage, read
from brant.program import BrantError, find_program, run
from brant.replays import Replay, replay

__all__ = [
    "BrantError",
    "Diagnosis",
    "Flight",
    "Log",
    "Outages",
    "Replay",
    "convert",
    "diagnose",
    "find_program",
    "fly",
    "fly_many",
    "outage",
    "read",
    "replay",
    "run",
    "sail",
]

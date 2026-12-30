"""Read logs, diagnose navigation, replay recordings and run Brant's simulations.

Each function runs the program `brant`, which comes with this package, and reads what it wrote. The name of each column
ends in its unit, such as ``height_m``, ``velocity_north_m_per_s`` or ``time_s``.
"""

from brant.flights import Flight, Recording, drive, fly, fly_many, sail
from brant.logs import Budget, Diagnosis, Log, Outages, budget, convert, diagnose, outage, read
from brant.program import BrantError, find_program, run
from brant.replays import Replay, compare, replay

__all__ = [
    "BrantError",
    "Budget",
    "Diagnosis",
    "Flight",
    "Log",
    "Outages",
    "Recording",
    "Replay",
    "budget",
    "compare",
    "convert",
    "diagnose",
    "drive",
    "find_program",
    "fly",
    "fly_many",
    "outage",
    "read",
    "replay",
    "run",
    "sail",
]

"""The flights of the scoreboard: which they are, and how to get them."""

import csv
import hashlib
import http.client
import time
import urllib.error
import urllib.request
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import TypeVar

LIST = Path(__file__).parents[2] / "flights.csv"
"""One row for each flight. It never says where a flight was."""

LOG_ADDRESS = "https://cdn.logs.px4.io/{id}.ulg"
PAUSE_S = 6.0
"""Between two downloads, as PX4's own script waits."""
RETRY_AFTER_S = (10.0, 30.0, 90.0, 270.0)

T = TypeVar("T")


@dataclass(frozen=True)
class Flight:
    """A public log of PX4."""

    use: str
    """`tune` if settings were chosen on it, or `score` if no filter had run on it before the settings were fixed."""
    id: str
    """The name of the log in PX4's Flight Review."""
    sha256: str
    vehicle: str
    px4_release: str
    imu_holes: int
    """How many holes of over 50 ms the logged IMU data have between take-off and landing."""

    @property
    def short_id(self) -> str:
        """The first eight characters of the id, which tell the flights apart."""
        return self.id[:8]


def read_list(path: Path = LIST) -> list[Flight]:
    """The flights in the list at `path`."""
    with path.open(newline="") as file:
        return [Flight(**{**row, "imu_holes": int(row["imu_holes"])}) for row in csv.DictReader(file)]


def checksum(path: Path) -> str:
    """The SHA-256 of the file at `path`."""
    with path.open("rb") as file:
        return hashlib.file_digest(file, "sha256").hexdigest()


def again_if_busy(download: Callable[[], T]) -> T:
    """Tries a download again if the server is busy or the connection breaks, after longer and longer pauses."""
    for pause_s in RETRY_AFTER_S:
        try:
            return download()
        except urllib.error.HTTPError as error:
            if error.code != 429 and error.code < 500:
                raise
            reason = error
        except (OSError, http.client.HTTPException) as error:
            reason = error
        print(f"{reason}: trying again in {pause_s:.0f} s", flush=True)
        time.sleep(pause_s)
    return download()


def fetch(address: str, path: Path) -> None:
    """Downloads `address` to `path`, which appears once it is complete."""
    path.parent.mkdir(parents=True, exist_ok=True)
    partial = path.with_suffix(".partial")

    def download() -> None:
        with urllib.request.urlopen(address, timeout=60) as response, partial.open("wb") as file:
            while block := response.read(1 << 20):
                file.write(block)

    again_if_busy(download)
    partial.replace(path)


def download(flights: list[Flight], folder: Path) -> None:
    """Downloads the logs that `folder` doesn't have yet, one at a time, and checks each against the list."""
    missing = [flight for flight in flights if not (folder / f"{flight.id}.ulg").exists()]
    for number, flight in enumerate(missing):
        if number:
            time.sleep(PAUSE_S)
        print(f"downloading flight {number + 1} of {len(missing)}: {flight.id}", flush=True)
        path = folder / f"{flight.id}.ulg"
        fetch(LOG_ADDRESS.format(id=flight.id), path)
        if checksum(path) != flight.sha256:
            path.unlink()
            raise ValueError(f"{flight.id} isn't the file that the list means")

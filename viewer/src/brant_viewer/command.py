"""The command `brant-view`."""

import sys

from strapdown_viewer import Dashboard, run

from brant_viewer import drive, flight, world

DASHBOARD = Dashboard(name="brant", handlers=flight.HANDLERS | drive.HANDLERS | world.HANDLERS, tabs=flight.tabs)
"""The tabs of strapdown, and before them the one for the autopilot. The log of a drive has the first ones only."""


def main() -> None:
    """Run `brant-view`."""
    sys.exit(run(DASHBOARD, "brant-view"))

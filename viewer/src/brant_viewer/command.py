"""The command `brant-view`."""

import sys

from strapdown_viewer import Dashboard, run

from brant_viewer import flight

DASHBOARD = Dashboard(name="brant", handlers=flight.HANDLERS, tabs=flight.tabs)
"""The tabs of strapdown, and before them the one for the autopilot."""


def main() -> None:
    """Run `brant-view`."""
    sys.exit(run(DASHBOARD, "brant-view"))

"""Says in words what the messages `Status` and `OutsideStatus` of `brant-msgs` have.

An enum of Rust is a word in the JSON if it has nothing in it, and otherwise an object with one key, which is that word.
"""

import re
from typing import Any

TRUSTED = "trusted"
NO_FAILSAFE = "none"
ALL_WORK = "all work"
IN_USE = "in use"
IN_RESERVE = "in reserve"
LEFT_OUT = "left out"
USED = "used"
NO_SOURCE = "no good one"

DOUBTED = ("position", "height", "velocity", "tilt", "heading")
"""What the navigation can be doubted in."""


def word(value: Any) -> str:
    """The name of an enum's variant, in plain words: `NavigationLost` becomes `navigation lost`."""
    name = next(iter(value)) if isinstance(value, dict) else str(value)
    return re.sub(r"(?<=[a-z])(?=[A-Z])", " ", name).lower()


def failsafe(value: Any) -> str:
    """Why the vehicle does something else than it was asked to do."""
    if value is None:
        return NO_FAILSAFE
    content = next(iter(value.values())) if isinstance(value, dict) else {}
    if "fence" in content:
        return f"{word(value)} {content['fence']}"
    return f"{word(value)}: {word(content['fault'])}" if "fault" in content else word(value)


def doubt(value: dict[str, Any] | None) -> str:
    """Why something can't be trusted."""
    return TRUSTED if value is None else word(value["doubt"])


def failures(parts: dict[str, Any], refused_leg: dict[str, Any] | None) -> str:
    """Which parts of the autopilot fail, and why."""
    failing = [f"{part}: {word(failure['fault'])}" for part, failure in parts.items() if failure is not None]
    if refused_leg is not None:
        failing.append(f"leg refused: {word(refused_leg['fault'])}")
    return ", ".join(failing) or ALL_WORK


def source(value: Any) -> str:
    """Where the position comes from."""
    if value is None:
        return NO_SOURCE
    return f"source {value['Outside']}" if isinstance(value, dict) else "GNSS"


def last_fix(value: str) -> str:
    """What became of the last fix of GNSS. This stays the same when no more come."""
    return USED if value == "InUse" else word(value)


def aid(value: dict[str, Any]) -> str:
    """How a source outside of the autopilot is getting on."""
    if value["trouble"] is not None:
        return word(value["trouble"])
    return IN_RESERVE if value["is_in_reserve"] else IN_USE

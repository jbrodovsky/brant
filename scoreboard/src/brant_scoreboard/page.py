"""Writes the page of the scoreboard."""

from collections.abc import Callable, Iterable
from pathlib import Path
from statistics import median

from brant_scoreboard.epfl import SOURCES, TrackScore
from brant_scoreboard.filters import BRANT, STRAPDOWN, STRAPDOWN_REVISION
from brant_scoreboard.flights import Flight
from brant_scoreboard.ground import OTHERS, Drive, against
from brant_scoreboard.results import FlightScores
from brant_scoreboard.scores import CONDITIONS, EVERY_FIX, OUTAGES, Score, better, tally
from brant_scoreboard.survey import LONG_S, Survey

PAGE = BRANT / "docs/reference/scoreboard.md"
BEGIN = "<!-- {} begins: `{}` writes it -->"
END = "<!-- {} ends -->"

Scores = dict[tuple[str, tuple[str, ...]], FlightScores]


def table(heading: list[str], rows: Iterable[list[str]]) -> str:
    """A table in Markdown, with the numbers to the right."""
    lines = [heading, ["---", *["---:"] * (len(heading) - 1)], *rows]
    return "\n".join(f"| {' | '.join(line)} |" for line in lines)


def summary(scores: Scores, flights: list[Flight]) -> str:
    """Who did better on how many flights, for each condition."""
    whole = [flight.short_id for flight in flights if not flight.imu_holes]
    rows = []
    for condition in CONDITIONS:
        for schedule, measure, name in (
            (EVERY_FIX, "rms", "every fix"),
            (OUTAGES, "median", "60 s without GNSS"),
        ):
            of = scores[condition, schedule]
            clean, every = tally([of[flight] for flight in whole], measure), tally(of.values(), measure)
            counts = [f"{t.brant} : {t.ekf2} : {t.ties}" for t in (clean, every)]
            rows.append([f"{condition}, {name}", counts[0], f"{(clean.ratio - 1) * 100:+.0f}%", counts[1]])
    heading = ["", f"{len(whole)} flights", "Brant's error against EKF2's", f"all {len(flights)}"]
    return table(heading, rows)


def pair(both: dict[str, Score | None], measure: str) -> list[str]:
    """The errors of Brant and EKF2, with the better one in bold."""
    numbers = {key: getattr(score, measure, None) for key, score in both.items()}
    winner = better(numbers["brant"], numbers["ekf2"])
    texts = {key: "failed" if number is None else f"{number:.2f}" for key, number in numbers.items()}
    return [f"**{texts[key]}**" if key == winner else texts[key] for key in ("brant", "ekf2")]


def each_flight(scores: Scores, flights: list[Flight]) -> str:
    """A row for each flight, with every sensor."""
    rows = []
    for flight in sorted(flights, key=lambda flight: (flight.vehicle, flight.id)):
        fixes, outages = (scores["all sensors", schedule][flight.short_id] for schedule in (EVERY_FIX, OUTAGES))
        note = f" ({flight.imu_holes} holes)" if flight.imu_holes else ""
        name = f"`{flight.id}`{note}"
        rows.append([name, flight.vehicle, flight.px4_release, *pair(fixes, "rms"), *pair(outages, "median")])
    heading = ["Log", "Vehicle", "PX4", "Every fix: Brant", "EKF2", "Without GNSS: Brant", "EKF2"]
    return table(heading, rows)


def with_track(tracks: dict[str, dict[str, TrackScore]]) -> str:
    """The flights with a track of their own."""
    rows = []
    for source in SOURCES:
        both = tracks[source.name]
        link = f"[{source.name}](https://zenodo.org/records/{source.record})"
        with_fixes = [f"{both[key].with_fixes:.2f}" for key in ("brant", "ekf2")]
        without = {key: score.without_fixes for key, score in both.items()}
        rows.append([link, *with_fixes, *pair(without, "median"), *pair(without, "rms")])
    heading = ["", "With fixes: Brant", "EKF2", "Without, median: Brant", "EKF2", "Without, RMS: Brant", "EKF2"]
    return table(heading, rows)


def on_the_ground(drives: list[Drive]) -> str:
    """How often Brant does better on rovers and boats, against each of the others."""
    rows = []
    for is_simulated, kind in ((True, "rover"), (True, "boat"), (False, "rover"), (False, "boat")):
        of = [drive for drive in drives if (drive.is_simulated, drive.kind) == (is_simulated, kind)]
        name = f"{len(of)} {'simulated' if is_simulated else 'real'} {kind}{'s' if len(of) > 1 else ''}"
        tallies = [against(of, other, measure) for other in OTHERS for measure in ("median", "rms")]
        rows.append([name, *(f"{t.brant} : {t.ekf2} : {t.ties}" for t in tallies)])
    heading = ["", *(f"against {name}, {measure}" for name in OTHERS.values() for measure in ("median", "RMS"))]
    return table(heading, rows)


def each_drive(drives: list[Drive]) -> str:
    """The errors on each real drive, and the median over the simulated ones."""
    rows = []
    for kind in ("rover", "boat"):
        of = [drive.scores for drive in drives if drive.is_simulated and drive.kind == kind]
        errors = [
            f"{median(getattr(scores[name], measure) for scores in of):.2f}"
            for measure in ("median", "rms")
            for name in ("brant", *OTHERS)
        ]
        rows.append([f"simulated {kind}s, the middle one of {len(of)}", *errors])
    for drive in drives:
        if not drive.is_simulated:
            errors = [
                f"{getattr(drive.scores[name], measure):.2f}"
                for measure in ("median", "rms")
                for name in ("brant", *OTHERS)
            ]
            rows.append([f"{drive.kind} `{drive.name}`", *errors])
    heading = ["", "Median: Brant", *OTHERS.values(), "RMS: Brant", *OTHERS.values()]
    return table(heading, rows)


def over_long_flights(surveys: list[Survey]) -> str:
    """What PX4 logged of itself on long and on short flights."""
    kinds = {
        "over an hour": [flight for flight in surveys if flight.flight_min * 60 >= LONG_S],
        "shorter": [flight for flight in surveys if flight.flight_min * 60 < LONG_S],
    }

    def share(flights: list[Survey], fits: Callable[[Survey], bool]) -> str:
        return f"{sum(map(fits, flights))} of {len(flights)}"

    lines: list[tuple[str, Callable[[list[Survey]], str]]] = [
        ("hours in the air", lambda of: f"{sum(flight.flight_min for flight in of) / 60:.0f}"),
        ("distance of PX4 from the fixes, first quarter", lambda of: f"{median(f.first_quarter_m for f in of):.2f} m"),
        ("the same, last quarter", lambda of: f"{median(f.last_quarter_m for f in of):.2f} m"),
        ("flights with a switch between filters", lambda of: share(of, lambda f: f.filter_switches > 0)),
        ("switches in 10 hours", lambda of: per_ten_hours(of, "filter_switches")),
        ("flights on which the origin moved", lambda of: share(of, lambda f: f.origin_moves > 0)),
        ("flights with a reset of the position", lambda of: share(of, lambda f: f.position_resets > 0)),
        ("flights that were ever over 20 m off", lambda of: share(of, lambda f: f.largest_error_m > 20)),
    ]
    rows = [[name, *(tell(flights) for flights in kinds.values())] for name, tell in lines]
    return table(["Median, or number of flights", *kinds], rows)


def per_ten_hours(flights: list[Survey], count: str) -> str:
    """How often something happened in ten hours in the air."""
    hours = sum(flight.flight_min for flight in flights) / 60
    return f"{10 * sum(getattr(flight, count) for flight in flights) / hours:.1f}"


def local_frame(surveys: list[Survey]) -> str:
    """How far off PX4's flat map is at the farthest point of each flight."""
    rows = []
    for nearest, farthest in ((0, 1), (1, 5), (5, 20), (20, 1000)):
        of = [flight for flight in surveys if nearest <= flight.farthest_km < farthest]
        name = f"{nearest} to {farthest} km" if farthest < 1000 else f"over {nearest} km"
        errors = [flight.map_error_m for flight in of]
        rows.append([name, str(len(of)), *([f"{median(errors):.1f} m", f"{max(errors):.1f} m"] if of else ["", ""])])
    moved = [flight for flight in surveys if flight.origin_moves]
    largest = max((flight.largest_move_m for flight in moved), default=0.0)
    text = table(["Farthest from the origin", "Flights", "Error of the map, median", "largest"], rows)
    return f"{text}\n\nThe origin moved on {len(moved)} of {len(surveys)} flights, by {largest:.1f} m at most."


def revision() -> str:
    """Which strapdown was run."""
    return f"strapdown at [`{STRAPDOWN_REVISION[:12]}`]({STRAPDOWN}/tree/{STRAPDOWN_REVISION})."


def fill(text: str, parts: dict[str, str], command: str = "just scoreboard") -> str:
    """Puts each of `parts` between its marks in `text`, which name the command that writes it."""
    for name, part in parts.items():
        begin, end = BEGIN.format(name, command), END.format(name)
        if text.count(begin) != 1 or text.count(end) != 1:
            raise ValueError(f"the page needs one place for {name!r}")
        before, rest = text.split(begin)
        text = f"{before}{begin}\n\n{part}\n\n{end}{rest.split(end)[1]}"
    return text


def write(
    scores: Scores,
    tracks: dict,
    surveys: list[Survey],
    flights: list[Flight],
    drives: list[Drive],
    page: Path = PAGE,
) -> None:
    """Brings the tables of the page up to date. The text around them is written by hand."""
    parts = {
        "Summary": summary(scores, flights),
        "Track": with_track(tracks),
        "Flights": each_flight(scores, flights),
        "Ground": on_the_ground(drives),
        "Drives": each_drive(drives),
        "Endurance": over_long_flights(surveys),
        "Local frame": local_frame(surveys),
        "Revision": revision(),
    }
    page.write_text(fill(page.read_text(), parts))

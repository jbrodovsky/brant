"""The command line."""

import argparse
import os
from pathlib import Path

from brant_scoreboard import (
    epfl,
    filters,
    flights,
    ground,
    page,
    pick,
    recordings,
    results,
    rooms,
    rooms_figure,
    rooms_page,
    scores,
    slam,
    slam_figure,
    slam_page,
    survey,
)

WORK = filters.BRANT / "target/scoreboard"


def run(work: Path, threads: int) -> None:
    """Downloads the flights, runs both filters, and writes the results and the page."""
    listed = [flight for flight in flights.read_list() if flight.use == "score"]
    flights.download(listed, work / "logs")
    program, log_from_tables = filters.build(work)
    filters.convert(listed, work / "logs", work / "converted")
    tracks = epfl.score_flights(program, log_from_tables, work / "epfl")
    names = [flight.short_id for flight in listed]
    results.save(scores.score_all(program, work / "converted", names, threads), tracks)
    write_page()


def write_page() -> None:
    """Writes the tables of the page from the results."""
    listed = [flight for flight in flights.read_list() if flight.use == "score"]
    scored, tracks = results.load()
    page.write(scored, tracks, survey.read(results.SURVEY), listed, ground.read())


def run_slam(work: Path, ros: str) -> None:
    """Downloads the recordings of a lidar, maps them with both programs, and writes the results and their page."""
    recordings.download(recordings.read_list(), work / "recordings")
    slam.run_all(work, ros)
    slam.save(slam.score_all(work))
    write_slam_page()


def write_slam_page() -> None:
    """Writes the tables and the figure of the page about maps from the results."""
    drives = slam.load()
    slam_page.write(drives)
    slam_figure.save(drives)


def run_rooms(work: Path, ros: str, courses: int) -> None:
    """Has Brant and Nav2 drive the same robot through the same rooms, and writes the results and their page."""
    rooms.save(rooms.run_all(work, ros, courses))
    write_rooms_page()


def write_rooms_page() -> None:
    """Writes the tables and the figure of the page about driving from the results."""
    runs = rooms.load()
    rooms_page.write(runs)
    rooms_figure.save(runs)


def main() -> None:
    """Does what the arguments say."""
    parser = argparse.ArgumentParser(prog="brant-scoreboard", description=__doc__)
    parser.add_argument("--work", type=Path, default=WORK, help="where the logs and programs go, some 6 GB")
    commands = parser.add_subparsers(dest="command", required=True)
    running = commands.add_parser("run", help="download the flights, run both filters and write the page")
    running.add_argument("--threads", type=int, default=os.cpu_count())
    commands.add_parser("page", help="write the pages from the results again")
    commands.add_parser("pick", help="find flights for the next comparison, and print rows for flights.csv")
    mapping = commands.add_parser(
        "slam", help="map recordings of a lidar with Brant and slam_toolbox, and write their page"
    )
    mapping.add_argument("--ros", default="", help="what starts a command in ROS 2, unless this shell is set up for it")
    driving = commands.add_parser("rooms", help="drive a simulated robot with Brant and Nav2, and write their page")
    driving.add_argument("--ros", default="", help="what starts a command in ROS 2, unless this shell is set up for it")
    driving.add_argument("--courses", type=int, default=rooms.COURSES, help="how many courses, of six goals each")
    surveying = commands.add_parser("survey", help="read what PX4 logged of its own position on many flights")
    surveying.add_argument("--flights", type=int, default=75, help="how many long ones, and as many short ones")
    arguments = parser.parse_args()
    arguments.work.mkdir(parents=True, exist_ok=True)
    match arguments.command:
        case "run":
            run(arguments.work, arguments.threads)
        case "page":
            write_page()
            write_slam_page()
            write_rooms_page()
        case "rooms":
            run_rooms(arguments.work, arguments.ros, arguments.courses)
        case "slam":
            run_slam(arguments.work, arguments.ros)
        case "pick":
            pick.print_list(pick.pick(arguments.work / "logs"))
        case "survey":
            survey.survey_all(arguments.work, results.SURVEY, arguments.flights)


if __name__ == "__main__":
    main()

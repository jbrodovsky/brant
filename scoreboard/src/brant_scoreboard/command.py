"""The command line."""

import argparse
import os
from pathlib import Path

from brant_scoreboard import epfl, filters, flights, ground, page, pick, results, scores, survey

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


def main() -> None:
    """Does what the arguments say."""
    parser = argparse.ArgumentParser(prog="brant-scoreboard", description=__doc__)
    parser.add_argument("--work", type=Path, default=WORK, help="where the logs and programs go, some 6 GB")
    commands = parser.add_subparsers(dest="command", required=True)
    running = commands.add_parser("run", help="download the flights, run both filters and write the page")
    running.add_argument("--threads", type=int, default=os.cpu_count())
    commands.add_parser("page", help="write the page from the results again")
    commands.add_parser("pick", help="find flights for the next comparison, and print rows for flights.csv")
    surveying = commands.add_parser("survey", help="read what PX4 logged of its own position on many flights")
    surveying.add_argument("--flights", type=int, default=75, help="how many long ones, and as many short ones")
    arguments = parser.parse_args()
    arguments.work.mkdir(parents=True, exist_ok=True)
    match arguments.command:
        case "run":
            run(arguments.work, arguments.threads)
        case "page":
            write_page()
        case "pick":
            pick.print_list(pick.pick(arguments.work / "logs"))
        case "survey":
            survey.survey_all(arguments.work, results.SURVEY, arguments.flights)


if __name__ == "__main__":
    main()

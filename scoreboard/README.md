# The scoreboard

Compares Brant's navigation with PX4's EKF2 on public flight logs, and writes the tables of
[docs/scoreboard.md](../docs/scoreboard.md). It isn't part of Brant, and nothing of Brant depends on it.

| Command | What it does |
|---|---|
| `just scoreboard` | downloads the flights, builds and runs both filters, writes `results/scores.json` and the page |
| `uv run brant-scoreboard page` | writes the page from the results again |
| `uv run brant-scoreboard survey` | reads what PX4 logged of its own position on 150 flights, one log at a time, and writes `results/survey.csv` |
| `uv run brant-scoreboard pick` | finds flights for the next comparison, and prints rows for `flights.csv` |

`just scoreboard` needs a C++ compiler and CMake for EKF2, and about 6 GB in `target/scoreboard`.

## The rules

- **A flight counts once.** After a look at its result, it is marked `tune` for the next comparison, for which `pick` finds others.
- **The settings are fixed before the run.** If the filter changes after it, the page says so, with the result of the first run.
- **Nothing here says where a flight was:** no page, table or message has a position or a map. Many flights begin at somebody's home.
- **Downloads wait 6 s in between,** as PX4's own script does.

## Files

- `flights.csv`: the flights, with their checksums. `imu_holes` counts the holes of over 50 ms in the IMU data in flight.
- `src/brant_scoreboard/positioning.py`: calculates fixes from the raw GPS data of the EPFL flights.
- `src/brant_scoreboard/filters.py`: which strapdown and which EKF2 are run.

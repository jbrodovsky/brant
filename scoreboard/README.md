# The scoreboard

Compares Brant's navigation with PX4's EKF2 on public flight logs, and writes the tables of
[docs/reference/scoreboard.md](../docs/reference/scoreboard.md). It isn't part of Brant, and nothing of Brant depends on it.

| Command | What it does |
|---|---|
| `just scoreboard` | downloads the flights, builds and runs both filters, writes `results/scores.json` and the page |
| `just mapping-scoreboard` | downloads recordings of a lidar, maps them with Brant and slam_toolbox, and writes `results/slam.json` and [its page](../docs/reference/mapping-scoreboard.md) |
| `just driving-scoreboard` | has Brant and Nav2 drive the same simulated robot, and writes `results/rooms.json` and [its page](../docs/reference/driving-scoreboard.md) |
| `uv run brant-scoreboard page` | writes the pages from the results again |
| `uv run brant-scoreboard survey` | reads what PX4 logged of its own position on 150 flights, one log at a time, and writes `results/survey.csv` |
| `uv run brant-scoreboard pick` | finds flights for the next comparison, and prints rows for `flights.csv` |

`just scoreboard` needs a C++ compiler and CMake for EKF2, and about 6 GB in `target/scoreboard`.

## The rules

- **A flight counts once.** After a look at its result, it is marked `tune` for the next comparison, for which `pick` finds others.
- **The settings are fixed before the run.** If the filter changes after it, the page says so, with the result of the first run.
- **Nothing here says where a flight was:** no page, table or message has a position or a map. Many flights begin at somebody's home.
- **Downloads wait 6 s in between,** as PX4's own script does.

## Maps

`just mapping-scoreboard` needs ROS 2 with slam_toolbox. If the shell isn't set up for ROS 2, `--ros "<command>"` says what starts a program in it. It takes
three hours and 1 GB. slam_toolbox is under the LGPL, so it runs as a program of its own: `ros/play.py`, a script for the Python of ROS 2, starts it, plays a
recording to it and writes what it says. The rest of the package only starts that script. slam_toolbox isn't run again where it
has results in `target/scoreboard/slam_toolbox`.

Brant's side is the example `recording` of `brant::map`.

## Driving

`just driving-scoreboard` needs ROS 2 with Nav2, and takes `--ros` as above. The example `rooms` of `brant::route` simulates the robot and starts the program
that drives it: itself, or `ros/drive.py`, a script for the Python of ROS 2 that starts Nav2. `src/brant_scoreboard/courses.py` makes the courses
from their numbers. It runs in real time and needs the computer for itself.

## ArduPilot

`results/ground.json` compares ArduPilot's navigation, too, on simulated and recorded drives. ArduPilot is under the GPL, so it runs as a program
of its own, apart from this repository, and only its logs are read. What reads them uses `pymavlink`, which is under the LGPL. So none of
that is here, and `just scoreboard` takes the scores as they are.

## Files

- `flights.csv`: the flights, with their checksums. `imu_holes` counts the holes of over 50 ms in the IMU data in flight.
- `recordings.csv`: the recordings of a lidar, with their addresses and checksums.
- `src/brant_scoreboard/bags.py`: reads one topic out of a bag of ROS 1 on a server, without the pictures.
- `results/ground.json`: how far off each filter was on each drive, in m. Brant's are with `--nose-first`, a flag of `strapdown-benchmarks`.
- `src/brant_scoreboard/positioning.py`: calculates fixes from the raw GPS data of the EPFL flights.
- `src/brant_scoreboard/filters.py`: which strapdown and which EKF2 are run.

# The command-line tool

`brant` runs the autopilot in a simulator, records real sensors on Linux, inspects flight logs and checks block diagrams.
Install it first by following [Getting started](../../learn/getting-started.md#install).

For every command's full arguments, options and defaults, see the [command-line reference](../../reference/cli.md), or run
`brant COMMAND --help`.

## Tasks

| Guide | What it does |
|---|---|
| [Set up](setup.md) | generate a starter config file, or answer questions to build one |
| [Choose the frame](navigation-frame.md) | fly, drive or sail on the Earth, or in a room or a harbour without GNSS |
| [Fly](fly.md) | fly a multirotor or a fixed-wing in the simulator from a config file |
| [Handle a noisier IMU](noisy-imu.md) | check and respond when an IMU is noisier than configured |
| [Fly with several IMUs](multiple-imus.md) | run one estimator per IMU and simulate an IMU failure |
| [Handle late GNSS fixes](late-gnss.md) | configure how the estimator uses delayed GNSS fixes |
| [Look at a flight](view.md) | inspect a flight, boat or drive log in 3D with Rerun |
| [Budget](budget.md) | measure which sensor error costs a flight the most |
| [Plan](plan.md) | plan a mission to a goal and back around fences and hills |
| [Drive](drive.md) | let a robot map simulated rooms, or take a map, and drive to goals |
| [Sail](sail.md) | run a boat through a mission on simulated water |
| [Record](record.md) | read a GNSS receiver and an IMU on Linux, navigate and write a log |
| [Tags](tags.md) | estimate camera poses from AprilTags in pictures |
| [Doctor](doctor.md) | diagnose navigation problems in PX4, ArduPilot or Brant logs |
| [Outage](outage.md) | measure how far navigation in a log would have drifted without GNSS |
| [Convert](convert.md) | turn a PX4 or ArduPilot log into a replayable log or a Parquet table |
| [Replay](replay.md) | run a log through other navigation filters and compare them |
| [Diagram](diagram.md) | check block diagrams in a Rust file and view them in a browser |
| [From Python](python.md) | call `brant` from Python and get results as Polars data frames |
| [QGroundControl](qgroundcontrol.md) | connect a simulated vehicle to QGroundControl over MAVLink |

## Files and folders

- **Paths are relative to the folder in which you run the command,** including paths inside a config file.
- **Results go where the config or `--output` says.** The examples write to `target`, and so does `brant drive` if you name
  no folder.
- **If `fly`, `drive`, `sail`, `plan` or `convert` fails, older results stay as they were.** `record` never replaces an
  existing file.

## In a script

The exit code is `0` if the command succeeded, `1` if it could not complete, and `2` if the arguments are wrong.
[`brant doctor`](doctor.md#in-a-script) can also exit with `3` when it finds a problem at or above `--fail-on`, and
[`brant diagram`](diagram.md#in-a-script) exits with `1` when it finds a mistake. Results go to standard output and errors
to standard error.

`fly`, `sail`, `outage`, `doctor` and `replay` accept `--json FILE` to write machine-readable results where each number
includes its unit in its name.

## Reference

- [Command-line reference](../../reference/cli.md): generated `--help` text for every subcommand.
- Configuration references: [`fly`](../../reference/config-fly.md), [`drive`](../../reference/config-drive.md),
  [`sail`](../../reference/config-sail.md) and [`plan`](../../reference/config-plan.md).

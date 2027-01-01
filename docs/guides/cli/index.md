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
| [Choose any sensors](any-sensors.md) | go with few sensors, and set how certain the vehicle has to be of its own state |
| [Fly](fly.md) | fly a multirotor or a fixed-wing, plan a mission around hills and fences, or replay a flight |
| [Handle a noisier IMU](noisy-imu.md) | check and respond when an IMU is noisier than configured |
| [Use a sensor of your own](own-parts.md) | simulate a sensor by its datasheet, and tell each estimator what you want |
| [Fly with several IMUs](multiple-imus.md) | run one estimator per IMU and simulate an IMU failure |
| [Fly with several GNSS receivers](multiple-receivers.md) | choose how filters share the receivers, and simulate one that goes wrong |
| [Handle late GNSS fixes](late-gnss.md) | configure how the estimator uses delayed GNSS fixes |
| [Look at a flight](view.md) | inspect a flight, boat or drive log in 3D with Rerun |
| [Drive](drive.md) | map rooms and drive to goals, or replay planar odometry and lidar |
| [Sail](sail.md) | run a boat mission, plan around fences, or replay a trip |
| [Record hardware sensors](../vehicle/hardware.md) | read a GNSS receiver and IMU under a vehicle command and write a log |
| [Locate pictures by AprilTags](../extending/tags.md) | estimate poses from pictures and a tag map configured under `[sensors.tags]` |
| [Doctor](doctor.md) | check logs for faults, measure GNSS-loss drift, attribute sensor errors or compare filters |
| [Convert](convert.md) | turn a PX4 or ArduPilot log into a replayable log or a Parquet table |
| [Send poses](../extending/visual-odometry.md) | give a vehicle the poses of a visual odometry program, or of a [3D lidar](../extending/lidar-odometry.md) |
| [Diagram](diagram.md) | check block diagrams in a Rust file and view them in a browser |
| [From Python](python.md) | call `brant` from Python and get results as Polars data frames |
| [QGroundControl](qgroundcontrol.md) | connect a simulated vehicle to QGroundControl over MAVLink |

## Files and folders

- **Paths are relative to the folder in which you run the command,** including paths inside a config file.
- **Results go where the config or `--output` says.** The examples write to `target`, and so does `brant drive` if you name
  no folder.
- **Hardware recording requires a new output file.** Use a fresh output folder to keep an earlier capture.

## In a script

The exit code is `0` if the command succeeded, `1` if it could not complete, and `2` if the arguments are wrong.
[`brant doctor check`](doctor.md#in-a-script) can also exit with `3` when it finds a problem at or above `--fail-on`, and
[`brant diagram`](diagram.md#in-a-script) exits with `1` when it finds a mistake. Results go to standard output and errors
to standard error.

`fly`, `drive`, `sail` and each `doctor` subcommand accept `--json FILE` to write machine-readable results.

## Reference

- [Command-line reference](../../reference/cli.md): generated `--help` text for every subcommand.
- Configuration references: [`fly`](../../reference/config-fly.md), [`drive`](../../reference/config-drive.md),
  [`sail`](../../reference/config-sail.md) and [flight route files](../../reference/config-plan.md).

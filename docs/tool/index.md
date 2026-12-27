# The command-line tool

`brant` runs the autopilot in a simulator, records sensors, looks into flight logs, and shows block diagrams. [Getting started](../learn/getting-started.md#install) installs it.

| Command | What it does |
|---|---|
| [`brant setup`](setup.md) | prints a config file to start from, or asks what it should say |
| [`brant fly`](fly.md) | flies a multirotor or a fixed-wing in the simulator, as a config file says |
| [`brant budget`](budget.md) | says which error of a sensor costs a flight the most |
| [`brant plan`](plan.md) | plans a mission to a goal and back, around fences and hills |
| [`brant drive`](drive.md) | lets a robot map simulated rooms, and drives it where you say |
| [`brant sail`](sail.md) | takes a boat through a whole mission on simulated water |
| [`brant record`](record.md) | reads real sensors on a Linux computer, navigates with them and logs them |
| [`brant tags`](tags.md) | says where pictures were taken, by the AprilTags in them |
| [`brant doctor`](doctor.md) | says what is wrong with the navigation in a log of PX4, ArduPilot or Brant |
| [`brant outage`](outage.md) | says how far off the navigation in such a log would have been without GNSS |
| [`brant convert`](convert.md) | turns a log into one that other filters can replay, or into a table for analysis |
| [`brant replay`](replay.md) | runs a log through other navigation filters, and compares them |
| [`brant diagram`](diagram.md) | shows the block diagrams in a Rust file while you write them, and marks the wrong wires |

`brant help fly`, and the same for each other command, lists its options.

`fly` can also open the vehicle to [QGroundControl](qgroundcontrol.md), which then plans and commands. To see a flight in 3D, there is
[a viewer](view.md), which is a program of its own. [From Python](python.md), the results are data frames.

## Files and folders

- **Paths are relative to the folder in which you run the command,** also those in a config file.
- **Results go where the config or `--output` says.** The examples write to the folder `target`, and so does `brant drive` if you name
  none.
- **If `fly`, `drive`, `sail`, `plan` or `convert` fails, older results stay as they were.** `record` never replaces a file at all.

## In a script

The exit code is 0 if the command did what it should, 1 if it couldn't, and 2 if the arguments are wrong.
[`brant doctor`](doctor.md#in-a-script) can also end with 3, if it finds something bad, and
[`brant diagram`](diagram.md#in-a-script) ends with 1 if it finds a mistake. Results go to the standard output, and errors to the
standard error.

`fly`, `sail`, `outage`, `doctor` and `replay` take `--json FILE`, which writes their results for other programs. Each number has its unit in its name.

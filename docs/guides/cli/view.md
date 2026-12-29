# Look at a flight

Inspect the log of a simulated flight, boat trip or room drive in 3D with `brant-view` (built on
[Rerun](https://rerun.io)).

## Before you start

Install `brant` and clone the repository by following [Getting started](../../learn/getting-started.md#install). You also need
[uv](https://docs.astral.sh/uv/) and about 800 MB of disk space for the viewer and its dependencies.

## Steps

### Install the viewer

Install `brant-view` from the repository checkout:

```bash
uv tool install ./viewer
```

### Open a recorded log

Fly a mission (or use an existing `.mcap` log from [`fly`](fly.md), [`sail`](sail.md) or [`drive`](drive.md)) and open
the log in `brant-view`:

```bash
brant fly examples/demo/multirotor.toml
brant-view target/demo/multirotor/flight.mcap
```

### Watch a flight while it runs

Start the viewer with `--follow` first, then run the simulation in another terminal:

```bash
brant-view --follow target/demo/multirotor/flight.mcap
brant fly examples/demo/multirotor.toml
```

Use `--save flight.rrd` to write a Rerun recording file, or `--connect` to stream to a viewer running on another computer.

## Check the result

The viewer opens on the autopilot's Flight tab:

![The flight tab of the multirotor's demo. Lanes show the modes from take-off to landing, and the 30 s without GNSS, in which the position can't be trusted.](../../figures/view_flight.png)

| Part | What it shows |
|---|---|
| Tracks | true track, estimated track, GNSS fixes and commanded path |
| What the autopilot does | mode, manoeuvre, failsafe and failed parts |
| What it can trust | navigation doubts, active position source and heard sources |
| The plots | commanded and flown height, speed, climb rate and course, cross-track error and rotors |

In the demo flight above, GNSS falls silent on the way out. After 3 s the autopilot loses a trusted position, reports it,
drifts 32 m off course and returns once fixes resume.

Switch to the Navigation tab to inspect position, velocity and attitude errors against the filter's 3-sigma bounds:

![The errors of position, velocity and attitude in the same flight. The bounds open while there is no GNSS, and the errors of position and velocity stay between them.](../../figures/view_navigation.png)

A [`sail`](sail.md) log has the same tabs. A [`drive`](drive.md) log omits the autopilot tab and adds lidar scan points to
its tracks. The remaining tabs are described in
[strapdown's guide](https://github.com/jbrodovsky/strapdown-rs/blob/v2/docs/tool/view.md).

## Limits

- **Leg-only flights have no mode or doubt lanes.** Those lanes appear only for mission flights.
- **A log in a [local frame](navigation-frame.md) is nowhere on the Earth**, so its heights are above the origin of that frame. That is the log
  of a [`drive`](drive.md) unless you chose `--geodetic`, and of `brant fly --planar` and `brant sail --planar`. Older logs of a drive don't
  say that. They still open, with the map laid where the robot starts.
- **Simulated flights run much faster than real time**, so `--follow` finishes in seconds on short missions.
- **Installation requires about 800 MB** on disk for Python and Rerun dependencies.

## Next

- [Diagnose a log](doctor.md) with `brant doctor`.
- [Replay a flight](fly.md#replay-a-flight) or [a drive](drive.md#replay-a-drive) and inspect `replay.mcap` in `brant-view`.

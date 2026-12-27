# Look at a flight

`brant-view` shows the log of a flight in the [Rerun](https://rerun.io) viewer. It is a Python program, and
[uv](https://docs.astral.sh/uv/) installs it from [the clone](../learn/getting-started.md#install), with all that it needs. That takes about
800 MB on the disk.

```bash
uv tool install ./viewer
```

Then fly, and look at the log:

```bash
brant fly examples/demo/multirotor.toml
brant-view target/demo/multirotor/flight.mcap
```

![The flight tab of the multirotor's demo. Lanes show the modes from take-off to landing, and the 30 s without GNSS, in which the position can't be trusted.](../figures/view_flight.png)

The first tab is the autopilot's:

| Part | What it shows |
|---|---|
| Tracks | where the vehicle was, where the estimator thought that it was, the fixes, and the path that was asked for |
| What the autopilot does | the mode, the manoeuvre, the failsafe, and the parts that fail |
| What it can trust | the doubts about the navigation, where the position comes from, and which sources are heard |
| The plots | height, speed, climb rate and course, asked for and flown, how far the vehicle is off its path, and the rotors |

In the picture, GNSS falls silent on the way out. After 3 s the autopilot has no good position any more, and a little later
it says so. The vehicle drifts 32 m off and comes back when there are fixes again.

A flight along legs, without a mission, has no modes and no doubts, so those lanes aren't there.

The Navigation tab has the errors of the navigation, between the bounds of 3 standard deviations that the filter claims:

![The errors of position, velocity and attitude in the same flight. The bounds open while there is no GNSS, and the errors of position and velocity stay between them.](../figures/view_navigation.png)

The log of [a boat](sail.md) has the same tabs.

The other tabs are described in
[strapdown's guide](https://github.com/jbrodovsky/strapdown-rs/blob/v2/docs/tool/view.md).

The log of a [drive](drive.md) has no autopilot's tab. Its tracks have the points that the lidar saw, too.

## While it is flown

Start the viewer first, and then the flight:

```bash
brant-view --follow target/demo/multirotor/flight.mcap
brant fly examples/demo/multirotor.toml
```

A simulated flight runs much faster than real time, so this one is over in seconds.

`--save flight.rrd` writes a file for the viewer, and `--connect` shows the flight in a viewer on another computer.

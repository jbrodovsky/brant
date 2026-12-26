# Sail

```bash
brant sail examples/sail.toml
```

`sail` is [`fly`](fly.md) for a boat. A small one with two propellers leaves its pier, goes round three corners in a current and in waves,
stays at the last one for two minutes, and comes back. It takes some seconds:

```text
The trip took 501.8 s.

item             part  until (s)  off the way, RMS (m)  largest (m)
1               waits       15.0                     -            -
1           casts off       15.0                     -            -
2         sails there       79.7                  0.42         0.83
3         sails there      136.4                  1.37         4.66
4         sails there      195.5                  0.67         2.64
5     holds its place      315.5                  3.98         4.88
5          turns back      315.5                     -            -
4          sails back      374.2                  1.16         2.63
3          sails back      433.6                  0.52         1.00
2          sails back      503.8                  0.71         1.33
1           is moored      513.8                  3.33         3.95


navigation error      RMS  largest  RMS in standard deviations
position (m)        0.773    2.212                        0.96
velocity (m/s)      0.118    0.349                        1.03
attitude (degrees)  0.746    2.742                        1.23

measurements   accepted  forced  rejected  unused
barometer         12536       0         8       0
magnetometer       5017       0         0       0
GNSS position       501       0         0       0
GNSS velocity       501       0         0       0

No part of the autopilot failed.
The log and the plots are in target/sail.
```

![The way from above: along three lines, a short stay at the end, and back along the same lines](../figures/sail.svg)

"Off the way" is where the boat truly was, not where it believed to be. The boat is the simulated Otter of Maritime Robotics, 2 m long. Its
model stays within 1 cm of the one that T. I. Fossen published. Neither has been compared with a real boat here.

The folder gets the plot above as `track.svg`, one of the speed and the heading as `speed-heading.svg`, and a log, `sail.mcap`. The log is
like that of a flight, so [`replay`](replay.md), [`outage`](outage.md), [`doctor`](doctor.md) and [the viewer](view.md) read it.
**The same config gives the same files, bit for bit, on the same machine.**

## The config

```toml
--8<-- "examples/sail.toml"
```

`[sensors]`, `[estimator]`, `[arming]`, `[guidance]` and `[output]` are [those of a flight](fly.md#the-config). There is no `[controller]`, because a
boat has no attitude to choose one for, and no wind, because the simulated boat doesn't feel it.

`brant setup sail` prints a file with every option. `--seed` and `--output` win over the file, and `--json FILE` writes the results for
other programs.

## The mission

It is [the same kind of file](../flight/missions.md) as for an aircraft. A boat leaves out the heights, holds its place where an aircraft
loiters, and is moored where an aircraft lands. [Boats](../flight/boats.md) has the details.

## The current

The boat goes at 1.5 m/s over the ground, and 2.8 m/s through the water at most. So a current of more than 1.3 m/s is refused:

```text
error: [source.current]: it flows at 1.6 m/s. The boat goes 2.8 m/s through the water at most, and its missions need 1.5 m/s over the ground against it
```

## What it leaves out

- **No wind, no shore, no shallows and no other boats.** The boat sees nothing.
- The sea doesn't get rougher near a coast, and the current is the same everywhere.
- **No submarines yet.** The only boat is the Otter.

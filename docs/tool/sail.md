# Sail

```bash
brant sail examples/sail.toml
```

`sail` is [`fly`](fly.md) for a boat. A small one with two propellers leaves its pier, goes round three corners in a current and in waves,
stays at the last one for two minutes, and comes back. It takes some seconds:

```text
The trip took 501.3 s.

item             part  until (s)  off the way, RMS (m)  largest (m)
1               waits       13.0                     -            -
1           casts off       13.0                     -            -
2         sails there       78.5                  0.40         0.98
3         sails there      134.9                  1.18         4.29
4         sails there      194.2                  0.73         2.70
5     holds its place      314.2                  3.94         4.88
5          turns back      314.2                     -            -
4          sails back      373.4                  1.14         2.79
3          sails back      433.2                  0.57         1.15
2          sails back      503.3                  0.68         1.30
1           is moored      513.3                  3.35         3.93


navigation error      RMS  largest  RMS in standard deviations
position (m)        0.774    2.211                        0.96
velocity (m/s)      0.118    0.311                        1.03
attitude (degrees)  0.982    3.719                        1.24

measurements   accepted  forced  rejected  unused
barometer         12524       0         9       0
magnetometer       5013       0         0       0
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

It is [the same kind of file](../concepts/missions.md) as for an aircraft. A boat leaves out the heights, holds its place where an aircraft
loiters, and is moored where an aircraft lands. [Boats](../learn/flight/boats.md) has the details.

## The current

The boat goes at 1.5 m/s over the ground, and 2.8 m/s through the water at most. So a current of more than 1.3 m/s is refused:

```text
error: [source.current]: it flows at 1.6 m/s. The boat goes 2.8 m/s through the water at most, and its missions need 1.5 m/s over the ground against it
```

## What it leaves out

- **No wind, no shore, no shallows and no other boats.** The boat sees nothing.
- The sea doesn't get rougher near a coast, and the current is the same everywhere.
- **No submarines yet.** The only boat is the Otter.

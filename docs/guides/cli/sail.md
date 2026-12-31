# Sail a simulated boat

Run a simulated surface vessel (the 2 m twin-propeller Otter) through a mission in a current and waves from a TOML config
file.

## Before you start

Install `brant` by following [Getting started](../../learn/getting-started.md#install). Use `examples/sail.toml` or generate a
starter file with [`brant setup sail`](setup.md).

## Steps

### Run a boat mission

1. Run `brant sail` with a boat config:

   ```bash
   brant sail examples/sail.toml
   ```

   Here is `examples/sail.toml`:

   ```toml
   --8<-- "examples/sail.toml"
   ```

2. Edit the config to change sensors, estimator, guidance, current, waves or the mission file. A boat uses the same
   [mission file format](../../concepts/missions.md) as an aircraft, ignoring heights, holding position where an aircraft
   loiters and mooring where an aircraft lands (see [Boats](../../learn/flight/boats.md)).

3. To sail without GNSS, leave out `[sensors.gnss]`: see [Choose any sensors](any-sensors.md). To sail without a place on the Earth, too, use `frame = "local"` in `[navigation]`, or `--planar`, as
   `examples/harbour.toml` does. [Choose the frame](navigation-frame.md) says what the trip needs then.

Override `--seed`, `--output` or `--json` on the command line; see the
[command-line reference](../../reference/cli.md#brant-sail) for all CLI options and the
[`sail` config reference](../../reference/config-sail.md) for all config keys, units and defaults.

### Plan a route around fences

Replace `[mission]` with `[route]` to set the destination and let Brant plan a route from the mooring and back.
Coordinates count north and east in metres from the mooring. Use `[[route.fence]]` to describe areas to stay in or
out of, using the same polygon format as a [mission](../../concepts/missions.md).

```toml
[route]
clearance_m = 5.0

[route.goal]
north_m = 30.0
east_m = 50.0
loiter_s = 20.0
```

### Use a recording or real sensors

Replay a boat log through one estimator:

```bash
brant sail --replay target/sail/sail.mcap --output target/sail-replay
```

To specify an estimator and keep the input path in a config, use `[source]` with `kind = "recording"` and `path`,
`[estimator]`, and `[output]`, as in [flight replay](fly.md#replay-a-flight). Replay writes `replay.mcap` and
`track.svg` in the output folder.

To record a connected IMU on Linux, with or without a GNSS receiver, use [`[source] kind = "hardware"`](../vehicle/hardware.md).
To locate pictures against a surveyed AprilTag map, add [`[sensors.tags]`](../extending/tags.md#locate-pictures-from-a-vehicle-config).

To change how the boat turns and keeps its speed, state the gains in `[vehicle.steering]`. What you leave out stays as it is:

```toml
[vehicle]
kind = "two-propellers"

[vehicle.steering]
heading_time_s = 3.0
turn_gain_n_m_s_per_rad = 130.0
speed_gain_n_s_per_m = 90.0
```

## Check the result

`brant sail` prints per-leg cross-track error (against true position), navigation error and measurement counts, and writes
`track.svg`, `speed-heading.svg` and `sail.mcap` to the output folder:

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

![The way from above: along three lines, a short stay at the end, and back along the same lines](../../figures/sail.svg)

**The same config produces the same files, bit for bit, on the same machine.**

With `[route]`, the output folder also contains the generated `mission.toml`.

The boat cruises at 1.5 m/s over the ground and 2.8 m/s through the water at most, so currents above 1.3 m/s are refused
before start:

```text
error: [source.current]: it flows at 1.6 m/s. The boat goes 2.8 m/s through the water at most, and its missions need 1.5 m/s over the ground against it
```

## Limits

- **Simulated model only.** The Otter model stays within 1 cm of T. I. Fossen's published model; neither has been compared
  with a real boat here.
- **No wind, shore, shallows or other boats.** The boat has no obstacle sensing, the current is uniform everywhere and
  waves do not change near a coast.
- **One vessel type.** Only the Otter surface vessel is simulated (no submarines and no `[controller]` attitude choice).

## Next

- Inspect `sail.mcap` with [`brant-view`](view.md) or [`brant doctor`](doctor.md).
- Read [Boats](../../learn/flight/boats.md) to program boat missions in Rust.
- Look up CLI options in the [command-line reference](../../reference/cli.md#brant-sail) and config keys in the
  [`sail` config reference](../../reference/config-sail.md).

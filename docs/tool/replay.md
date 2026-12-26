# Replay

`replay` runs a log through navigation filters again, so that you can compare them, or their settings, on one flight. It is strapdown's own
`strapdown replay`, so `brant` is all that you need to install.

It takes the log of `brant fly` or `record`, and not that of `drive`, whose robot has no IMU. A log of PX4 or ArduPilot goes through [`convert`](convert.md) first. The config names the
log and the filters:

```toml title="replay.toml"
--8<-- "examples/demo/replay.toml"
```

```bash
brant fly examples/demo/multirotor.toml
brant replay examples/demo/replay.toml
```

```text
estimator  segments  accepted  forced  rejected  unused  position NIS/DOF  velocity NIS/DOF
ekf               1       676       0         0       0             1.041             1.002
ukf               1       676       0         0       0             1.041             1.002

distance from the recorded fixes  fixes  RMS m  median m  95% m  max m
ekf                                 143    9.7       3.7   24.6   41.8
ukf                                 143    9.7       3.7   24.6   41.8

The log and the plots are in target/demo/replay.
```

- **Accepted, forced, rejected and unused** say what each filter made of the positions and velocities of GNSS.
- **NIS/DOF** is about 1 if the filter knows how wrong it is. It is larger if it is too sure of itself.
- **The second table** is there because the config withholds fixes. It has the distance from those that the filter didn't get. They have
  the errors of the receiver, so they aren't the truth.

The folder gets `replay.mcap`, with the solutions of each filter, and `track.svg`. [strapdown's guide](https://github.com/jbrodovsky/strapdown-rs/tree/v2/docs)
has every option of the config. `--json` writes the tables for a script, and [Python](python.md) gives them as a data frame.

# Fly with several GNSS receivers

Give a vehicle two or three GNSS receivers in `brant fly`, choose how the estimator uses them, and let one of them go wrong
in simulation to see what that does.

## Before you start

Install `brant` by following [Getting started](../../learn/getting-started.md#install) and have a mission config for
[`brant fly`](fly.md) (or use `examples/three-receivers.toml`).

## Steps

1. Say how many receivers there are. Each has errors of its own:

    ```toml
    [sensors.gnss]
    receivers = 3
    ```

2. Choose the `scheme` of the estimator:

    ```toml
    [estimator]
    kind = "ekf"
    scheme = "federated"
    ```

    | `scheme` | What it is | What it needs |
    |---|---|---|
    | `"single"` | one filter with all receivers. This is the default | any number of receivers |
    | `"federated"` | a filter for each receiver. Their solutions are joined, and one that contradicts the other two is left out | three receivers |
    | `"cascaded"` | a filter with the first receiver and all other sensors, whose solution goes to a second one with the other receivers once a second | two or three receivers, and `kind = "ekf"` |

3. Let a receiver go wrong. It says nothing of that:

    ```toml
    [source.gnss_drift]
    receiver = 0                     # the first one
    drift_ned_m_s = [0.5, 0, 0]      # further off by this much each second
    begin_s = 90
    ```

4. Fly the config (or the built-in example):

    ```bash
    brant fly examples/three-receivers.toml
    ```

See the [`fly` config reference](../../reference/config-fly.md) for all keys of `[sensors.gnss]`, `[estimator]` and `[source.gnss_drift]`.

## Check the result

The summary has the error of the position. These are the largest ones of the example, in which the receiver begins to drift after
90 s. In each cell, the first receiver drifts in one flight, and the second one in another:

| Drift | `single` | `federated` | `cascaded` |
|---|---|---|---|
| none | 1.5 and 2.0 m | 1.5 and 2.0 m | 2.5 and 2.2 m |
| 0.07 m/s | 8.9 and 5.7 m | 1.5 and 2.0 m | 2.5 and 3.7 m |
| 0.5 m/s | 83 and 5.8 m | 1.5 and 2.0 m | 2.5 and 3.2 m |
| 2 m/s | crashes, and 5.8 m | 1.5 and 2.0 m | 2.5 and 3.2 m |

**Three receivers in one filter don't protect it from one that is wrong.** If its fixes are rejected for long, the filter takes one of
them all the same, as it would from its only receiver. A federation leaves the receiver out.

The summary names the receiver that a federation has left out. In the example, whose first receiver goes off by half a metre each
second, that takes 17 s:

```text
GNSS receiver 0 contradicted the others or failed, and was left out from 107.0 s to the end.
```

`--json` has the same under `receivers_left_out`, and the log has it on `/extra/sources`. With [MAVLink](qgroundcontrol.md), the ground
station gets a text, and another one once the receiver agrees with the others again:

```text
GNSS receiver 0 contradicts the others or failed, and is left out
```

A vehicle that lacks what a scheme needs is refused before the flight:

```text
[estimator]: scheme: `federated` needs 3 GNSS receivers, and the vehicle has 1. Say so with `receivers` in `[sensors.gnss]`
```

## Limits

- **A cascade is for studies.** Its second filter has no magnetometer, and it only takes the solution of the first one if that makes it
  more certain. In the example, it left 504 of 506 of them unused, and its heading was worse than that of one filter.
- **Errors that last can't be averaged away, and the schemes differ in what they make of that.** In simulation, `lasting` in `[sensors.gnss]` gives
  each receiver an error of its own. A federation counts on that, so it is too sure of itself if real receivers share one, such as that of the
  ionosphere. One filter takes the error for the same in all of them. Ten simulated flights were about half as far off as it said.
- **A scheme with several filters is for one IMU.** With [several IMUs](multiple-imus.md), each has a filter with all receivers.
- **Another source of positions can't have the numbers 1 and 2.** With [MAVLink](qgroundcontrol.md), the number of a source is the component id of its sender.
- **The table is from two simulated flights in each cell**, not from real receivers. A drift of the second receiver was flown with another
  `seed` than one of the first.

## Next

- [Fly with several IMUs](multiple-imus.md).
- [Positions from outside](../extending/outside.md) for sources that are no GNSS receivers.

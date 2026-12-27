# Outage

`outage` takes GNSS away from a flight that you already have, and says how far off the navigation would have been. It reads the same
logs as [`doctor`](doctor.md): those of PX4 (`.ulg`), of ArduPilot (`.bin`) and of Brant (`.mcap`).

This flies the multirotor of [Getting started](../learn/getting-started.md) and looks into its log:

```bash
brant fly examples/demo/multirotor.toml
brant outage target/demo/multirotor/flight.mcap --plot target/outage.svg
```

```text
GNSS lost 28 times for 60 s, every 10 s in the air.

horizontal error in m after   half  9 in 10  worst  filter's own
1 s                            0.2      0.4    1.0           0.6
2 s                            0.3      0.7    1.1           0.6
5 s                            0.8      1.7    2.4           1.1
10 s                           2.4      5.0    8.9           3.1
20 s                           9.1     20.0   30.8          11.2
30 s                          21.2     48.2   66.8          26.5
60 s                         114.9    229.9  294.6         131.7

It is the distance from the same filter with all fixes, which takes itself to be 0.5 m off.
```

So 30 s after the loss, the filter was less than 21 m off in half of the cases, and less than 48 m in nine of ten.

![The horizontal error over the time since the loss: half of the losses, nine in ten, the worst, and what the filter says itself](../figures/outage.svg)

**One loss says little,** as the drift depends on what the vehicle does at that time. So `outage` takes GNSS away again and again, each
time from a filter that had all fixes until then.

**The last column is what the filter says itself.** If it is far below the others, the filter is too sure of itself. Its settings for the
noise of the IMU don't fit then, as on a vehicle that shakes a lot.

| Option | What it does | Without it |
|---|---|---|
| `--length-s` | how long each loss is | 60 |
| `--every-s` | the time from the beginning of one loss to that of the next | 10 |
| `--plot` | draws the errors into an SVG file | no plot |
| `--json` | writes the errors of every second into a file for other programs | no file |
| `--gnss-delay-s` | how long a fix was on its way, for PX4 and ArduPilot | what the log says, as for [`convert`](convert.md) |

## What it does

A filter runs through the log with all fixes. After its first 30 s, a copy of it goes on without GNSS every 10 s, on the same data of the
IMU. The error is the horizontal distance between the two.

- **Only losses that are in the air from beginning to end count,** if the log says when that was.
- **If the log itself has no fix for more than 2 s,** the losses at that time are left out, as nobody knows where the vehicle was.
- **The same log gives the same numbers each time.** Ten minutes of flight at 250 Hz take one or two seconds.

## How far to trust it

- **It is about our filter, not the one on board.** It is the EKF of `strapdown` with its default settings. What PX4 or ArduPilot would
  have done isn't in their logs.
- **It uses the IMU alone.** A barometer, a magnetometer or an airspeed sensor would keep the error smaller.
- **All fixes aren't the truth.** The filter that has them is as good as the receiver, and the last line says what it thinks of itself.
  That matters in the first seconds after a loss, and hardly at all later.
- **Losses that overlap aren't independent.** With 28 of them in one flight, nine in ten is a rough number, and the worst is only the worst
  of this flight.

The flight above really was without GNSS for 30 s, and there the truth is known: its position was up to 32 m off at the end. That is
between half and nine in ten of the table.

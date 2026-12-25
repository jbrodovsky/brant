# Convert

`convert` turns a flight log of PX4 or ArduPilot into one that
[`strapdown replay`](https://github.com/jbrodovsky/strapdown-rs/tree/v2) can run through other filters. So you can try a filter
of your own, or other noise settings, on flights that you already have:

```bash
cargo run --release -p brant-cli -- convert flight.ulg -o target/flight.mcap
```

It prints what it wrote. This is a public log of PX4:

```text
segments: 1
IMU samples: 24440 at 250 Hz
gaps: 0
GNSS fixes: 488
dropped fixes: 47
skipped samples: 0
GNSS delay: 110 ms (EKF2_GPS_DELAY)
heights: above the ellipsoid
```

Then name the file in a config for strapdown's own tool:

```toml
[source]
kind = "recording"
path = "target/flight.mcap"

[[estimator]]
kind = "ekf"

[output]
folder = "target/replay"
```

## What is in it

The new log has the data of the IMU and the fixes of the first GNSS receiver.

- **Start:** a filter starts 2 s before the first take-off, because the autopilot's heading is at its best then. If nothing says
  when the vehicle flew, it starts at the first fix. The position and velocity are from the fix, and the attitude is what the
  autopilot's estimator had.
- **Holes:** a hole of up to 1 s in the data of the IMU is a gap, which a filter crosses on its own. After a longer one, a filter
  starts anew. Each start begins a segment.
- **Delay:** a fix is put at the time at which it was measured, not at which the autopilot got it. The delay is the one that the
  autopilot was told. `--gnss-delay-s` sets another, which helps with ArduPilot: its logs often don't have one.
- **Accuracy:** each fix has what the receiver says of it. What it doesn't say counts as 15 m, 1000 m of height or 100 m/s.

## How far to trust it

On 188 public logs of PX4, strapdown's EKF ran with its default settings. PX4 logged its own position in 181 of them. In half of
these flights, the two horizontal positions were less than 0.13 m apart for half of the time. In 9 of 10, it was less than 0.51 m.

![Share of the flights whose distance from PX4's own position is below a limit, for half and for 95 % of the time](../figures/convert_difference.svg)

PX4's position isn't the truth, and both filters used the same receiver. So this shows that the conversion is right, and not which
filter is better.

- **ArduPilot logs its IMU slowly** unless told otherwise, often at 25 Hz. That misses most of how a multirotor moves, and
  `convert` says so. Set it to log the IMU faster before you fly.
- **No antenna offset is written.** If the antenna is far from the autopilot, set `gnss_lever_arm_m` for the estimator.
- **Without GNSS, there is nothing to start from.** 50 of the 243 logs never had a fix.
- Barometer, magnetometer and airspeed are left out.

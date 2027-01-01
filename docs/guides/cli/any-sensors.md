# Choose any sensors

Fly, sail or drive with the sensors that you have. None is required but the IMU of an aircraft or a boat: no command and no arming check
asks for GNSS, a magnetometer or anything else. What counts is how certain the vehicle is of its own state, and you say how certain that
has to be.

**Give it something that shows its position if you can:** GNSS, motion capture, tags or another program. Without that, its position gets
more uncertain all the time, and every command warns you.

## Steps

### Leave a sensor out

A section is a sensor that is on board. Without `[sensors.gnss]`, there is no GNSS:

```toml
[sensors.imu]

[[sensors.odometry]]
kind = "visual"
```

### Say what nothing measures

A vehicle that waits finds its place and its heading with its sensors. What they don't show, it is told. The simulator tells it
`[source.start]`, a bit wrong, as a person would. Say how far off it can be:

```toml
[start_uncertainty]
position_m = 1.0     # without GNSS. 2 m if you leave it out
heading_deg = 2.0    # without a magnetometer
```

Without `heading_deg`, the heading is unknown: 104 degrees is the standard deviation of a direction of which nobody knows anything.
The vehicle then stays on the ground, and says why:

```text
error: on the ground, at 120.000 s: the vehicle doesn't get ready: the heading at the start is uncertain by 104 degrees, and 30 are allowed. Add `[sensors.mag]`, or a gyroscope that is good enough to find north, such as `model = "navigation"` in `[sensors.imu]`. Or say how well you know `course_deg` with `heading_deg` in `[start_uncertainty]`. Or allow more with `heading_deg` in both `[arming]` and `[failsafe]`.
```

The limit for that is 30 degrees or that of `[arming]`, whichever is more, because GNSS can bring less than 30 degrees down while the vehicle waits.

### Find north with a good gyroscope

A gyroscope of the `tactical`, `navigation` or `strategic` grade feels how the Earth turns, and that shows the vehicle where north is while
it stands. It needs neither a magnetometer nor a stated heading:

```toml
[sensors.imu]
model = "navigation"

[sensors.gnss]
```

The better the gyroscope, the sooner it is ready. This is how long simulated multirotors at 45° north waited until they took off:

| `model` | `noise_scale` | Ready after |
|---|---|---|
| `navigation` | 5, the default | 13 s |
| `tactical` | 1, on a mount that doesn't shake | 18 s |
| `tactical` | 5 | 398 s |

It waits for up to 10 minutes, until the heading is a tenth better than `heading_deg` in `[arming]`. A gyroscope that couldn't get there is
not used for this, and the heading is then unknown, as above. That is so for every small MEMS gyroscope, and for others near the poles.

### Set the limits

Two sections have the largest standard deviations that you accept. `[arming]` is for a vehicle that waits, and `[failsafe]` for one on its
way:

```toml
[arming]
position_m = 3.0
heading_deg = 15.0

[failsafe]
position_m = 20.0
lasting_s = 5.0      # for so long before it acts
```

What you leave out is the limit of the vehicle:

| | Aircraft | Boat | Multirotor in a local frame | Boat in a local frame | Robot |
|---|---|---|---|---|---|
| `[arming]` `position_m` | 3 | 3 | 0.1 | 3 | 0.47 |
| `height_m` | 5 | 5 | 0.15 | 5 | |
| `velocity_m_s` | 0.5 | 0.5 | 0.2 | 0.5 | 0.5 |
| `tilt_deg` | 2 | 2 | 2 | 2 | |
| `heading_deg` | 15 | 15 | 10 | 15 | 15 |
| `[failsafe]` `position_m` | 50 | 10 | 0.15 | 2 | 0.51, or 50 on open ground |
| `height_m` | 20 | 20 | 0.25 | 20 | |
| `velocity_m_s` | 5 | 5 | 0.5 | 0.5 | 1, or 5 on open ground |
| `tilt_deg` | 5 | 5 | 5 | 5 | |
| `heading_deg` | 45 | 45 | 20 | 20 | 20, or 45 on open ground |
| `lasting_s` | 5 | 5 | 1 | 1 | 5 |

A limit in `[failsafe]` that is less than its counterpart in `[arming]` is refused, because the vehicle would set out and be lost at once.

### Sail without GNSS

`examples/sail-without-gnss.toml` is a boat with an IMU, a barometer, a magnetometer and a camera that shows its speed over the ground:

```bash
brant sail examples/sail-without-gnss.toml
```

It does its whole trip and comes back:

![The way of the boat from above. It follows its mission for more than eight minutes without GNSS](../../figures/sail-without-gnss.svg)

## Check the result

The summary says when the navigation was lost:

```text
A failsafe at 50.9 s: the navigation is lost: the position is too uncertain
```

This is how far simulated vehicles got with the usual limits and a small IMU that shakes. Each row is a single flight or trip without wind, and
the times count from the take-off:

| Sensors | Multirotor | Fixed-wing | Boat |
|---|---|---|---|
| IMU, barometer and magnetometer, and airspeed for the fixed-wing | lost after 39 s, landed | lost after 52 s, landed | lost after 21 s |
| IMU alone, told its heading | lost after 38 s, [landed hard](#without-a-height) | lost after 37 s, [landed hard](#without-a-height) | lost after 21 s |
| IMU, barometer and visual odometry, told its heading | came back, 1.2 m from its place | | |
| IMU, barometer, magnetometer and visual odometry | | | came back, 6 m off |

### Without a height

Without a barometer or GNSS, an aircraft soon doesn't know how fast it sinks. Outdoors, a range finder doesn't change that. Once its navigation is lost:

- **A multirotor sinks faster than it otherwise would,** by as much as its navigation may be wrong. On the ground it switches its motors off once
  its speed stays the same for half a second.
- **A fixed-wing sinks slowly with its motor on,** wings level and without a flare, and faster after a minute. When something brakes it, and every 10 s, it switches
  the motor off for a second to see if that is the ground. On ice, which hardly brakes, it slides on with its motor for up to 10 s at a time.

This is how hard simulated aircraft touched the ground that flew 60 m high with an IMU alone, in 12 flights each in still air, in steady wind
of 6 m/s and in moderate gusts:

| | Down, in m/s | After the navigation was lost |
|---|---|---|
| Multirotor | 2.6 to 5.0, mostly 3.9 | 6 to 38 s |
| Fixed-wing | 0.8 to 4.2, mostly 2.0 | 15 to 58 s |

From 150 m, nine fixed-wings in gusts came down at up to 5.7 m/s, after 61 to 98 s.

**Don't fly low like this.** The failsafe waits until the height is uncertain by 20 m or the position by 50 m. In flights only 30 m high, 4 of 12 multirotors hit the
ground before that. A lower `height_m` in `[failsafe]` brings them down sooner.

## Limits

- **An aircraft without anything that shows its height comes down hard,** and only the failsafe brings it down at all. See
  [Without a height](#without-a-height). `brant fly` warns of it.
- **The vehicle goes by what its navigation says of itself.** If you tell it a start or a noise that is better than the truth, no limit helps.
- **With an unknown heading, it sets out in any direction.** In 16 simulated flights without wind and with GNSS, it was told a heading that was off
  by 104 degrees. All found their heading once they moved, and landed. Until then, a fixed-wing was up to 57 m away from where it took itself to
  be.
- **A robot on wheels can't use a magnetometer or a barometer yet,** and needs its lidar and something that shows how it moves. An aircraft in a local frame has no use for visual
  odometry yet.
- **A recording from real hardware needs an IMU**, and to navigate also a receiver, motion capture or a stated place. See
  [Record real sensors](../vehicle/hardware.md).

## Next

- [Start while it moves](../extending/alignment.md), if the vehicle can't stand still.
- [Sources of positions](../extending/outside.md) for motion capture and other programs.
- [Choose the frame](navigation-frame.md) for a room or a harbour, which are nowhere on the Earth.
- [Drive outdoors](drive.md#drive-outdoors), with GNSS or without.

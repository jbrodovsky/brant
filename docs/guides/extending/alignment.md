# Start while it moves

Give a vehicle that can't stand still its first position, attitude and heading. A boat on the water never lies still, and a vehicle
without a magnetometer doesn't know at rest where it points.

## Before you start

You need a source checkout of Brant with Rust, and a vehicle that is commanded by a `Commander`. It needs an IMU and GNSS that also
measures the velocity.

Choose how your vehicle finds its start:

| The vehicle | What it needs beside an IMU | The part |
|---|---|---|
| stands for 10 s | something that shows the position, and a magnetometer or a stated heading | `Alignment` |
| stands, and has a tactical gyroscope or a better one | something that shows the position | `Alignment` with `HeadingOrigin::EarthRate` |
| can't stand, or doesn't know its heading at rest | GNSS with velocities | `SelfAlignment` |
| is in a room or a hall | something that shows its pose there | `LocalAlignment` |

## Steps

### Take the alignment for both

A `SelfAlignment` is an `Alignment` that also finds the start from the movement. The IMU shows how the vehicle accelerates in its own
axes, and GNSS shows how it accelerates over the ground. The angle between the two is the heading:

```rust
--8<-- "crates/brant-examples/examples/boat_by_hand.rs:alignment"
```

With `HeadingOrigin::EarthRate`, nobody states a heading. This boat has a small IMU that can't feel how the Earth turns, so it has to move.

### Give it to the commander

```rust
--8<-- "crates/brant-examples/examples/boat_by_hand.rs:commander"
```

**Call `check_every` with a second.** The alignment does most of its work when it is asked for a start, and by default the commander asks
at every step.

### Move it by hand

A disarmed vehicle never moves its own actuators. So somebody has to steer until the commander says that it is ready:

```rust
--8<-- "crates/brant-examples/examples/boat_by_hand.rs:hand_over"
```

Here, `by_hand` stands for the remote control. **Speed up, brake or turn:** going straight at the same speed shows no heading. Until it is
enough, `ready` says how uncertain the heading still is.

## Check the result

```bash
cargo run --release -p brant-examples --example boat_by_hand
```

```text
  0.0 s: there aren't 2 s of IMU data yet
  2.0 s: GNSS has been heard for only 0 s, and has to be for 5 s, at least once every 5 s
  3.0 s: GNSS has been heard for only 1 s, and has to be for 5 s, at least once every 5 s
  4.0 s: GNSS has been heard for only 2 s, and has to be for 5 s, at least once every 5 s
  5.0 s: GNSS has been heard for only 3 s, and has to be for 5 s, at least once every 5 s
  6.0 s: GNSS has been heard for only 4 s, and has to be for 5 s, at least once every 5 s
  7.0 s: no heading: it is uncertain by 27 deg until the vehicle speeds up, brakes or turns more
  8.0 s: no heading: it is uncertain by 23 deg until the vehicle speeds up, brakes or turns more
  9.0 s: no heading: it is uncertain by 16 deg until the vehicle speeds up, brakes or turns more
 10.0 s: no heading: it is uncertain by 13 deg until the vehicle speeds up, brakes or turns more
 11.0 s: no heading: it is uncertain by 11 deg until the vehicle speeds up, brakes or turns more
 12.0 s: no heading: it is uncertain by 10 deg until the vehicle speeds up, brakes or turns more
 13.0 s: ready, so it takes over
 13.0 s: takeoff
         its heading is off by 2.2 degrees
 14.0 s: mission
129.0 s: return
258.4 s: land
4.7 m from where it took over
```

![Somebody steers the boat in a slalom to the west. Then it turns round, and follows its mission on its own](../../figures/boat_by_hand.svg)

In 16 runs with different noise, the boat took over after 11 to 15 s. Its heading was off by up to 17 degrees then, and every boat did its
whole mission.

`brant fly` and `brant sail` do the same when they [record real sensors](../vehicle/hardware.md).

## Limits

- **This has only been tried in simulation.**
- **The heading is only good to about 10 degrees at first.** It gets better with every turn after that.
- **It works with a single IMU.** Several IMUs need a `RedundantAlignment`, for which the vehicle has to stand.
- **An aircraft has to be in the air for this,** or roll on the ground, so the simulated missions of `brant fly` still begin at rest.

## Next

- [Sources of positions](outside.md): motion capture and other programs, also for the start.
- [Choose any sensors](../cli/any-sensors.md): find north with a good gyroscope, and say how certain the vehicle has to be.
- [Missions and failsafes](../../concepts/missions.md): what the commander checks before it arms.

# Robots on wheels

A small robot in a room has no GNSS, and may have no IMU. **It needs only something that shows how it moves**: wheel
encoders, a camera, an IMU, or two of them. The autopilot is the same whichever it is, and the same that flies aircraft.

## The parts

| Part | On a robot | On an aircraft |
|---|---|---|
| Estimator | `PlanarNavigator` | `Ins` |
| Path law | any `CourseLaw` | the same ones |
| From the motion to a demand | `TurnToHeading` | an `AttitudeLaw` |
| Vehicle | `DifferentialRobot`, with one driven wheel on each side | `Multirotor`, `FixedWing` |
| Actuators | a speed for each wheel | rotor speeds, or surfaces and a throttle |

```rust
--8<-- "crates/brant-examples/examples/on_wheels.rs:parts"
```

The motor drives have to hold the speed of their wheels. A rover that takes a force or a torque instead needs a
[`Vehicle` of its own](../extending/parts.md#vehicles-that-dont-fly), with `PidSteering`.

## The loop

```rust
--8<-- "crates/brant-examples/examples/on_wheels.rs:loop"
```

On a real robot, your drivers make the events: `Odometry` for encoders or a camera, `Imu`, and `Position` and `Heading` for
what sees the robot from outside. 
[strapdown's page on flat ground](https://github.com/jbrodovsky/strapdown-rs/blob/v2/docs/navigation/flat-ground.md) says which sensor gives which event. `DifferentialDrive`
makes an `Odometry` event from the speeds of two wheels.

**A clock calls `step`**, such as 100 times a second, whether or not an event has come.

## Example

```bash
cargo run --release -p brant-examples --example on_wheels
```

One robot drives three laps of 9.8 m at 0.3 m/s, four times. Only its sensors change:

```text
Largest distance from the track in centimetres:
               lap 1   lap 2   lap 3
      wheels     7.4    10.9    22.5
      camera     3.3     6.3    13.0
 wheels+tags     5.6     4.1     5.3
   IMU+mocap     0.6     0.6     0.6
```

![Four robots on an oval track. With wheels or a camera alone, the laps drift off. With tags or motion capture, they stay on it.](../figures/on_wheels.svg)

This is one run, and simulated. The wheels are off by about 0.5% and don't slip otherwise, so expect more drift from real
ones.

## What to look out for

- **Without fixes the robot drifts off**, because it doesn't know that its estimate does. Only a fix can tell it: motion
  capture, a tag of known place, or GNSS.
- **It needs odometry or an IMU.** Positions and headings correct the estimate, but don't count as motion, however often they
  come. With motion capture alone, the robot stops.
- **If nothing shows its motion for a quarter of a second, it stops**, and `Status::state` says why. It goes on when the sensor
  is back. If it has two such sensors, it goes on with one. `longest_silence` in `PlanarConfig` sets this time.
- **It may roll for as long before its first sensor event**, on the start that you gave it. Give it no leg and no command until
  its sensors work.
- **Lower `AutopilotConfig::outside` for motion capture.** The default takes no position for better than 0.5 m, which is right
  beside GNSS.
- **It sees no obstacles**, and flies no `Mission` yet. Give it one leg after another, or a `HeadingSpeed` to hold.
- **The floor has to be level.**
- Nothing of this has driven a real robot yet.

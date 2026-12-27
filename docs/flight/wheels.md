# Robots on wheels

A small robot in a room has no GNSS, and may have no IMU. To follow a path, **it needs only something that shows how it moves**: wheel
encoders, visual odometry, an IMU, motion capture, or some of them. The autopilot is the same whichever it is, and the same that flies aircraft.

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
[`Vehicle` of its own](../guides/extending/parts.md#vehicles-that-dont-fly), with `PidSteering`.

## The loop

```rust
--8<-- "crates/brant-examples/examples/on_wheels.rs:loop"
```

On a real robot, your drivers make the events: `Odometry` for encoders or visual odometry, `Imu`, and `Position` and `Heading` for
what sees the robot from outside. 
[strapdown's page on flat ground](https://github.com/jbrodovsky/strapdown-rs/blob/v2/docs/navigation/flat-ground.md) says which sensor gives which event. `DifferentialDrive`
makes an `Odometry` event from the speeds of two wheels.

**A clock calls `step`**, such as 100 times a second, whether or not an event has come.

## Example

```bash
cargo run --release -p brant-examples --example on_wheels
```

One robot drives three laps of 9.8 m at 0.3 m/s, five times. Only its sensors change:

```text
Largest distance from the track in centimetres:
               lap 1   lap 2   lap 3
      wheels     7.4    10.9    22.5
 visual odo.     3.3     6.3    13.0
 wheels+tags     5.6     4.1     5.3
   IMU+mocap     0.6     0.6     0.6
       mocap     0.6     0.6     0.7
```

![Five robots on an oval track. With wheels or visual odometry alone, the laps drift off. With tags or motion capture, they stay on it.](../figures/on_wheels.svg)

This is one run, and simulated. Of the visual odometry, only the result is simulated: speeds and a turn rate with noise. No
images are involved. The wheels are off by about 0.5% and don't slip otherwise, so expect more drift from real
ones.

## Whole missions

Outdoors, a `Commander` takes the robot through a whole [mission](missions.md), from disarmed to disarmed. For this it needs what an
aircraft needs: an IMU, and GNSS or another source of positions. A `DifferentialRobotPilot` says how a robot drives each part of a mission:

```rust
--8<-- "crates/brant-examples/examples/rover_mission.rs:pilot"
```

**It takes the same mission as an aircraft, and leaves out the heights.**

| In the mission | What the robot does |
|---|---|
| Take-off | goes on at once |
| Waypoint, return | drives there in a straight line, slows down before it, and goes on when it has been there for a moment |
| Loiter | stands for that time |
| Land | stands, and is disarmed |

**`arrival_distance` has to fit the navigation.** The robot has arrived when it is closer than this for `still_time`. Take at least four
times what the position usually jumps at a fix, or it turns round and round to get there. In the example below, that is 0.2 m, because the filter
weighs each fix against the IMU, so 1 m will do. The robot stops about half of it from the place, on top of the error of the navigation.

**When its navigation is lost, it stops.** It waits for up to `waiting_time`, and goes on if the navigation comes back. If not, it is
disarmed. An aircraft can't just stop, so its limit is a position that is uncertain by 50 m. Give a robot a lower one:

```rust
--8<-- "crates/brant-examples/examples/rover_mission.rs:limits"
```

```bash
cargo run --release -p brant-examples --example rover_mission
```

The robot drives round a house, which is a [fence](missions.md#failsafes). GNSS is gone from 100 s to 170 s:

```text
  0.0 s: finds out where it stands
 12.0 s: ready, so it is armed
 12.0 s: takeoff
 12.0 s: mission
114.4 s: descend, because the navigation is lost: the position is too uncertain
170.0 s: mission
305.0 s: land
306.0 s: disarmed
1.2 m from where it started
```

![A robot drives round a house along the lines of its mission. On the far side it stops for lack of GNSS, and then goes on.](../figures/rover_mission.svg)

The names of the modes are those of an aircraft: in `descend`, the robot stands. GNSS is only good to 1.5 m along each axis here, so the robot is
beside its line by up to about that much.

## What to look out for

- **Without fixes the robot drifts off**, because it doesn't know that its estimate does. Only a fix can tell it: motion
  capture, a tag of known place, or GNSS.
- **Motion capture is enough by itself, and a tag now and then isn't.** Positions and headings show the motion while both come
  often: for an eighth of a second at least, without a gap of a quarter. The time that a fix is on its way counts towards
  that gap. With rarer fixes, the robot also needs odometry or an IMU, or it stops.
- **If nothing shows its motion for a quarter of a second, it stops**, and `Status::state` says why. It goes on when the sensor
  is back. If somebody stands in the way of the only motion capture, it stops too. If it has two such sensors, it goes on with
  one. `longest_silence` in `PlanarConfig` sets this time.
- **It may roll for as long before its first sensor event**, on the start that you gave it. Give it no leg and no command until
  its sensors work.
- **Lower `AutopilotConfig::outside` for motion capture.** The default takes no position for better than 0.5 m, which is right
  beside GNSS.
- **It sees no obstacles.** With a lidar, a [`CollisionGuard`](../learn/rooms/guard.md) stops it before them. An aircraft
  flies over a house, and the robot drives into it, so plan its mission for the ground, with fences.
- **A mission doesn't use the wheel encoders.** It navigates with the IMU and GNSS as an aircraft does. The `PlanarNavigator` that uses
  encoders can't start a mission yet.
- **The floor has to be level.**
- Nothing of this has driven a real robot yet.

# Robots on wheels

Follow an indoor oval track with five different sensor sets using `PlanarNavigator`, then drive an outdoor mission round
a house through a GNSS outage.

## Before you start

Have a source checkout with Rust installed and read [Flight](index.md).
For how the parts compare to an aircraft, how sensor silence is handled, and how `arrival_distance` works, see
[How a robot on wheels navigates and holds position](../../concepts/wheels.md).

## Steps

### Wire the parts and loop

Build a `DifferentialRobot` with `PlanarNavigator` and `TurnToHeading`:

```rust
--8<-- "crates/brant-examples/examples/on_wheels.rs:parts"
```

Feed sensor events into the clock-driven loop:

```rust
--8<-- "crates/brant-examples/examples/on_wheels.rs:loop"
```

On a real robot, your drivers make the events: `Odometry` for encoders or visual odometry, `Imu`, and `Position` and
`Heading` for what sees the robot from outside.
[strapdown's page on flat ground](https://github.com/jbrodovsky/strapdown-rs/blob/main/docs/navigation/flat-ground.md)
says which sensor gives which event. `DifferentialDrive` makes an `Odometry` event from the speeds of two wheels.

### Compare five sensor sets on a track

Run the `on_wheels` example. One robot drives three laps of 9.8 m at 0.3 m/s, five times, changing only its sensors:

```bash
cargo run --release -p brant-examples --example on_wheels
```

### Whole missions

Outdoors, a `Commander` takes the robot through a whole [mission](../../concepts/missions.md), from disarmed to disarmed.
For this it needs an IMU and GNSS (or another source of positions), plus a `DifferentialRobotPilot`:

```rust
--8<-- "crates/brant-examples/examples/rover_mission.rs:pilot"
```

Give the robot a tighter lost-position limit than an aircraft's 50 m:

```rust
--8<-- "crates/brant-examples/examples/rover_mission.rs:limits"
```

Run the outdoor mission example. The robot drives round a house (a [fence](../../concepts/missions.md#failsafes)), and
GNSS is gone from 100 s to 170 s:

```bash
cargo run --release -p brant-examples --example rover_mission
```

## Check the result

`on_wheels` prints the largest distance from the oval track for each sensor set:

```text
Largest distance from the track in centimetres:
               lap 1   lap 2   lap 3
      wheels     7.4    10.9    22.5
 visual odo.     3.3     6.3    13.0
 wheels+tags     5.4     7.0     5.0
   IMU+mocap     0.7     0.5     0.7
       mocap     0.5     0.6     0.6
```

![Five robots on an oval track. With wheels or visual odometry alone, the laps drift off. With tags or motion capture, they stay on it.](../../figures/on_wheels.svg)

`rover_mission` prints the mode transitions as the robot stops during the GNSS outage and resumes when fixes return:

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

![A robot drives round a house along the lines of its mission. On the far side it stops for lack of GNSS, and then goes on.](../../figures/rover_mission.svg)

The mode names are those of an aircraft: in `descend`, the robot stands still. GNSS is only good to 1.5 m along each axis
here, so the robot is beside its line by up to about that much.

## Limits

- **Simulated only.** Nothing of this has driven a real robot yet. `on_wheels` is one simulated run; for visual odometry,
  only noisy speeds and turn rates are simulated (no images). The simulated wheels are off by about 0.5% and do not slip
  otherwise, so expect more drift from real wheels.
- **Without fixes the robot drifts off**, because it doesn't know that its estimate does. Only a fix can tell it: motion
  capture, a tag of known place, or GNSS.
- **Motion capture is enough by itself, and a tag now and then isn't.** Positions and headings show motion while both come
  often (for an eighth of a second at least, without a gap of a quarter, including latency). With rarer fixes, the robot
  also needs odometry or an IMU, or it stops.
- **If nothing shows its motion for a quarter of a second, it stops**, and `Status::state` says why (`longest_silence` in
  `PlanarConfig`). It may roll for as long before its first sensor event, so give it no leg or command until its sensors work.
- **Lower `AutopilotConfig::outside` for motion capture.** The default takes no position for better than 0.5 m, which is
  right beside GNSS.
- **It sees no obstacles.** With a lidar, a [`CollisionGuard`](../rooms/guard.md) stops it before them. An aircraft
  flies over a house, and the robot drives into it, so plan its mission for the ground, with fences.
- **A mission doesn't use the wheel encoders.** It navigates with the IMU and GNSS as an aircraft does. `PlanarNavigator`
  cannot start a mission yet.
- **The floor has to be level.**
- **Motor drives must hold wheel speed.** A rover that takes a force or a torque instead needs a
  [`Vehicle` of its own](../../guides/extending/parts.md#vehicles-that-dont-fly), with `PidSteering`.

## Next

- [Boats](boats.md): sail a two-propeller boat through a mission in a current.
- [How a robot on wheels navigates and holds position](../../concepts/wheels.md): parts, clock loop, silence handling and arrival hysteresis.
- [Missions and failsafes](../../concepts/missions.md): lifecycle and failsafe rules.
- [Flight settings](../../reference/flight-settings.md): `PlanarConfig`, `DifferentialRobotManoeuvres` and `AutopilotConfig`.

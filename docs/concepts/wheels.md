# How a robot on wheels navigates and holds position

A small robot in a room has no GNSS and may have no IMU. To follow a path, it needs only something that shows how it
moves—wheel encoders, visual odometry, an IMU, motion capture, or a combination—while using the same autopilot structure
as an aircraft.

## Explanation

### Parts compared to an aircraft

| Part | On a robot | On an aircraft |
|---|---|---|
| Estimator | `PlanarNavigator` | `Ins` |
| Path law | any `CourseLaw` | the same ones |
| From motion to demand | `TurnToHeading` | an `AttitudeLaw` |
| Vehicle | `DifferentialRobot` (one driven wheel on each side) | `Multirotor`, `FixedWing` |
| Actuators | a speed for each wheel | rotor speeds, or surfaces and a throttle |

`DifferentialRobot` assumes the motor drives hold the commanded wheel speeds. A rover commanded by force or torque instead
needs a custom [`Vehicle`](../guides/extending/parts.md#vehicles-that-dont-fly) with `PidSteering`.

### Clock-driven loop and sensor silence

A clock calls `step` (for example 100 times per second), whether or not a sensor event has arrived.

- **Motion capture vs. occasional tags.** Positions and headings show motion while both arrive frequently—for at least an
  eighth of a second, without a gap of a quarter second (latency counts toward that gap). With rarer fixes, the robot also
  needs odometry or an IMU, or it stops.
- **When sensors fall silent.** If nothing shows the robot's motion for `longest_silence` (default a quarter of a second
  in `PlanarConfig`), there is no state, the robot stops, and `Status::state` reports why. It resumes when a sensor
  returns. With two motion sensors, it continues on the remaining one.

### Missions and arrival hysteresis

Outdoors, a `Commander` runs a `DifferentialRobotPilot` through the same `Mission` format as an aircraft, ignoring heights:

| In the mission | What the robot does |
|---|---|
| Take-off | goes on at once |
| Waypoint, return | drives there in a straight line, slows down before it, and goes on when it has been there for `still_time` |
| Loiter | stands for that time |
| Land | stands, and is disarmed |

Because the navigation estimate jumps slightly at each fix, a robot at the edge of `arrival_distance` would step in and
out of the zone. `DifferentialRobotPilot` therefore drives on until half of `arrival_distance` remains, and counts as
arrived once it stays within `arrival_distance` for `still_time`. Set `arrival_distance` to at least four times the
typical position jump at a fix (in the rover example, the filter smooths fixes against the IMU to about 0.2 m, so 1 m
suffices).

When navigation is lost, the robot stops (`descend` mode) and waits up to `waiting_time` for navigation to recover before
disarming. Because a robot can safely stop, give it a tighter `lost_limits` threshold than an aircraft's 50 m.
`brant drive` stops at about 0.5 m: beyond that, the robot could be on the other side of a wall, or miss a door that is 1 m wide.

## Limits

- **Drift without fixes.** Without external fixes (motion capture, known tags or GNSS), dead-reckoning drift goes unnoticed.
- **No obstacle avoidance.** The autopilot sees no obstacles; pair it with a [`CollisionGuard`](../learn/rooms/guard.md) and
  plan outdoor missions with geofences. In rooms, a planner that sees them can
  [steer](missions.md#from-arming-to-disarming) the robot while it holds, as in [`brant drive`](../guides/cli/drive.md).
- **Outdoor missions do not use wheel encoders yet.** The outdoor example navigates with IMU and GNSS. With a `PlanarNavigator`, a
  `Commander` runs missions [in a local frame](../guides/extending/outside.md#start-without-a-place-on-the-earth).
- **Level floor assumed.** All results are from simulation; nothing here has driven a real robot yet.

## Related pages

- [Robots on wheels](../learn/flight/wheels.md): run the `on_wheels` and `rover_mission` examples.
- [Missions and failsafes](missions.md): mission layers, failsafe table and geofences.
- [When a part fails](failures.md): how missing states stop a robot.
- [Flight settings](../reference/flight-settings.md): `PlanarConfig`, `TurnToHeading` and `DifferentialRobotManoeuvres`.

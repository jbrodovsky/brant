# Flight settings

Lookup reference for the Rust-API settings in `brant-flight` and `strapdown` that are used across the Flight tutorials and
not covered by CLI config files. For CLI config files, see [Fly](../guides/cli/fly.md), [Drive](../guides/cli/drive.md) and
[Sail](../guides/cli/sail.md).

## Entries

### Preset vehicles

A part's settings depend on the other parts—for example, the attitude controller must be faster than position control.
Three modules in `brant_flight` supply matched sets of settings that have been flown together in simulation:

| Module | Vehicle | What it supplies |
|---|---|---|
| `brant_flight::x500` | Simulated 2 kg quadrotor | `properties()`, `response()`, attitude, path-law and manoeuvre settings |
| `brant_flight::aerosonde` | Simulated 2.9 m fixed-wing | `properties()`, `response()`, `path_laws()`, attitude and landing procedures |
| `brant_flight::otter` | Simulated 2 m two-propeller boat | `properties()`, steering, path-law and manoeuvre settings (doc comments explain each number) |

### Attitude and steering laws

| Type | Crate | Vehicle kind | Key behavior |
|---|---|---|---|
| `AttitudeController` | `regulate` | Aircraft | Works on the rotation directly; requires vehicle inertia; anti-windup via `hold_integrals` |
| `PidAttitude` | `brant_flight` | Aircraft | Per-axis PID; cancels steady torque over time; anti-windup via `hold_integrals` |
| `TurnToHeading` | `brant_flight` | Differential robot (speed-controlled wheels) | `time_constant` (s) and `max_turn_rate` (rad/s); scales forward speed by $\cos(\text{heading error})$ |
| `PidSteering` | `brant_flight` | Boat or force/torque rover | Turns `HeadingSpeed` into `YawThrust` (torque and thrust) |

### Autopilot and commander configuration

| Struct / item | Field / value | Unit / type | Default / constraint |
|---|---|---|---|
| `AutopilotConfig` | `plane` | `TangentPlane` | Plane on which control works; a local one puts the autopilot in a local frame |
| `AutopilotConfig` | `samples_per_command` | `u32` | Outer path/vehicle loops run every `samples_per_command` IMU samples |
| `AutopilotConfig` | `outside` | `OutsideLimits` | Default assumes no outside position is better than 0.5 m (for GNSS); lower for motion capture, tags or a lidar |
| `CommanderConfig<A>` | `frame` | `NavigationFrame` | `Geodetic` or `Local`; the alignment, the estimator and the fences have to be for the same one, or it doesn't arm |
| `CommanderConfig<A>` | `actuators_off` | `A` | Actuator output while disarmed |
| `CommanderConfig<A>` | `samples_per_command` | `u32` | Forwarded to `AutopilotConfig` |
| `CommanderConfig<A>` | `health_limits` | `HealthLimits` | Threshold above which navigation is doubted (prevents take-off, does not abort flight); for a robot or boat that starts at an assigned pose, its two silences only count while a source is heard |
| `CommanderConfig<A>` | `lost_limits` | `LostLimits` | Threshold above which navigation is lost (triggers `Descend`), and for how long it has to be. Default via `lost_limits()`, for aircraft |
| `CommanderConfig<A>` | `return_height` | `Length` | Minimum height above arming point during `Mode::Return` |
| `CommanderConfig<A>` | `outside` | `OutsideLimits` | Minimum trusted uncertainty for outside position sources at start and in flight |

### Start in a local frame

| Struct | Field | Type | Default / constraint |
|---|---|---|---|
| `LocalAlignmentConfig` | `pose` | `LocalPose` | Where the vehicle starts, as far as no source is to say so |
| `LocalAlignmentConfig` | `position_from` | `Option<SourceId>` | `None` takes the pose; a source has to be heard for 5 s |
| `LocalAlignmentConfig` | `heading_from` | `Option<SourceId>` | `None` takes that of the pose, also with a `position_from`; worse than 30° counts as none |
| `LocalAlignmentConfig` | `imu` | `Option<LevelingConfig>` | `None` on a plane; otherwise noise, biases and what counts as standing |
| `LocalPose` | `position`, `heading` | `Vec3<Ltp, Position>`, `Angle` | Origin, heading north |
| `LocalPose` | `position_sigma`, `heading_sigma` | `Length`, `Angle` | 1 cm, 1°; more than zero |

Set `CommanderConfig::frame` to `NavigationFrame::Local`, and make the fences with `Fences::local`. The vehicle has to
start within 100 km of the origin.

### Failsafe defaults

| Constant / function | Field | Value | Meaning |
|---|---|---|---|
| `LASTING_FAILURE` | — | `140_000` µs (0.14 s) | Time a critical part may fail before actuators switch off |
| `lost_limits()` | `position` | 50 m (RMS) | Horizontal position uncertainty for aircraft; lower for rovers and boats (e.g. 10 m) |
| `lost_limits()` | `height` | 20 m (RMS) | Height uncertainty |
| `lost_limits()` | `velocity` | 5 m/s (RMS) | Velocity uncertainty |
| `lost_limits()` | `tilt` | 5° (RMS) | Roll/pitch uncertainty |
| `lost_limits()` | `heading` | 45° (RMS) | Heading uncertainty |
| `lost_limits()` | `lasting` | 5 s | For how long one of them has to be exceeded |
| `indoor_lost_limits()` | `position`, `height` | 0.15 m, 0.25 m (RMS) | The same for a multirotor in a room; also 0.5 m/s, 20° of heading and 1 s |
| `indoor_health_limits()` | `position`, `height` | 0.1 m, 0.15 m (RMS) | When it doesn't take off in a room; also 0.2 m/s, 10° of heading and 2 s of silence |
| `otter::harbour_lost()` | `position` | 2 m (RMS) | For the boat without GNSS; also 0.5 m/s, 20° of heading and 1 s |

### Multirotor

| Struct | Purpose | Notable settings |
|---|---|---|
| `MultirotorProperties` | Physical properties (mass, inertia, rotor layout) | Validated by `Multirotor::new`; four rotors in PX4 X order |
| `MultirotorResponse` | Closed-loop response speeds | Must leave attitude control faster than position control |
| `MultirotorManoeuvres` | Mission manoeuvre thresholds | `hover_reach` (default 5 m for x500): distance within which loiter time counts |

### Robots on wheels

| Struct | Field | Unit / type | Notes |
|---|---|---|---|
| `PlanarConfig` | `longest_silence` | `Time` | Default 0.25 s; robot stops when no motion sensor updates for this long |
| `DifferentialRobotManoeuvres` | `line_speed` | `Velocity` | Positive; must be reachable by the wheels |
| `DifferentialRobotManoeuvres` | `slowing_time` | `Time` | Time-to-go over which the robot slows before a waypoint |
| `DifferentialRobotManoeuvres` | `arrival_distance` | `Length` | Set to at least 4× typical fix jump; robot stops at half this distance |
| `DifferentialRobotManoeuvres` | `still_speed` | `Velocity` | Below this speed counts as still; must exceed navigation velocity error |
| `DifferentialRobotManoeuvres` | `still_time` | `Time` | Time within `arrival_distance` (or still at land) required to finish |
| `DifferentialRobotManoeuvres` | `waiting_time` | `Time` | Time spent stopped waiting for navigation to recover before disarming |

### Boats

| Struct | Field | Unit / type | Notes |
|---|---|---|---|
| `PropellerBoatProperties` | `side` | `Length` | Lateral distance from centreline to each propeller (positive) |
| `PropellerBoatProperties` | `forward`, `backward` | `f64` (N / (rad/s)²) | Thrust coefficient per propeller squared speed forward and in reverse |
| `PropellerBoatProperties` | `max_speed`, `max_reverse_speed` | `AngularVelocity` | Positive maximum forward and reverse propeller speeds |
| `PropellerBoatProperties` | `max_turn_rate` | `AngularVelocity` | Maximum turn rate while following a path |
| `PropellerBoatManoeuvres` | `line_speed` | `Velocity` | Target ground speed along a line (leave reserve for head currents) |
| `PropellerBoatManoeuvres` | `slowing_time` | `Time` | Deceleration horizon approaching a waypoint |
| `PropellerBoatManoeuvres` | `arrival_distance` | `Length` | Must exceed typical navigation position jump |
| `PropellerBoatManoeuvres` | `hold_distance` | `Length` | Anchor-like radius (4 m for Otter) while holding place; must exceed fix jump |
| `PropellerBoatManoeuvres` | `mooring_time` | `Time` | Hold duration at mission end (10 s for Otter) before disarming |
| `PropellerBoatManoeuvres` | `waiting_time` | `Time` | Drift duration waiting for navigation to recover before disarming (120 s for Otter) |

## Limits

- This page summarizes the key Rust settings referenced in the Flight tutorials; for complete field lists, types and
  validation errors, build the local rustdoc (`just rustdoc`) or inspect `crates/brant-flight/src/`.
- All preset values (`x500`, `aerosonde`, `otter`) have been flown in simulation only.

## Related pages

- [Flight](../learn/flight/index.md): tutorial sequence for all vehicle types.
- [Missions and failsafes](../concepts/missions.md): how `CommanderConfig` and `lost_limits` govern a flight.
- [Fly](../guides/cli/fly.md), [Drive](../guides/cli/drive.md), [Sail](../guides/cli/sail.md): CLI configuration files.
- [Rust API source](https://github.com/jbrodovsky/brant/tree/main/crates/brant-flight/src): full struct definitions.

# How a two-propeller boat steers and holds position

A boat with one propeller on each side turns by pushing harder on one side than the other, without a rudder. Because it
cannot push sideways, it holds its place differently from a multirotor or a rover.

## Explanation

### Steering and mission mapping

`PropellerBoat` converts a yaw torque and forward thrust (`YawThrust`, produced by `PidSteering`) into left and right
propeller speeds. Along a line, `IntegralLineOfSight` learns the cross-current so the boat tracks the line without a
steady offset.

A `PropellerBoatPilot` runs the same `Mission` file as an aircraft and ignores heights:

| In the mission | What the boat does |
|---|---|
| Take-off | goes on at once |
| Waypoint, return | sails there in a straight line and slows down before arriving |
| Loiter | holds its place for that time |
| Land | holds its place for `mooring_time` (10 s for the Otter) so somebody can moor it, then disarms |

When navigation is lost, the boat stops its propellers and drifts (`descend` mode). If navigation recovers within
`waiting_time` (two minutes for the Otter), it resumes the mission from wherever it drifted; otherwise it disarms. Because
a boat can stop pushing, it uses a tighter lost-position limit (10 m) than an aircraft (50 m). In a harbour without GNSS, it
uses [2 m](missions.md#in-a-room-or-a-harbour).

### Holding a place in a current

A two-propeller boat cannot push sideways. To loiter or wait for mooring, it lies as if at anchor within `hold_distance`
(4 m for the Otter) of its target:

- Inside `hold_distance`, it holds its heading and tries not to move, which works against a current from ahead or astern.
- A current from the side carries it past `hold_distance`. Once outside, it points its nose toward the target and pulls
  back, keeping that heading. It therefore turns naturally into the current, where it only needs forward thrust to hold
  position.

## Limits

- **No obstacle or depth sensing.** Plan missions for open water with [geofences](missions.md#geofences-and-origins) around
  land and hazards.
- **Speed reserve required.** Cruise at roughly half of top speed (1.5 m/s for the Otter) so thrust remains available
  against head currents.
- **10 m lost-position limit is a standard deviation.** True drift before stopping can be larger (up to 28 m in one of 24
  simulated runs); lower `position` in `lost_limits` when operating in tight water.
- **Must lie still until armed.** Alignment on rough water at a loose rope is untried, and simulated waves only rock the
  boat rather than swamp or capsize it. All tests are simulated only.

## Related pages

- [Boats](../learn/flight/boats.md): run the `boat_mission` example in Rust.
- [Sail](../guides/cli/sail.md): run a boat mission from a config file.
- [Missions and failsafes](missions.md): lifecycle, failsafes and geofences.
- [Flight settings](../reference/flight-settings.md): `PropellerBoatProperties`, `PropellerBoatManoeuvres` and `otter`.

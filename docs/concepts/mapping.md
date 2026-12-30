# Mapping and loop closure

How `Mapper` builds a consistent map of an unknown building without drifting like wheel odometry, how it avoids bending the map on
false matches, and why the autopilot steers in the local wheel frame instead of the map frame.

## Explanation

### Scan matching and wheel odometry

From scan to scan, `Mapper` lays each scan on the last few that it kept, one every 50 cm, so it drifts much less than the wheels alone. Several
are needed because of people: somebody who walks along with the robot looks like a wall in one scan and would drag it, but in the scans before, they were
somewhere else. In a long bare corridor the
walls do not show how far along the corridor the robot went; there, `Mapper` relies on wheel odometry until features reappear.

### Closing loops

When the robot comes back to where it was before, it recognizes the walls and spreads the error that has built up over the whole
way. The map changes when that happens, and `mapper.corrections()` goes up so a planner knows to plan anew.

A place that only looks like an earlier one must not bend the map. A match counts only if:

- it is clearly the best candidate,
- the robot could have reached that place given its motion, and
- several scans in a row agree.

If later scans contradict a match, it is taken back.

### Keeping the autopilot free of jumps

A corrected map moves the robot's pose on the map at once. An autopilot that steered directly by that map pose would jerk. Instead,
let the autopilot steer in the local wheel frame, whose axes drift slowly but never jump, and bring each goal into those axes with
`mapper.from_map(&goal)` (or `localizer.from_map(&goal)` on a saved map), asking again after each scan.

## Limits

- **Drive in loops.** Without returning to an earlier place, drift grows with the distance driven.
- **Bare corridors longer than lidar range.** Where walls provide no longitudinal features, distance is only as accurate as the wheels say.
- **Memory grows with distance.** `Mapper` keeps every scan it needs for the map so it can rebuild after loop closures.
- **One flat floor.** The 2D model assumes level ground; ramps and stairs bend the map.
- **Simulation evidence.** The benchmark numbers in [Mapping an unknown building](../learn/rooms/slam.md) (7.4 cm worst-case error with
  loop closure vs 359.7 cm on wheels alone) come from one simulated run on a 24 m by 40 m floor.

## Related pages

- [Mapping an unknown building](../learn/rooms/slam.md): run `Mapper` on a simulated floor.
- [Finding itself on a saved map](../learn/rooms/localize.md): localize on a saved map and transform goals into the local frame.
- [Drive](../guides/cli/drive.md): map and drive from the command line.
- [Frames and units](frames-and-units.md): coordinate frames used across Brant.

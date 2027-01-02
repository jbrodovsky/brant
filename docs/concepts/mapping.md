# Mapping and loop closure

How `Mapper` builds a consistent map of an unknown building without drifting like wheel odometry, how it avoids bending the map on
false matches, and why the autopilot steers in the local wheel frame instead of the map frame.

## Explanation

### Scan matching and wheel odometry

From scan to scan, `Mapper` lays each scan on the last few that it kept, one every 50 cm, so it drifts much less than the wheels alone. Several
are needed because of people: somebody who walks along with the robot looks like a wall in one scan and would drag it, but in the scans before, they were
somewhere else. In a long bare corridor the
walls do not show how far along the corridor the robot went; there, `Mapper` relies on wheel odometry until features reappear.

`mapper.unseen()` says what the last scan left open of where the robot is beside the walls around it: nothing between walls, the way along a corridor, and everything
on open ground. An estimator that has the wheels already must not get them again as a place on the map, or it becomes far too sure of itself.

### Closing loops

When the robot comes back to where it was before, it recognizes the walls and spreads the error that has built up over the whole
way. The map changes when that happens, and `mapper.corrections()` goes up so a planner knows to plan anew.

A place that only looks like an earlier one must not bend the map. A match counts only if:

- it is clearly the best candidate,
- the robot could have reached that place given its motion,
- several scans in a row agree, and
- no other place that the robot could have reached fits about as well.

The last one matters where rooms or huts look alike and the robot may have drifted from one to the next. Then the loop stays open until the
robot sees something that tells them apart. Until then the map has the place twice, and `mapper.adrift()` says how far off the robot may be.

A wall between two rooms has two sides, a few centimetres apart. If the robot was on the other side before, that side doesn't count, or the
map would turn a little with each loop.

If later matches contradict one, it is taken back. Nothing else undoes a wrong loop: the robot doesn't notice that a wall which should be there is
missing.

### Keeping the autopilot free of jumps

A corrected map moves the robot's pose on the map at once. An autopilot that steered directly by that map pose would jerk. Instead,
let the autopilot steer in the local wheel frame, whose axes drift slowly but never jump, and bring each goal into those axes with
`mapper.from_map(&goal)` (or `localizer.from_map(&goal)` on a saved map), asking again after each scan.

### Going on with a map on another day

A map as cells is only a picture: nobody can tell any more which scan put a wall there, so nothing can be corrected. `mapper.record()`
has all that the map was made of: the places of the robot, how they are linked, and the scans from each. `Mapper::go_on` begins a new
drive in it. Its first place is linked to the nearest one of the days before, and loops are closed with those as with any other.

A place that the robot comes to again would be in the record twice. `record.thin()` keeps what is needed of the two:

- If both show the same, the **earlier** one stays. If it were always replaced, the small error of each new place would add up, and the
  map would wander off over the days.
- If the robot now looks through where something was, or something stands where it looked through before, the **later** one stays.
- If nothing has moved but the later one shows more, such as a room behind a door, **both** stay.

It compares two places only if it is sure to 5 cm how the one lies to the other. Otherwise a wall that is only thought to be elsewhere
would look as if it had moved.

What a place that goes was linked to is linked to its neighbour instead, so the others stay where they are.

## Limits

- **Drive in loops.** Without returning to an earlier place, drift grows with the distance driven.
- **Bare corridors longer than lidar range.** Where walls provide no longitudinal features, distance is only as accurate as the wheels say.
- **A new place can be taken for an old one** if the two look alike, and the robot has drifted so far that it may be at either. That takes open
  ground or a long bare corridor between them: in a building whose walls it sees all the way, the robot doesn't drift that far. Where it
  matters, give it [GNSS](../guides/cli/drive.md#drive-outdoors) or [tags](../guides/extending/tags.md).
- **Memory grows with distance** during a drive. `Mapper` keeps every scan it needs for the map so it can rebuild after loop closures.
  `thin` takes out what is double after it.
- **One flat floor.** The 2D model assumes level ground; ramps and stairs bend the map.
- **Simulation evidence.** The benchmark numbers in [Mapping an unknown building](../learn/rooms/slam.md) (7.5 cm worst-case error with
  loop closure vs 359.7 cm on wheels alone) come from one simulated run on a 24 m by 40 m floor.

## Related pages

- [Mapping an unknown building](../learn/rooms/slam.md): run `Mapper` on a simulated floor.
- [Finding itself on a saved map](../learn/rooms/localize.md): localize on a saved map and transform goals into the local frame.
- [Going on with a saved map](../learn/rooms/saved-map.md): map on over several days, and join two maps.
- [Drive](../guides/cli/drive.md): map and drive from the command line.
- [Frames and units](frames-and-units.md): coordinate frames used across Brant.

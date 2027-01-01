# Room routing

How `brant::route` plans a global route across a room map and chooses deterministic wheel speeds on every lidar scan.

## Explanation

### Global travel-time field

The time to the goal spreads over the map like a wave that moves slowly where there is little room (the fast marching method,
[Sethian, 1996](https://doi.org/10.1073/pnas.93.4.1591)). Because every free cell holds the travel time to the goal, the robot knows the
fastest way from anywhere on the map, and leaving the previous path costs nothing.

Optional `Layer` rules (closed or slow zones) adjust traversal speed or block cells whenever the guide replans, twice a second, without
changing the underlying occupancy map.

A `Lane` makes the floor outside of it count as four times as long, and its edges as twice as long, so the fastest way follows its
middle. On a one-way lane, the wave spreads only against the traffic: a cell takes no travel time from a neighbour that a robot would
have to drive to against the lane. The guide also knows how long the way truly takes, and goes by that when it decides whether the robot
is still getting nearer to its goal.

### Local arc selection

For each scan, the guide tries some 150 short arcs that the robot can drive from its present speed. It discards those on which the robot
could not stop before the next obstacle, and picks the one that ends nearest to the goal according to the travel-time map (the dynamic
window approach, [Fox and others, 1997](https://doi.org/10.1109/100.580977)). Nothing is random, so the same scans give the same drive.

### Rows over a whole floor

`Coverage` lays rows beside each other, a little narrower than the tool, over the floor where the robot fits (a boustrophedon, [Choset, 2000](https://doi.org/10.1023/A:1008958800904), without its cells). It takes the direction, north or east, that needs
fewer rows, and always drives next the row whose end the robot gets to first, by the same travel-time field. The stops of a row tell the
robot to point along it, so it drives a straight line.

### The last stretch onto a dock

`DockShape` fits the corners of a dock to the points of a scan: each point is paired with the nearest side of the shape, and the shape
is turned and shifted so that the squares of the distances across the sides are the least, fifteen times over (an iterative closest
point with distances to lines, [Chen and Medioni, 1992](https://doi.org/10.1016/0262-8856(92)90066-C)). It counts as seen if points lie on 85 % of its length, on sides of more than one direction.
With 1 cm of noise, one scan gives the dock to about half a centimetre and one degree, and `Docking` averages over the scans.

On the last stretch, the robot turns by how far it is beside the middle line and how far it is turned from it. Both shrink with the
distance that it drives, not with time, so it steers the same forwards and backwards, and at any speed.

## Limits

- **Not a safety device.** Routing acts only on what the 2D lidar sees at lidar height (no table tops, stairs or glass). Put a
  [`CollisionGuard`](../learn/rooms/guard.md) between the planner and the motors.
- **Static obstacles only.** The guide stops for what is in front of it, not for something moving towards it.
- **Differential-drive assumption.** `Guide` is for robots that can turn on the spot; see [Car paths](car-paths.md) for vehicles with a
  minimum turning radius.
- **Narrow-part global check.** For a rectangular (`RobotShape::Box`) robot, the global travel-time map checks whether its narrowest
  dimension fits; corner clearance is checked over the next metre or so, so a long robot can get stuck where a round one does not.
- **Whole-map replanning cost.** Twice a second the guide looks at the whole map, so planning time grows with map size.

## Related pages

- [Driving to a goal](../learn/rooms/driving.md): run `Guide`, `Job`, `Zone` layers and `Lane`s in the simulated office, and `Coverage` and `Docking`
  in a room.
- [Stopping before a collision](../learn/rooms/guard.md): enforce stopping-distance safety before the motors.
- [Drive](../guides/cli/drive.md): configure goals and zones from the command line.
- [Car paths](car-paths.md): planning for vehicles that cannot turn on the spot.

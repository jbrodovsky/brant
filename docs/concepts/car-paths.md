# Car paths

How `CarPlanner` finds forward-and-reverse paths for a vehicle with a minimum turning radius around obstacles on a map.

## Explanation

### Hybrid A* and Dubins connections

`CarPlanner` tries short arcs and lines from place to place, expanding those first that look the fastest, and from each place also trying
the shortest curves directly to the goal (hybrid A*, [Dolgov and others, 2010](https://doi.org/10.1177/0278364909359210)). Those analytic
curves come from `orientate`'s Dubins paths.

### Starting from the tighter end and retrying

The search starts at whichever end has less room, since it is easier to get out of a tight place than to find a way into it. If it finds
nothing, it starts again with smaller steps.

### Path shortening

Once a path is found, the planner replaces parts of it with shorter curves, but only where that brings the car no closer to any obstacle.

## Limits

- **Map-only planning.** The planner knows the map alone and does not watch the way while driving. Keep a check between the path follower
  and the wheels that stops for what the lidar sees.
- **Curvature jumps.** Steering jumps between a line and an arc, whereas a real steering mechanism takes time to turn. Drive slowly or stop
  at transitions.
- **Minimum turning radius margin.** Planning with the car's exact smallest turning circle leaves the wheels on their stop with no margin to
  steer back when off the path; plan with a larger circle than the car needs.
- **Search budget.** Search effort is bounded by `most_tries` (100 000 by default, taking up to 3 s on a 2.1 GHz Xeon in the simulated
  office); if exceeded, it returns `TooHard`.
- **No car simulator or hardware test yet.** `CarPlanner` has only been exercised in offline planning examples.

## Related pages

- [A path for a car](../learn/rooms/cars.md): plan a parallel-parking manoeuvre and follow it with `orientate`.
- [Room routing](room-routing.md): planning and local arc selection for robots that can turn on the spot.
- [Drive](../guides/cli/drive.md): command-line room simulation for differential-drive robots.

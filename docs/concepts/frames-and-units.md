# Frames and units

A number means nothing until you know its axes and its unit. Brant takes both from strapdown, whose types say them, so a mistake
doesn't compile. [strapdown's page](https://github.com/jbrodovsky/strapdown-rs/blob/main/docs/concepts/frames-and-units.md) explains the
types. This page says what the autopilot does with them.

## Explanation

### Frames

| Frame | Axes | Used for |
|---|---|---|
| `Ltp` | north, east and down on a flat plane that touches the Earth at one place | paths, missions and control |
| `Body` | forward, right and down on the vehicle | turn rates, torques, thrust |
| `Ecef` | fixed to the Earth, from its centre | the state of the navigation |

Control works on a `FlightState`: the position, the velocity and the attitude relative to the plane, and the turn rate about the
axes of the vehicle. The autopilot makes it from each navigation solution.

**The heading is clockwise from north.** Pitch is positive with the nose up, and roll with the right wing down.

### Heights

**A height is above the ellipsoid (WGS84), and never measured from the plane.** The plane is flat and the Earth is round:
10 km from its origin, a vehicle that has kept its height is 8 m below the plane.

So a `PathPoint` is north and east on the plane, and a height above the ellipsoid. That isn't the height above the sea, either.
The two differ by up to about 100 m, depending on the place.

!!! note "Where a height counts from the start"
    In a mission file, places and heights are in metres from the start. The same applies to the goal and hills in a
    [planned flight route](../guides/cli/fly.md#plan-a-route-around-hills-and-fences). QGroundControl's
    heights [have to be](../guides/cli/qgroundcontrol.md#limits) relative to the start, too.

### Units

All units are SI. In the code, a quantity is a type of [`uom`](https://docs.rs/uom), such as a `Length` or a `Time`. In a config
file or a log, the unit is in the name, as in `height_m`, `speed_m_s` and `course_deg`.

The controllers of regulate and the laws of orientate take plain numbers. Brant hands them metres, seconds and radians.

### Rooms

Maps and goals for [`brant drive`](../guides/cli/drive.md) use a local planar frame with no geographic origin.
`--to 7.5,9.5` means 7.5 m north and 9.5 m east of the local origin. North is up on the map. The drive command
keeps this frame when replaying planar odometry and lidar.

Flight and boat simulations use the geodetic frame defined by the latitude, longitude and ellipsoidal height in
`[source.start]`. Their paths use north and east offsets from that start. For GNSS and IMU hardware recordings,
position is geodetic regardless of which vehicle command captures the log.

In code, `NavigationFrame` says which of the two a position is in. In the `Local` frame, the three numbers of an `Ecef` position are north,
east and down of your point, a height is above that point (minus the down coordinate), and nothing turns with the Earth. The numbers alone can't tell the
two apart, so a `CommanderConfig` names the frame. Missions are the same in both: their places count from where the vehicle is
armed, along the axes of its frame. How a vehicle [starts there](../guides/extending/outside.md#start-without-a-place-on-the-earth) is different, too.

**A log names its frame.** That of [`brant drive`](../guides/cli/drive.md) is local unless you
[choose the other frame](../guides/cli/navigation-frame.md), so `brant-view` and
[`brant doctor`](../guides/cli/doctor.md) don't take its positions for places on the Earth. The messages of `brant-msgs` name it as
well.

## Limits

- Ellipsoidal height (WGS84) differs from height above mean sea level by up to about 100 m depending on location; do not
  mix the two without converting.
- Because the local tangent plane is flat, horizontal paths over large distances depart from the curved Earth (8 m below
  the plane at 10 km from the origin).
- Mission files and QGroundControl expect heights relative to the start rather than the WGS84 ellipsoid.
- The controllers of `regulate` and the laws of `orientate` accept plain numbers without compile-time unit checks; Brant
  converts to metres, seconds and radians at the boundary.
- Room coordinates have no geographic origin on the Earth. A barometer shows only changes of the height there, counted from the start.

## Related pages

- [How the parts fit](parts.md): where `FlightState` sits between the estimator and the controllers.
- [From numbers to a board](../guides/vehicle/index.md): enter vehicle measurements in SI units.
- [Plan a flight route](../guides/cli/fly.md#plan-a-route-around-hills-and-fences) with places and heights relative to the start.
- [QGroundControl](../guides/cli/qgroundcontrol.md): height conventions when commanding Brant from a ground station.
- [Scoreboard](../reference/scoreboard.md#what-a-flat-map-costs): measured flat-map error over distance on public flights.

# brant-route

Brings a robot to a place on a map, and around what is in the way. For robots with a 2D lidar that drive indoors and can turn on the
spot.

This crate is part of [Brant](../../README.md), and works without the autopilot. It builds on [`brant-map`](../brant-map/), allocates, and
is for a Linux computer and not for a microcontroller.

```rust
use brant_route::brant_map::{OccupancyGrid, ScanPoints};
use brant_route::strapdown::PlanarPose;
use brant_route::strapdown::nalgebra::Vector2;
use brant_route::strapdown::uom::si::f64::Length;
use brant_route::strapdown::uom::si::length::centimeter;
use brant_route::{Guide, GuideConfig, RouteError, Speeds};

/// A robot with a radius of 12 cm that goes to a place 5 m north and 2 m east.
fn guide(map: &OccupancyGrid) -> Result<Guide, RouteError> {
    let mut guide = Guide::new(map, GuideConfig::new(Length::new::<centimeter>(12.0)))?;
    guide.go_to(Vector2::new(5.0, 2.0), None)?;
    Ok(guide)
}

/// For each scan: how fast the robot should drive and turn.
fn next(guide: &mut Guide, scan: &ScanPoints, pose: &PlanarPose) -> Result<Speeds, RouteError> {
    Ok(guide.step(scan, pose)?.speeds())
}
```

`Guide::with_layers` closes parts of the floor, or makes the robot slow there. `Guide::with_lanes` keeps it to lanes, some of them
one-way. `Coverage` gives the stops that bring a brush or a sensor over a whole floor, and
`Docking` brings the robot onto a charger by the shape that its lidar sees. A `Job` sends the robot to many places, and tries to get it unstuck. [The guide](../../docs/learn/rooms/driving.md) has more, with a figure.

## What it doesn't do

- It isn't a safety device. It knows what the lidar sees, at the height of the lidar.
- It doesn't expect anything to move towards the robot.
- A `Guide` is for robots that can turn on the spot: round ones, and boxes with `RobotShape::Box`. For a car, a `CarPlanner` finds
  [a path as plain data](../../docs/learn/rooms/cars.md), but nothing here follows it.

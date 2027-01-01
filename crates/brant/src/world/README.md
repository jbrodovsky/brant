# brant::world

Simulated rooms for ground robots: floor plans, a 2D lidar that sees them, and a robot that carries it.

- `FloorPlan`: the walls of a building, and a way that shows all of it. It comes from a TOML file. Four plans are included: an office,
  a long corridor with nothing to hold on to, a ring, and a larger floor.
- `Scene`: says how far something is, and whether a robot touches a wall.
- `Lidar`: turns while the robot moves, so its scans are smeared as real ones are. It has noise, missing returns, a smallest and
  a largest range, and a delay. The same seed gives the same scans.
- `Surroundings`: walls, pillars, buildings and hills with their heights, and moving water. One file is for whatever flies, drives or
  sails, and says what a vehicle touches.
- `LidarRobot`: a small robot on two wheels, with encoders and such a lidar.

Floor plans are seen from above: their walls reach up to any height. For a multirotor, `Lidar::observe_leaning` tilts the beams, so that they
see the walls too far away, and the floor. This module is behind the feature `world` of [`brant`](../../README.md). It allocates and reads files, so it is for simulations on a desktop
computer and not for a microcontroller.

```rust
use brant::world::{FloorPlan, LidarConfig, LidarRobot, Seen};
use strapdown::nalgebra::Vector2;
use strapdown_physics::Seed;

let mut robot = LidarRobot::new(FloorPlan::office()?, LidarConfig::small(), Seed::single(1))?;
for seen in robot.drive_to(Vector2::new(5.5, 3.0))? {
    if let Seen::Scan(scan) = seen {
        let walls = scan.view().beams().filter(|beam| beam.range.is_some()).count();
        assert!(walls > 300);
    }
}
# Ok::<(), brant::world::WorldError>(())
```

[The guide](../../../../docs/learn/rooms/index.md) has more, with figures.

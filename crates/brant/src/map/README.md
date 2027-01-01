# brant::map

Maps from the scans of a 2D lidar, for robots that drive indoors.

This module is behind the feature `map` of [`brant`](../../README.md), and uses nothing else of it. It allocates, because maps grow with the building,
so it is for a Linux computer and not for a microcontroller. An autopilot needs nothing from it but plain numbers: if this computer
stops, the vehicle goes on without it.

| Type | What it does |
|---|---|
| `LaserScan` | One turn of a lidar, with the time of each beam |
| `ScanPoints` | Makes points of a scan, and takes out how the robot moved during it |
| `OccupancyGrid` | Puts scans together to a map: free, taken, or not yet seen |
| `Mapper` | Maps a building that the robot doesn't know yet, and finds the robot on that map (SLAM) |
| `MapRecord` | All that a map was made of: to go on with it another day, or to join two maps |
| `Localizer` | Finds the robot on a map that was saved before, and keeps track of it |
| `ScanOdometry` | Measures how the robot moves from one scan to the next |
| `PoseHistory` | Remembers where the robot was a moment ago |

```rust
use brant::strapdown::nalgebra::Vector2;
use brant::strapdown::{Micros, PlanarPose};
use brant::map::{Cell, GridConfig, LaserScan, MapError, OccupancyGrid, ScanPoints};

/// Adds a scan to a map. `pose_at` asks whatever knows where the robot was, such as a navigator.
fn add(map: &mut OccupancyGrid, scan: &LaserScan, pose_at: impl Fn(Micros) -> PlanarPose) -> Result<(), MapError> {
    let lidar_on_robot = PlanarPose::default();
    let points = ScanPoints::straighten(scan, &lidar_on_robot, &pose_at)?;
    map.add(&points, &pose_at(points.taken_at()))
}

let map = OccupancyGrid::new(GridConfig::default())?;
// Two metres to the north and one to the east.
assert_eq!(map.cell_at(Vector2::new(2.0, 1.0)), Cell::Unknown);
# Ok::<(), MapError>(())
```

`map.save("office.yaml")` writes the map as a YAML file and a PGM image, which ROS tools and image editors can read. `OccupancyGrid::load` reads it again.

## What it doesn't do

- An `OccupancyGrid` takes the pose of the robot as given. If that is off, so is the map. A `Mapper` finds the poses.
- Everything is flat: it knows what is as high as the lidar, and nothing above or below.
- A beam that doesn't come back says nothing.

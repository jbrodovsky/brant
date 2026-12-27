# Examples

These are the programs that this guide quotes, with their output. They live in `brant-examples`, a companion crate in the same
repository. For them you need the source, and not only the installed `brant`:

```bash
git clone https://github.com/jbrodovsky/brant
cd brant
cargo run --release -p brant-examples --example autopilot
```

None needs hardware or data. With `-- --figure` at the end, a program also draws its figure for this guide again.

## Aircraft

| Program | What it shows | Page |
|---|---|---|
| `autopilot` | an autopilot from its parts, which flies a line and an orbit | [Flight](../learn/flight/index.md#example) |
| `own_path_law` | a path law of your own beside a usual one | [Parts of your own](../guides/extending/parts.md#example-a-path-law) |
| `outside` | GNSS is lost, with and without another source of positions | [Sources of positions](../guides/extending/outside.md#example) |
| `ranking` | GNSS is led astray, and the order of the sources decides what happens | [Position sources and ranking](../concepts/position-sources.md#which-source-goes-first) |
| `without_gnss` | a whole mission without a GNSS receiver | [Sources of positions](../guides/extending/outside.md#arming-without-gnss) |
| `many_vehicles` | two vehicles in one process, or as many as you like, and missions from outside of the autopilot | [Many vehicles](../learn/flight/many.md) |

## Robots on wheels and boats

| Program | What it shows | Page |
|---|---|---|
| `on_wheels` | one robot on one track, with five sets of sensors | [Robots on wheels](../learn/flight/wheels.md#compare-five-sensor-sets-on-a-track) |
| `rover_mission` | a whole mission round a house, and what the robot does when it loses GNSS | [Robots on wheels](../learn/flight/wheels.md#whole-missions) |
| `boat_mission` | the mission of a boat in a current, and what it does when it loses GNSS | [Boats](../learn/flight/boats.md#steps) |
| `rooms` | simulated rooms and what a lidar sees in them | [Rooms and a lidar](../learn/rooms/index.md#run-the-example) |
| `mapping` | a map from scans whose places are known | [Maps](../learn/rooms/maps.md) |
| `slam` | a map of a building that the robot doesn't know | [Mapping an unknown building](../learn/rooms/slam.md) |
| `driving` | from room to room by that map, around boxes that weren't there before | [Driving to a goal](../learn/rooms/driving.md) |
| `job` | three places one after the other, with a cart in the corridor and a shut door | [Driving to a goal](../learn/rooms/driving.md#many-places-and-when-it-is-stuck) |
| `collision_guard` | a broken planner that drives at the walls, and a guard that stops the robot before each | [Stopping before a collision](../learn/rooms/guard.md) |

## Block diagrams

| Program | What it shows | Page |
|---|---|---|
| `diagram_first_loop` | a turn to a heading, from three blocks | [A first loop](../learn/diagrams/first-loop.md) |
| `block_diagram` | a motor and its speed controller as a diagram | [Controllers](../learn/diagrams/control.md) |
| `diagram_sensors` | a gyro next to an engine, with filters and an alarm | [Sensors and filters](../learn/diagrams/sensors.md) |
| `diagram_plant` | a model of a boat, and a zigzag test for it | [Models of the vehicle](../learn/diagrams/plants.md) |
| `diagram_estimation` | the position and the current, also without GNSS | [Estimation](../learn/diagrams/estimation.md) |
| `diagram_careful` | a cart that slows down when its filter isn't sure of the position | [Estimation](../learn/diagrams/estimation.md#several-sensors-and-how-sure-the-filter-is) |
| `diagram_path_following` | one line and three guidance laws in a current | [Guidance](../learn/diagrams/guidance.md) |
| `diagram_whole_boat` | from sensors to rudder, along three legs | [A whole vehicle](../learn/diagrams/whole-vehicle.md) |
| `attitude_diagram` | a diagram of your own that holds the attitude in the autopilot | [In the autopilot](../learn/diagrams/autopilot.md#fly-your-own) |

## Drivers

| Program | What it shows | Page |
|---|---|---|
| `lidar_driver` | a map from the bytes that a lidar sends over a bad line | [Drivers](../guides/extending/drivers.md) |
| `imu_driver` | the turns that an IMU chip measures, although its clock is wrong | [Drivers](../guides/extending/drivers.md) |

## Logs

| Program | What it shows | Page |
|---|---|---|
| `log_with_fault` | writes a made-up PX4 log with a fault in it | [Doctor](../guides/cli/doctor.md) |

## Configs for the command line

These need no code, only the [installed](../getting-started.md) `brant`:

| File | What it is |
|---|---|
| `examples/demo/multirotor.toml`, `examples/demo/fixed-wing.toml` | [a whole mission](../guides/cli/fly.md) from the ground to the ground, with a GNSS outage |
| `examples/three-imus.toml` | the same mission with [three IMUs](../guides/cli/multiple-imus.md), of which one fails |
| `examples/multirotor.toml`, `examples/fixed-wing.toml` | [legs](../guides/cli/fly.md) in the air |
| `examples/sensors.toml` | the [sensors](../guides/cli/fly.md#configure-sensors) of a vehicle, for a flight to name |
| `examples/route.toml` | hills and fences to [plan](../guides/cli/plan.md) around |
| `examples/qgroundcontrol.toml` | a vehicle for [QGroundControl](../guides/cli/qgroundcontrol.md) to command |

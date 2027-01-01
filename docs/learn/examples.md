# Examples

These are the programs that this guide quotes, with their output. They live in
[`crates/brant-examples`](https://github.com/jbrodovsky/brant/tree/main/crates/brant-examples), a companion crate in the same
repository. For them you need the source, and not only the installed `brant`:

```bash
git clone https://github.com/jbrodovsky/brant
cd brant
cargo run --release -p brant-examples --example autopilot
```

None needs hardware or data. With `-- --figure` at the end, a program also draws its figure for this guide again.

## Aircraft

| Program | What it shows | Tutorial or guide |
|---|---|---|
| [`autopilot`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/autopilot.rs) | an autopilot from its parts, which flies a line and an orbit | [Flight](flight/index.md#example) |
| [`own_path_law`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/own_path_law.rs) | a path law of your own beside a usual one | [Parts of your own](../guides/extending/parts.md#example-a-path-law) |
| [`outside`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/outside.rs) | GNSS is lost, with and without another source of positions | [Sources of positions](../guides/extending/outside.md#example) |
| [`ranking`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/ranking.rs) | GNSS is led astray, and the order of the sources decides what happens | [Sources of positions](../concepts/position-sources.md#which-source-goes-first) |
| [`without_gnss`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/without_gnss.rs) | a whole mission without a GNSS receiver | [Sources of positions](../guides/extending/outside.md#arming-without-gnss) |
| [`indoors`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/indoors.rs) | a multirotor in a room, by a lidar and by tags, and what it does when it sees nothing any more | [Sources of positions](../guides/extending/outside.md#fly-in-a-room) |
| [`many_vehicles`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/many_vehicles.rs) | two vehicles in one process, or as many as you like, and missions from outside of the autopilot | [Many vehicles](flight/many.md) |

## Robots on wheels and boats

| Program | What it shows | Tutorial or guide |
|---|---|---|
| [`on_wheels`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/on_wheels.rs) | one robot on one track, with five sets of sensors | [Robots on wheels](flight/wheels.md#compare-five-sensor-sets-on-a-track) |
| [`rover_mission`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/rover_mission.rs) | a whole mission round a house, and what the robot does when it loses GNSS | [Robots on wheels](flight/wheels.md#whole-missions) |
| [`boat_mission`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/boat_mission.rs) | the mission of a boat in a current, and what it does when it loses GNSS | [Boats](flight/boats.md#steps) |
| [`boat_by_hand`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/boat_by_hand.rs) | a boat without a magnetometer that is steered by hand until it knows its heading | [Start while it moves](../guides/extending/alignment.md) |
| [`rooms`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/rooms.rs) | simulated rooms and what a lidar sees in them | [Rooms and a lidar](rooms/index.md#run-the-example) |
| [`mapping`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/mapping.rs) | a map from scans whose places are known | [Maps](rooms/maps.md) |
| [`slam`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/slam.rs) | a map of a building that the robot doesn't know | [Mapping an unknown building](rooms/slam.md) |
| [`saved_map`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/saved_map.rs) | a map that goes on for ten more days, while a shelf is moved | [Going on with a saved map](rooms/saved-map.md) |
| [`driving`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/driving.rs) | from room to room by that map, around boxes that weren't there before | [Driving to a goal](rooms/driving.md) |
| [`job`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/job.rs) | three places one after the other, with a cart in the corridor and a shut door | [Driving to a goal](rooms/driving.md#many-places-and-when-it-is-stuck) |
| [`lanes`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/lanes.rs) | a corridor where robots keep to the right | [Driving to a goal](rooms/driving.md#lanes-some-of-them-one-way) |
| [`cover`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/cover.rs) | a robot that sweeps a whole room in rows | [Driving to a goal](rooms/driving.md#over-a-whole-floor) |
| [`dock`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/dock.rs) | a robot that drives onto its charger by the shape that its lidar sees | [Driving to a goal](rooms/driving.md#onto-a-dock) |
| [`collision_guard`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/collision_guard.rs) | a broken planner that drives at the walls, and a guard that stops the robot before each | [Stopping before a collision](rooms/guard.md) |

## Block diagrams

| Program | What it shows | Tutorial or guide |
|---|---|---|
| [`diagram_first_loop`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/diagram_first_loop.rs) | a turn to a heading, from three blocks | [A first loop](diagrams/first-loop.md) |
| [`block_diagram`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/block_diagram.rs) | a motor and its speed controller as a diagram | [Controllers](diagrams/control.md) |
| [`diagram_sensors`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/diagram_sensors.rs) | a gyro next to an engine, with filters and an alarm | [Sensors and filters](diagrams/sensors.md) |
| [`diagram_plant`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/diagram_plant.rs) | a model of a boat, and a zigzag test for it | [Models of the vehicle](diagrams/plants.md) |
| [`diagram_estimation`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/diagram_estimation.rs) | the position and the current, also without GNSS | [Estimation](diagrams/estimation.md) |
| [`diagram_careful`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/diagram_careful.rs) | a cart that slows down when its filter isn't sure of the position | [Estimation](diagrams/estimation.md#several-sensors-and-how-sure-the-filter-is) |
| [`diagram_path_following`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/diagram_path_following.rs) | one line and three guidance laws in a current | [Guidance](diagrams/guidance.md) |
| [`diagram_whole_boat`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/diagram_whole_boat.rs) | from sensors to rudder, along three legs | [A whole vehicle](diagrams/whole-vehicle.md) |
| [`attitude_diagram`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/attitude_diagram.rs) | a diagram of your own that holds the attitude in the autopilot | [In the autopilot](diagrams/autopilot.md#fly-your-own) |

## Drivers

| Program | What it shows | Tutorial or guide |
|---|---|---|
| [`lidar_driver`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/lidar_driver.rs) | a map from the bytes that a lidar sends over a bad line | [Drivers](../guides/extending/drivers.md) |
| [`imu_driver`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/imu_driver.rs) | the turns that an IMU chip measures, although its clock is wrong | [Drivers](../guides/extending/drivers.md) |

## Logs

| Program | What it shows | Tutorial or guide |
|---|---|---|
| [`log_with_fault`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-examples/examples/log_with_fault.rs) | writes a made-up PX4 log with a fault in it | [Doctor](../guides/cli/doctor.md) |

## Configs for the command line

These need no code, only the [installed](getting-started.md) `brant`:

| File | What it is |
|---|---|
| `examples/demo/multirotor.toml`, `examples/demo/fixed-wing.toml` | [a whole mission](../guides/cli/fly.md) from the ground to the ground, with a GNSS outage |
| `examples/three-imus.toml` | the same mission with [three IMUs](../guides/cli/multiple-imus.md), of which one fails |
| `examples/three-receivers.toml` | the same mission with [three GNSS receivers](../guides/cli/multiple-receivers.md), of which one goes wrong |
| `examples/multirotor.toml`, `examples/fixed-wing.toml` | [legs](../guides/cli/fly.md) in the air |
| `examples/sensors.toml` | the [sensors](../guides/cli/fly.md#configure-sensors) of a vehicle, for a flight to name |
| `examples/planned-flight.toml`, `examples/route.toml` | hills and fences to [plan around with `brant fly`](../guides/cli/fly.md#plan-a-route-around-hills-and-fences) |
| `examples/qgroundcontrol.toml` | a vehicle for [QGroundControl](../guides/cli/qgroundcontrol.md) to command |

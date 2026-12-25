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
| `autopilot` | an autopilot from its parts, which flies a line and an orbit | [Flight](../flight/index.md#example) |
| `own_path_law` | a path law of your own beside a usual one | [Parts of your own](../extending/parts.md#example-a-path-law) |
| `outside` | GNSS is lost, with and without another source of positions | [Sources of positions](../extending/outside.md#example) |
| `ranking` | GNSS is led astray, and the order of the sources decides what happens | [Sources of positions](../extending/outside.md#which-source-goes-first) |
| `without_gnss` | a whole mission without a GNSS receiver | [Sources of positions](../extending/outside.md#arming-without-gnss) |

## Robots on wheels

| Program | What it shows | Page |
|---|---|---|
| `on_wheels` | one robot on one track, with five sets of sensors | [Robots on wheels](../flight/wheels.md#example) |
| `rooms` | simulated rooms and what a lidar sees in them | [Rooms and a lidar](../rooms/index.md#example) |
| `mapping` | a map from scans whose places are known | [Maps](../rooms/maps.md) |
| `slam` | a map of a building that the robot doesn't know | [Mapping an unknown building](../rooms/slam.md) |
| `driving` | from room to room by that map, around boxes that weren't there before | [Driving to a goal](../rooms/driving.md) |

## Block diagrams and drivers

| Program | What it shows | Page |
|---|---|---|
| `block_diagram` | a motor and its speed controller as a diagram | [Block diagrams](../extending/diagrams.md#a-diagram) |
| `attitude_diagram` | a diagram of your own that holds the attitude in the autopilot | [Block diagrams](../extending/diagrams.md#a-diagram-of-your-own-in-the-autopilot) |
| `lidar_driver` | a map from the bytes that a lidar sends over a bad line | [Drivers](../extending/drivers.md) |
| `imu_driver` | the turns that an IMU chip measures, although its clock is wrong | [Drivers](../extending/drivers.md) |

## Logs

| Program | What it shows | Page |
|---|---|---|
| `log_with_fault` | writes a made-up PX4 log with a fault in it | [Doctor](../tool/doctor.md) |

## Configs for the command line

These need no code, only the [installed](../getting-started.md) `brant`:

| File | What it is |
|---|---|
| `examples/demo/multirotor.toml`, `examples/demo/fixed-wing.toml` | [a whole mission](../tool/fly.md) from the ground to the ground, with a GNSS outage |
| `examples/multirotor.toml`, `examples/fixed-wing.toml` | [legs](../tool/fly.md) in the air |
| `examples/route.toml` | hills and fences to [plan](../tool/plan.md) around |
| `examples/qgroundcontrol.toml` | a vehicle for [QGroundControl](../tool/qgroundcontrol.md) to command |

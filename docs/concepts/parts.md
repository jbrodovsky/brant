# How the parts fit

## One loop

It looks the same in the simulator and on a vehicle:

```text
        sensor events            solution              actuators
Plant ----------------> Estimator --------> control ---------------> Plant
```

- A **`Plant`** gives sensor events and takes settings for the actuators. It is a simulator of `strapdown-physics`, or the
  drivers of a real vehicle.
- An **`Estimator`** says where the vehicle is and how it moves, and how sure that is.
- An **`Autopilot`** has the estimator, a path follower, an attitude controller and a vehicle in it. Its `step` takes the sensor
  events and returns settings for the actuators. [Flight](../learn/flight/index.md) goes through it step by step.
- A **`Commander`** around it takes a vehicle through [a whole mission](missions.md), from disarmed to disarmed.

`step` is a plain function without threads, a clock or I/O. Your program calls it, at a steady rate.

## What can be swapped

Every part is a type parameter, so a swap is a change of one line, and costs nothing while the program runs.

| Part | Trait | What is there |
|---|---|---|
| Filter in the `Ins` | `InsFilter` | any Gaussian filter of [estimate](https://jbrodovsky.github.io/estimate/), such as `Ekf` and `Ukf` |
| Estimator | `Estimator` | `Ins`, and `PlanarNavigator` for [flat ground](../learn/flight/wheels.md) |
| Path law | `CourseLaw` | `LineOfSight`, `IntegralLineOfSight`, `VectorField`, `PurePursuit` of [orientate](https://jbrodovsky.github.io/orientate/) |
| Attitude law | `AttitudeLaw` | `AttitudeController` of [regulate](https://jbrodovsky.github.io/regulate/), `PidAttitude` |
| Law for a boat or a rover | `MotionLaw` | `PidSteering`, `TurnToHeading` |
| Vehicle | `Vehicle` | `Multirotor`, `FixedWing`, `DifferentialRobot` |

All 32 combinations of two filters, four path laws, two attitude laws and two aircraft fly in the tests.
[Parts of your own](../guides/extending/parts.md) shows how to add one.

**The settings do depend on each other.** The attitude has to be faster than the position, for example. The modules `x500` and
`aerosonde` have settings of every part that were flown together.

## The crates

These can run on a microcontroller. They are `no_std` and never allocate:

| Crate | What it does |
|---|---|
| `brant-flight` | the autopilot: guidance, control, mixing, the mission and failsafes |
| `brant-msgs` | [the messages](../guides/extending/firmware.md#with-a-second-computer) between the microcontroller that flies and a computer that plans |
| `brant-mavlink` | lets [QGroundControl](../guides/cli/qgroundcontrol.md) and others who speak MAVLink watch, plan and command |
| `brant-drivers` | reads what [sensors](../guides/extending/drivers.md) send |
| `brant-blocks` | [block diagrams](../learn/diagrams/index.md) as Rust code |

These are for a computer with an operating system:

| Crate | What it does |
|---|---|
| `brant-cli` | [the `brant` command](../guides/cli/index.md) |
| `brant-map` | [maps and SLAM](../learn/rooms/maps.md) from the scans of a 2D lidar |
| `brant-route` | [drives a robot](../learn/rooms/driving.md) to a place on such a map |
| `brant-world` | [simulated rooms](../learn/rooms/index.md), with a lidar and a robot that carries it |
| `brant-devices` | simulated devices that send the same bytes as real ones, for testing drivers |
| `brant-logs` | reads flight logs of PX4, ArduPilot and Brant |
| `brant-doctor` | finds [what is wrong](../guides/cli/doctor.md) with the navigation in such a log |

You don't need all of it. `brant-blocks`, `brant-map` and `brant-drivers` work without the autopilot, for example.

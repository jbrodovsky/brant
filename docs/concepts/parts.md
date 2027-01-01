# How the parts fit

How Brant divides a vehicle into interchangeable parts, how they run in one loop, and which crates run on a
microcontroller versus a computer.

## Explanation

### One loop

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

### What can be swapped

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

### The crates

`brant` is the autopilot, and the crate to add for one of your own:

```toml
[dependencies]
brant = { git = "https://github.com/jbrodovsky/brant", rev = "<commit>" }
```

The other crates work without it, or are programs:

| Crate | What it does | On a microcontroller |
|---|---|---|
| `brant` | the autopilot: guidance, control, mixing, the mission and failsafes, and [block diagrams](../learn/diagrams/index.md) as Rust code | yes |
| `brant-msgs` | [the messages](../guides/extending/firmware.md#with-a-second-computer) between the microcontroller that flies and a computer that plans | yes |
| `brant-drivers` | reads what [sensors](../guides/extending/drivers.md) send | yes |
| `brant-cli` | [the `brant` command](../guides/cli/index.md) | no |

Everything else is a module of `brant`, behind a feature of the same name. None is on by default:

| Feature | What its module does | On a microcontroller |
|---|---|---|
| `msgs` | the vehicle's end of the line to a computer that plans | yes |
| `mavlink` | lets [QGroundControl](../guides/cli/qgroundcontrol.md) and others who speak MAVLink watch, plan and command | yes |
| `board` | test support, no part of the autopilot: flies a recorded mission again, to [check it on a board](../guides/vehicle/same-on-a-board.md) | yes |
| `map` | [maps and SLAM](../learn/rooms/maps.md) from the scans of a 2D lidar | no |
| `route` | [drives a robot](../learn/rooms/driving.md) to a place on such a map | no |
| `tags` | finds [AprilTags](../guides/extending/tags.md) in the pictures of a camera, and the vehicle by them | no |
| `world` | [simulated rooms](../learn/rooms/index.md), with a lidar and a robot that carries it | no |
| `devices` | simulated devices that send the same bytes as real ones, for testing drivers | no |
| `logs` | reads flight logs of PX4, ArduPilot and Brant | no |
| `doctor` | finds [what is wrong](../guides/cli/doctor.md) with the navigation in such a log | no |

## Limits

**The settings depend on each other.** Swapping a part compiles as long as the traits match, but the inner and outer
loops still have to be tuned together: the attitude controller has to be faster than the position controller, for
example. The modules `x500` and `aerosonde` have settings of every part that were flown together in simulation.

The 32 tested combinations establish that those parts fly together in simulation, not on a real vehicle.

## Related pages

- [Getting started](../learn/getting-started.md): install Brant, fly the demo and swap one part.
- [Flight](../learn/flight/index.md): build an autopilot from its parts in Rust.
- [Parts of your own](../guides/extending/parts.md): implement a custom law or estimator behind one of these traits.
- [Design decisions](design.md): why the step is a plain function and why parts are type parameters.

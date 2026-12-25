# Brant

An autopilot for multirotors and fixed-wing aircraft in Rust, made of parts that you can swap. It flies on the inertial
navigation of [strapdown](https://github.com/jbrodovsky/strapdown-rs/tree/v2). The code that flies in the simulator is the code
for the microcontroller: it is `no_std`, never allocates and never panics.

!!! warning "In development"
    It has flown in simulation only, never on a real vehicle.

## Fly the demo

```bash
cargo run --release -p brant-cli -- fly examples/demo/multirotor.toml
```

A simulated quadrotor takes off, flies to a waypoint, stays there for 60 s, returns and lands. A wind of 6 m/s blows,
and for 30 s there is no GNSS, which is the kink in its line:

![Seen from above: a straight line there and back, with a kink of 32 m](figures/demo_multirotor.svg)

The plots and a log are in `target/demo/multirotor`. To see that parts can be swapped, open
`examples/demo/multirotor.toml`, change `kind = "ekf"` to `"ukf"`, and fly again.

For a vehicle of your own, begin with [From numbers to a board](vehicle/index.md).

## Drive a robot through rooms

```bash
cargo run --release -p brant-cli -- drive --to 7.5,9.5 --to 3,13.5
```

A small robot with a lidar maps an office that it doesn't know, and then drives where you say by that map. [Drive](tool/drive.md) goes
on from there.

## One loop

```text
        sensor events            solution              actuators
Plant ----------------> Estimator --------> control ---------------> Plant
```

An `Autopilot` has an estimator, a path follower, an attitude controller and a vehicle in it. Its `step` takes the sensor
events and returns settings for the actuators. The `Plant` is a simulator of `strapdown-physics`, or the drivers of a
real vehicle. [Flight](flight/index.md) goes through it step by step.

## What can be swapped

Every part is a type parameter, so a swap is a change of one line, and costs nothing while the program runs.

| Part | Trait | What is there |
|---|---|---|
| Filter in the `Ins` | `InsFilter` | any Gaussian filter of [estimate](https://jbrodovsky.github.io/estimate/), such as `Ekf` and `Ukf` |
| Estimator | `Estimator` | `Ins`, and `PlanarNavigator` for flat ground |
| Path law | `CourseLaw` | `LineOfSight`, `IntegralLineOfSight`, `VectorField`, `PurePursuit` of [orientate](https://jbrodovsky.github.io/orientate/) |
| Attitude law | `AttitudeLaw` | `AttitudeController` of [regulate](https://jbrodovsky.github.io/regulate/), `PidAttitude` |
| Law for a boat or a rover | `MotionLaw` | `PidSteering`, `TurnToHeading` |
| Vehicle | `Vehicle` | `Multirotor`, `FixedWing`, `DifferentialRobot` |

All 32 combinations of two filters, four path laws, two attitude laws and two vehicles fly in the tests.
[Parts of your own](extending/parts.md) shows how to add one.

An autopilot in the air can't just stop with an error, so `Autopilot::step` always returns settings for the actuators. If a
part fails, the vehicle goes on with what it had last, and the `Status` says which part it was and since when.

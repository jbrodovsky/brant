# brant { .crate-title }

<div class="crate-hero" markdown>

![brant: Open-source autopilot in Rust. The same code in simulation and in flight.](assets/brand/banner-light.svg#only-light)
![brant: Open-source autopilot in Rust. The same code in simulation and in flight.](assets/brand/banner-dark.svg#only-dark)

[Get started](getting-started.md){ .md-button .md-button--primary }
[Flight](flight/index.md){ .md-button }
[The command-line tool](tool/index.md){ .md-button }
[Source](https://github.com/jbrodovsky/brant){ .md-button }

</div>

An autopilot for multirotors, fixed-wing aircraft and small robots on wheels, in Rust, made of parts that you can swap.

It flies on the inertial navigation of [strapdown](https://github.com/jbrodovsky/strapdown-rs/tree/v2). The code that flies in the
simulator is the code for the microcontroller: it is `no_std`, never allocates and never panics.

!!! warning "Status: in development"
    It has flown in simulation only, never on a real vehicle. Nothing is on crates.io yet, and any interface can still
    change. If you want to fly today, use PX4 or ArduPilot.

## What it does

Several times a second, it turns what the sensors measured into settings for the motors and surfaces:

```mermaid
flowchart TB
  plant["Plant<br>a simulator, or real drivers"] -- sensor events --> estimator[Estimator]
  estimator -- solution --> control["Path, attitude and mixing"]
  control -- actuators --> plant
```

With the program [installed](getting-started.md), one command flies a whole mission:

```bash
brant fly examples/demo/multirotor.toml
```

A simulated quadrotor takes off, flies to a waypoint, stays there for 60 s, returns and lands. A wind of 6 m/s blows,
and for 30 s there is no GNSS, which is the kink in its line:

![Seen from above: a straight line there and back, with a kink of 32 m](figures/demo_multirotor.svg)

## Where to go

| | |
|---|---|
| [**Getting started**](getting-started.md) | install `brant`, fly the demo and swap a part |
| [**Concepts**](concepts/parts.md) | how the parts fit together, frames and units, what happens when a part fails |
| [**Flight**](flight/index.md) | from a line on the map to motor settings, for each kind of vehicle, and whole missions |
| [**Rooms**](rooms/index.md) | a robot with a lidar that maps a building and drives through it |
| [**The command-line tool**](tool/index.md) | fly, plan and drive without writing code, and find what is wrong in a flight log |
| [**Your own vehicle**](vehicle/index.md) | from the numbers of your quadrotor to a program for its microcontroller |
| [**Block diagrams**](diagrams/index.md) | sensors, estimation, guidance and control wired up as in Simulink, and the diagram is the flight code |
| [**Making it yours**](extending/parts.md) | laws, estimators, drivers and firmware of your own |
| [**Examples**](examples/index.md) | every program that this guide quotes |

## Principles

- **The code that flies is the code that is simulated.** On an emulated Cortex-M7, a whole flight gives the same digits as on a
  desktop.
- **Parts that can be swapped.** No part knows which others it works with. Each is a trait that you can implement.
- **A step always ends in settings for the actuators.** An aircraft can't just stop with an error. If a part fails, the
  vehicle [goes on with what it had last](concepts/failures.md), and the status says which part it was and since when.
- **It can be repeated.** The same config gives the same flight, bit for bit, on the same machine.
- **Limits are written down.** Where something doesn't work, or was only simulated, the page says so.

## What it can't do yet

- **Fly a real vehicle.** It has [drivers](extending/drivers.md) for a lidar, a GNSS receiver and an IMU chip that no real
  one has tried, and no board has run it. [`brant record`](tool/record.md) is the way to try the last two without flying.
- **Take boats and robots on wheels through a mission.** They follow paths or drive to a goal. Only aircraft fly whole missions.
- **See obstacles in the air.** Only a robot on wheels maps rooms and drives around things. An aircraft plans around the
  areas and hills that you give it, and knows of nothing else.
- **Do everything that a ground station offers.** QGroundControl can watch, plan and command, but
  [some of its buttons](tool/qgroundcontrol.md#buttons-for-brant) need an autopilot that it knows.

The [milestones](https://github.com/jbrodovsky/brant/milestones) say what comes next, without dates.

## Scope

Brant has what depends on the kind of vehicle and flies it. What is of use without an autopilot is in four crates of its own,
and each works alone: navigation and vehicle physics in [strapdown](https://github.com/jbrodovsky/strapdown-rs/tree/v2), filters in
[estimate](https://jbrodovsky.github.io/estimate/), controllers in [regulate](https://jbrodovsky.github.io/regulate/), and
guidance laws in [orientate](https://jbrodovsky.github.io/orientate/).

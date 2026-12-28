---
template: home.html
hide:
  - navigation
  - toc
---

<div class="brant-home-intro crate-hero" markdown>

![brant — open-source autopilot in Rust](assets/brand/banner-light.svg#only-light)
![brant — open-source autopilot in Rust](assets/brand/banner-dark.svg#only-dark)

# The code that flies in the simulator is the code on the microcontroller

Brant is an autopilot in Rust for multirotors, fixed-wing aircraft, rovers and boats. Try a whole mission, change a part,
and build the same flight code for a microcontroller. The flight loop is `no_std`, never allocates and never panics.

[Try the simulator](learn/paths/try-it.md){ .md-button .md-button--primary }
[Explore the guide](learn/index.md){ .md-button }
[Source](https://github.com/jbrodovsky/brant){ .md-button }

</div>

!!! warning "Simulation only · pre-release"
    Brant has flown in simulation only, never on a real vehicle. Nothing is on crates.io yet, and interfaces can still
    change. If you want to fly today, use PX4 or ArduPilot.

## Start where you are

<div class="brant-paths" markdown>

<div class="brant-path" markdown>

### Try it in the simulator

Install Brant, fly a demo and inspect what happened. You need no vehicle to begin.

[Fly your first mission →](learn/paths/try-it.md)

</div>

<div class="brant-path" markdown>

### Build my own vehicle

Put in your vehicle's numbers, test the result and work towards a board build.

[Follow the vehicle path →](learn/paths/build-a-vehicle.md)

</div>

<div class="brant-path" markdown>

### Extend the crates

Replace a control law or estimator, connect a source of positions, or write a driver.

[Make a part of your own →](learn/paths/extend-the-crates.md)

</div>

<div class="brant-path" markdown>

### Teach a course

Start with room-mapping exercises, then explore guidance and control through block diagrams.

[Plan a practical course →](learn/paths/teach-a-course.md)

</div>

</div>

## Watch a mission

With Brant [installed](learn/getting-started.md), one command flies a simulated quadrotor to a waypoint and home:

```bash
brant fly examples/demo/multirotor.toml
```

A wind of 6 m/s blows. GNSS stops for 30 s, and the estimated position drifts by about 32 m before fixes return.
This figure shows the demo from above.

<div class="brant-demo">
  <div class="demo-flight">
    <picture class="demo-flight-light">
      <source media="(prefers-reduced-motion: reduce)"
              srcset="figures/demo_hero-light-static.svg">
      <img src="figures/demo_hero-light.svg" width="800" height="500"
           alt="Simulation only: take-off, waypoint, 60 s hover, return and landing in wind. Dashed orange marks GNSS lost from 100 to 130 s; about 32 m peak navigation error.">
    </picture>
    <picture class="demo-flight-dark">
      <source media="(prefers-reduced-motion: reduce)"
              srcset="figures/demo_hero-dark-static.svg">
      <img src="figures/demo_hero-dark.svg" width="800" height="500"
           alt="Simulation only: take-off, waypoint, 60 s hover, return and landing in wind. Dashed orange marks GNSS lost from 100 to 130 s; about 32 m peak navigation error.">
    </picture>
  </div>
</div>

[Run and inspect the demo](learn/getting-started.md#fly-the-demo) · [Understand the parts](concepts/parts.md)

## Parts you can change

The control laws, estimator and devices are interchangeable parts. Use the defaults to begin, then
[replace one](guides/extending/parts.md) without rewriting the rest of the vehicle. With
[block diagrams](learn/diagrams/index.md), the connections you draw are the code the vehicle runs.

The guide has four kinds of page: [Learn](learn/index.md) for a first working result,
[Guides](guides/index.md) for a task, [Reference](reference/index.md) for lookup, and
[Concepts](concepts/index.md) for the reasoning behind the parts.

## Principles

- **The code that flies is the code that is simulated.** On an emulated Cortex-M7, a whole flight gives the same digits as on a
  desktop.
- **Parts that can be swapped.** No part knows which others it works with. Each is a trait that you can implement.
- **A step always ends in settings for the actuators.** An aircraft can't just stop with an error. If a part fails, the
  vehicle [goes on with what it had last](concepts/failures.md), and the status says which part it was and since when.
- **It can be repeated.** The same config gives the same flight, bit for bit, on the same machine.
- **Limits are written down.** Where something doesn't work, or was only simulated, the page says so.

## What it can't do yet

- **Fly a real vehicle.** It has [drivers](guides/extending/drivers.md) for lidars, a GNSS receiver, an IMU chip, motion capture and a robot base that no real
  one has tried, and no board has run it. [`brant record`](guides/cli/record.md) is the way to try the last two without flying.
- **See obstacles in the air.** Only a robot on wheels maps rooms and drives around things. An aircraft plans around the
  areas and hills that you give it, and knows of nothing else. A boat sees nothing either.
- **Do everything that a ground station offers.** QGroundControl can watch, plan and command, but
  [some of its buttons](guides/cli/qgroundcontrol.md#buttons-for-brant) need an autopilot that it knows.

The [milestones](https://github.com/jbrodovsky/brant/milestones) say what comes next, without dates.

## Scope

Brant has what depends on the kind of vehicle and flies it. What is of use without an autopilot is in four crates of its own,
and each works alone: navigation and vehicle physics in [strapdown](https://github.com/jbrodovsky/strapdown-rs/tree/v2), filters in
[estimate](https://jbrodovsky.github.io/estimate/), controllers in [regulate](https://jbrodovsky.github.io/regulate/), and
guidance laws in [orientate](https://jbrodovsky.github.io/orientate/).

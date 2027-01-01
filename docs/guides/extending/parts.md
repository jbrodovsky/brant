# Parts of your own

No part knows which others it works with. So you can write one, and use the rest as it is.

| Part | What to implement | Lines in the example | Where the example is |
|---|---|---|---|
| Path law | `orientate`'s `Guidance` | 13 | [below](#example-a-path-law) |
| Attitude law | `regulate`'s `Controller`, and `AttitudeLaw` | 21 | documentation of `AttitudeLaw` |
| Aircraft | `Vehicle`, and `FromPath` for its command | 60 | documentation of `Vehicle` |
| Boat or rover | `Vehicle` | 39 | documentation of `HeadingSpeed` |
| Vehicle for whole missions | `Manoeuvres` as well | 40 | documentation of `Manoeuvres` |
| Estimator | `Estimator`, or a filter or a measurement for an `Ins` | 9 to 200 | [below](#example-an-estimator) |

Any of these can also be a [block diagram](../../learn/diagrams/autopilot.md#fly-your-own) inside.

## Before you start

You need a source checkout of Brant with Rust installed to run the Cargo examples below. Read [How the parts fit](../../concepts/parts.md) to see how the traits connect, and generate the API documentation when implementing a trait:

```bash
cargo doc --workspace --all-features --no-deps --open
```

## Steps

### Vehicles that don't fly

An aircraft needs an attitude and a thrust to follow its command. A boat or a rover needs a heading and a speed. A
`Vehicle` says which with its type `Motion`, and the law between the vehicle's command and its actuators has to fit:

| Vehicle | `Motion` | What the law asks the actuators for | Law |
|---|---|---|---|
| Aircraft | `AttitudeThrust` | `TorqueThrust`: a torque about each axis and a thrust | any `AttitudeLaw` |
| Boat or rover that a force pushes | `HeadingSpeed` | `YawThrust`: a torque about the down axis and a thrust | `PidSteering` |
| Robot whose wheels hold their own speed | `WheelMotion` | `SpeedTurn`: a speed and a turn rate | `TurnToHeading` |

All else is the same `Autopilot`: the estimator, the path laws, and what happens when a part fails. A law for the wrong
kind doesn't compile. For a vehicle that fits none, implement `Motion` and `MotionLaw`.

!!! note
    There is a [robot with two driven wheels](../../learn/flight/wheels.md), and a [boat with two
    propellers](../../learn/flight/boats.md). Both go through whole missions, and `brant sail` has the boat.

### Example: a path law

This law flies towards its leg at an angle that grows with the distance, up to 45°:

```rust
--8<-- "crates/brant-examples/examples/own_path_law.rs:law"
```

It goes where the other one was. Nothing else changes:

```rust
--8<-- "crates/brant-examples/examples/own_path_law.rs:swap"
```

Run the example from the Brant workspace:

```bash
cargo run --release -p brant-examples --example own_path_law
```

An x500 starts 20 m beside a line, once with this law and once with `LineOfSight`:

```text
Largest distance from the line over the last 10 s:
  own law:       0.53 m
  line of sight: 0.52 m
```

![Both tracks come back to the line at 45 degrees and then stay on it](../../figures/own_path_law.svg)

**A path law must also say how fast the course turns**, which is `path_course_rate` here. An aircraft steers by it: with a
rate of zero, an Aerosonde flew 26 m beside an orbit instead of 2 m, and no part failed.

### Example: an estimator

There are four ways to one, from the least work to the most freedom:

1. **Give an `Ins` one more measurement.** It needs a model of what you measure. If the sensor has an error that lasts, give the filter a
   [state of your own](states.md) for it, too.
2. **Change what an `Ins` gives out.** Wrap it, and pass the events on.
3. **Bring a filter of your own.** The `Ins` goes on with the gates, the gaps and the split at a fix.
4. **Implement `Estimator`.** It has two functions, `handle` and `solution`.

The first and the last are in [`examples/own-navigation`](https://github.com/jbrodovsky/brant/tree/main/examples/own-navigation),
a package of its own outside of Brant's workspace, as yours would be. The other two are in
[`own_estimators.rs`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-flight/tests/closed_loop/own_estimators.rs).

The commander takes either in the same place. It makes a new estimator with every arming, from what the
[alignment](../../concepts/missions.md) has found out on the ground:

```rust
--8<-- "examples/own-navigation/src/main.rs:swap"
```

**Nothing else knows where the solution comes from.** An x500 flies twice round a square on each. Where GNSS is lost, that is 30 s after
the start of the simulation:

```bash
cd examples/own-navigation
cargo run --release
```

```text
fixed gains: down after 91 s, 1.5 m from the start, at most 2.3 m off while it trusted its position
fixed gains, GNSS lost: down after 64 s, 44.6 m from the start, at most 1.4 m off while it trusted its position
  at 67 s: the navigation is lost: the position is too uncertain
beacons, GNSS lost: down after 92 s, 0.4 m from the start, at most 0.5 m off while it trusted its position
beacons, both lost: down after 71 s, 92.9 m from the start, at most 3.1 m off while it trusted its position
  at 78 s: the navigation is lost: the position is too uncertain
```

The failsafe goes by how uncertain the solution says it is, so that has to be honest. An estimator that always says that it is good to
1 m is trusted, however wrong it is.

#### An estimator from scratch

This one has fixed gains instead of a filter:

```rust
--8<-- "examples/own-navigation/src/observer.rs:estimator"
```

- **It says how good it is.** Its deviation grows with the time since the last fix. That is why the vehicle comes down after 37 s
  without GNSS.
- **It reports each measurement that it uses.** Without reports, the vehicle flies the same mission, but the autopilot
  soon doubts the position, and says so in its status.
- **It lets no IMU sample go missing.** `Estimator` in the documentation of strapdown has the rules. With them, the autopilot
  bridges a sample that is lost.

#### One more measurement

Four beacons with a radio tell how far away they are. An `Ins` needs to know what it should expect to measure, how uncertain
that is, and how it changes with the state:

```rust
--8<-- "examples/own-navigation/src/beacons.rs:model"
```

A type around the `Ins` hands the measurements in, because the autopilot only passes on the events that it knows:

```rust
--8<-- "examples/own-navigation/src/beacons.rs:wrapper"
```

If your source gives a whole position, you need none of this: send it as a [position from outside](outside.md). That also gives it
a place in the ranking of the sources, and the autopilot watches it. What an estimator takes in by itself has neither.

## Check the result

Compare your implementation beside the stock part on the same simulated mission:

- In `own_path_law`, both tracks join the line and stay within 0.53 m over the last 10 s.
- In `examples/own-navigation`, both estimators finish the mission when their sensors work and trigger `the navigation is lost: the position is too uncertain` when their position sources are lost.

## Limits

The examples above run in simulation only (`x500` and `Aerosonde`).

- A path law that omits `path_course_rate` still compiles and triggers no fault, but degrades curved-path tracking (26 m beside an orbit instead of 2 m on a simulated Aerosonde).
- The failsafe trusts the uncertainty reported by your estimator; an estimator that understates its uncertainty will be trusted even when its position is wrong.
- Measurements fed directly into a custom estimator wrapper are not ranked or watched by the autopilot's position-source checks.

## Next

- [Sources of positions](outside.md): supply whole positions or velocities from outside the estimator.
- [How the parts fit](../../concepts/parts.md): understand the loop and crate boundaries.
- [In the autopilot](../../learn/diagrams/autopilot.md#fly-your-own): build a custom part as a block diagram.

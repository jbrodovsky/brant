# Parts of your own

No part knows which others it works with. So you can write one, and use the rest as it is.

| Part | What to implement | Lines in the example | Where the example is |
|---|---|---|---|
| Path law | `orientate`'s `Guidance` | 13 | below |
| Attitude law | `regulate`'s `Controller`, and `AttitudeLaw` | 21 | documentation of `AttitudeLaw` |
| Aircraft | `Vehicle`, and `FromPath` for its command | 60 | documentation of `Vehicle` |
| Boat or rover | `Vehicle` | 39 | documentation of `HeadingSpeed` |
| Vehicle for whole missions | `Manoeuvres` as well | 40 | documentation of `Manoeuvres` |
| Estimator | `Estimator`, or a filter that an `Ins` runs | 9 to 43 | [`own_estimators.rs`](https://github.com/jbrodovsky/brant/blob/main/crates/brant-flight/tests/closed_loop/own_estimators.rs) |

Any of these can also be a [block diagram](../diagrams/autopilot.md#fly-your-own) inside.

The documentation is that of `cargo doc --workspace --all-features --no-deps --open`.

## Vehicles that don't fly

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
    There is a [robot with two driven wheels](../flight/wheels.md), and the tests have a simulated boat. `brant fly` has
    neither, and nobody has sent one through a whole mission.

## Example: a path law

This law flies towards its leg at an angle that grows with the distance, up to 45°:

```rust
--8<-- "crates/brant-examples/examples/own_path_law.rs:law"
```

It goes where the other one was. Nothing else changes:

```rust
--8<-- "crates/brant-examples/examples/own_path_law.rs:swap"
```

```bash
cargo run --release -p brant-examples --example own_path_law
```

An x500 starts 20 m beside a line, once with this law and once with `LineOfSight`:

```text
Largest distance from the line over the last 10 s:
  own law:       0.53 m
  line of sight: 0.52 m
```

![Both tracks come back to the line at 45 degrees and then stay on it](../figures/own_path_law.svg)

**A path law must also say how fast the course turns**, which is `path_course_rate` here. An aircraft steers by it: with a
rate of zero, an Aerosonde flew 26 m beside an orbit instead of 2 m, and no part failed.

## Example: an estimator

There are three ways to one, from the least work to the most freedom:

1. **Change what an `Ins` gives out.** Wrap it, and pass the events on.
2. **Bring a filter of your own.** The `Ins` goes on with the gates, the gaps and the split at a fix.
3. **Implement `Estimator`.** It has two functions, `handle` and `solution`.

[`strapdown-cli`'s README](https://github.com/jbrodovsky/strapdown-rs/blob/v2/crates/strapdown-cli/README.md#estimators-of-ones-own) has a complete one that is replayed beside the EKF.

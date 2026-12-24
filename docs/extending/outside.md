# Positions from outside

A program that finds the position or the velocity of the vehicle in its own way can tell the autopilot: from a beacon, a
map or a camera, say. Brant doesn't know how it works. It listens, and **it flies just the same if nobody ever says
anything.**

## Example

An x500 flies along a line. After 20 s, GNSS falls silent. A second source sends a position twice a second, good to 2 m,
which takes 200 ms to arrive:

![The distance from the line over the time. Without another source it grows to 66 m in 40 s, and with one it stays below 3 m](../figures/outside.svg)

A message is one more event of the next step:

```rust
--8<-- "crates/brant-examples/examples/outside.rs:message"
```

```rust
--8<-- "crates/brant-examples/examples/outside.rs:step"
```

```bash
cargo run --release -p brant-examples --example outside
```

```text
   0.2 s: the position of source 1: in reserve while there is GNSS
  22.2 s: the position of source 1: in use
with it: at most 2.3 m from the line
without it: at most 66.3 m from the line
```

A velocity is a `SensorSample::Velocity`. From a second computer, both come as an `OutsideFix` of `brant-msgs`, and
`VehicleEnd::receive` makes the event of it.

## What happens to a message

1. **Its time is checked.** It may be up to 1 s old. One from the future is refused, and so is one that is no newer than
   the last.
2. **It is moved to the present,** by what the estimator says of the motion since then.
3. **While there is GNSS, it stays in reserve.** It is compared with the navigation, but not used.
4. **Without GNSS, it is used** if it fits what the estimator knows. That is after 3 s without a fix that is good to 10 m.

`Status::outside` says of each source whether it is in use or in reserve, or what is wrong and since when: silent, too
late, refused or rejected. No failsafe looks at that. They look at the navigation as a whole, so with a good source the
vehicle can finish its mission, and without one it [comes down](../flight/missions.md#failsafes) when its position is lost.

## Why GNSS goes first

An estimator that uses both can't tell which of them is wrong. Before this rule, a source that drifted by 0.3 m/s pulled a
simulated x500 32 m away in two minutes, although its GNSS was good. Now a source can't change a flight while GNSS works.

The price is that a source that is better than GNSS doesn't help either while there is GNSS. And if GNSS itself is wrong
but says that it is good, no source helps.

## What to send

- **When it was measured,** on the clock of the vehicle. Not when it was sent.
- **How uncertain it is,** with the errors that stay the same from one message to the next. The estimator takes all errors
  for noise. Nobody is believed to be better than 0.5 m or 0.1 m/s, unless you lower
  `AutopilotConfig::outside`, as for [motion capture](../flight/wheels.md). If a source claims much less than its errors are, most of
  its messages are rejected, and the position can be lost as if there were none.
- **Only news.** Ten messages from one picture count as ten measurements.
- **A number for each source,** at most six kinds of message in all.

!!! warning "A source can lead the vehicle astray"
    Without GNSS, nothing notices a source that is slowly going wrong. In simulation, the x500 followed one that drifted by
    0.3 m/s for 30 m. When GNSS came back, it was on its place again within 30 s.

## How far this was tested

In simulation only, with an x500 that loses GNSS 100 m from its start, hovers there for some three minutes, flies back and
lands. All 20 flights with each source finished:

| Source | Distance from the start at the landing |
|---|---|
| Positions, 1.5 m, twice a second | 1.4 m on average, 2.8 m at most |
| The same, 900 ms late | 1.7 m on average, 3.6 m at most |
| Velocities, 0.2 m/s, ten times a second | 1.5 m on average, 2.9 m at most |
| None | the navigation is lost after 42 s or more, and it comes down |

With GNSS, 13 sources were tried: a good one, and others that jump, drift, stop, come late, send NaN or state a wrong time
or uncertainty. Each flew one short mission, and that was the same to the last bit as without a source.

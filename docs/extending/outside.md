# Sources of positions

A vehicle can learn its position from a GNSS receiver, from [motion capture](drivers.md#motion-capture), or from [tags on the walls](tags.md). **Brant doesn't
presume any of them.** You say which source you trust most, which comes next and so on. The best one that works leads.

GNSS comes from its driver. Any other program that finds a position or a velocity in its own way can tell the autopilot,
and Brant doesn't have to know how it works.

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
   0.2 s: the position of source 1: in reserve
  22.2 s: the position of source 1: in use
with it: at most 2.3 m from the line
without it: at most 66.4 m from the line
```

A velocity is a `SensorSample::Velocity`, and a heading a `SensorSample::Heading`. From a second computer, all of them come as an `OutsideFix` of `brant-msgs`, and
`VehicleEnd::receive` makes the event of it. A program that speaks MAVLink can
[send `ODOMETRY`](../tool/qgroundcontrol.md#positions-from-another-program).

## What happens to a message

1. **Its time is checked.** It may be up to 1 s old. One from the future is refused, and so is one that is no newer than
   the last.
2. **It is moved to the present,** by what the estimator says of the motion since then.
3. **While a better source leads, it stays in reserve.** It is compared with the navigation, but not used.
4. **Otherwise it is used** if it fits what the estimator knows.

`Status::outside` says of each source whether it is in use or in reserve, or what is wrong and since when: silent, too
late, refused or rejected. `Status::position_source` says who leads, and `Status::gnss` whether GNSS is used. No failsafe
looks at that. They look at the navigation as a whole, so with a good source the vehicle can finish its mission, and
without one it [comes down](../concepts/missions.md#failsafes) when its position is lost.

## Which source goes first

```rust
use brant_flight::{PositionSource, SourceRanking};

const MOTION_CAPTURE: PositionSource = PositionSource::Outside(SourceId(1));

commander.rank_sources(SourceRanking::new(&[MOTION_CAPTURE, PositionSource::Gnss])?);
```

`SourceRanking::new` puts the sources that it doesn't name last. `SourceRanking::only` leaves them out, so that nobody can
add one. Without a ranking, GNSS is first and the others follow by their number.

**The order is yours, and not a matter of who claims to be most accurate.** A receiver that is being deceived also says
that it is good. The stated uncertainty only decides whether a source is good enough to lead: 10 m or better.

- **Only one source leads.** An estimator that uses two can't tell which of them is wrong. A source that drifted by 0.3 m/s
  pulled a simulated x500 32 m away in two minutes, although its GNSS was good.
- **If it stops for 3 s, the next one leads.**
- **A source that contradicts a better one is doubted.** It can't take over until it fits the navigation again.
- **A new source has to fit once** before it can lead. So a wrong map doesn't pull the vehicle away.
- **A better source that comes back corrects the navigation,** also if a worse one has led it astray in the meantime.
  For GNSS, that is up to the estimator: an `Ins` finds back to it after a few fixes that don't fit.
- **A leader that jumps is rejected,** and after 5 s the next one leads.

An x500 flies along a line, and from 20 s on GNSS moves away to the side by 0.5 m/s. The other source is good to 2 m:

![The distance from the line over the time. With GNSS first it grows to 47 m, and with the other source first it stays below 3 m](../figures/ranking.svg)

```bash
cargo run --release -p brant-examples --example ranking
```

```text
The other source first:
   1.0 s: GNSS: in reserve
  32.0 s: GNSS: it doesn't fit the rest of the navigation
  34.0 s: GNSS: in reserve
  35.0 s: GNSS: it doesn't fit the rest of the navigation
GNSS first:
   1.0 s: GNSS: in use
the other source first: at most 2.5 m from the line
GNSS first: at most 46.8 m from the line
```

The ranking can be changed in flight. If something finds out that the receiver is being deceived, it can take GNSS out.

## Arming without GNSS

A disarmed vehicle finds out where it stands from the best source that it has heard for 5 s, so it needs no GNSS. Three things
are different then:

- **The source has to know the height too.** The vehicle starts from its position in all three directions.
- **It has to say where it is on the Earth.** A place in a hall has to be turned into latitude, longitude and height once.
- **The vehicle still needs a heading.** That comes from its magnetometer, unless you
  [name another source](#without-a-magnetometer).

While something is missing, `Disarmed::ready` says so, for instance "nothing from position source 1 in the last 5 s". `Disarmed::starts_from` is the source that it would start
from now. **Look at it before you arm:** if the best source is silent, that is the next one.

In this example, an x500 has no receiver. A source that is good to 1 m along each axis tells it where it is, twice a second:

```bash
cargo run --release -p brant-examples --example without_gnss
```

```rust
--8<-- "crates/brant-examples/examples/without_gnss.rs:ranking"
```

```text
  0.0 s: finds out where it stands
 12.0 s: ready, so it is armed
 12.0 s: source 1 leads
 68.8 s: landed
0.4 m from where it started
```

![The way of the vehicle from above. It flies round a square of 40 m and stays within 2 m of it](../figures/without_gnss.svg)

### Without a magnetometer

Indoors, steel and currents make a magnetometer useless. Motion capture knows which way the vehicle points, so let it say
that:

```rust
use strapdown::{AlignmentConfig, HeadingOrigin, SourceId};

let alignment = AlignmentConfig {
    heading_from: HeadingOrigin::Other(SourceId(1)),
    ..AlignmentConfig::new(&ins.noise, biases)
};
```

The vehicle then starts from the headings of source 1, and nothing asks the magnetometer. It isn't ready to be armed, and says
why, if they stop, if one is far from the others, if they show that the vehicle turns, or if they are good to only 30° or worse:

```text
no heading: nothing from heading source 1 in the last 5 s
```

If you know the heading yourself, state it with `HeadingOrigin::Stated`. Nothing checks that one.

**In flight, the headings aren't used.** The gyroscopes hold the heading that the vehicle started with, and the positions
correct it when it speeds up or slows down.

An x500 flew 20 times through a simulated hall, 8 m there and back at a height of 3 m, with neither GNSS nor a magnetometer.
Motion capture was good to 2 mm and 0.2°, and the vehicle believed it to 1 cm. It strayed at most 11 cm to the side, and landed
at most 2 cm from the start.

## What to send

- **When it was measured,** on the clock of the vehicle. Not when it was sent.
- **How uncertain it is,** with the errors that stay the same from one message to the next. The estimator takes all errors
  for noise. No position is believed to be better than 0.5 m and no velocity than 0.1 m/s, unless you lower
  `outside` in the `CommanderConfig` or the `AutopilotConfig`, as for [motion capture](../learn/flight/wheels.md). If a source claims much less than its errors are, most of
  its messages are rejected, and the position can be lost as if there were none.
- **Only news.** Ten messages from one picture count as ten measurements.
- **A number for each source,** at most six kinds of message in all.

!!! warning "The leader can lead the vehicle astray"
    These checks find what is implausible. They don't prove that a source is right. If the leader slowly goes wrong, the
    vehicle goes along with it: in simulation, an x500 followed one that drifted by 0.3 m/s for 30 m. And when the leader
    stops, a source that was doubted fits again once the navigation has become uncertain enough.

## How far this was tested

In simulation only, with an x500 that loses GNSS 100 m from its start, hovers there for some three minutes, flies back and
lands. All 20 flights with each source finished:

| Source | Distance from the start at the landing |
|---|---|
| Positions, 1.5 m, twice a second | 1.4 m on average, 2.8 m at most |
| The same, 900 ms late | 1.7 m on average, 3.6 m at most |
| Velocities, 0.2 m/s, ten times a second | 1.5 m on average, 2.9 m at most |
| None | the navigation is lost after 42 s or more, and it comes down |

With GNSS first, 13 sources were tried: a good one, and others that jump, drift, stop, come late, send NaN or state a wrong
time or uncertainty. Each flew one short mission, and that was the same to the last bit as without a source.

Then whole missions from the arming to the landing, 60 m there and back, with positions good to 1.5 m twice a second and
nothing from GNSS, or GNSS that is 1 km off from the start on. All 20 flights finished, and landed 1.5 m from the start on
average and 3.8 m at most.

Then the ranking, with 20 flights for each row. GNSS that is led astray moves by 0.5 m/s and goes on saying that it is good:

| Order | What happens | Distance from its place |
|---|---|---|
| The source, GNSS | GNSS is led astray for 100 s | 3.0 m on average, 4.2 m at most |
| GNSS, the source | The same | 46 m on average, 48 m at most |
| The source, GNSS | The source is away for 60 s, while GNSS leads the vehicle 26 m astray | 1.4 m on average, 2.6 m at most, 30 s after it is back |
| GNSS, then only the source | GNSS leads the vehicle 26 m astray, and then the ranking is changed | 1.2 m on average, 2.2 m at most, 30 s later |
| The source, GNSS | The source is 100 m off from the start | 2.1 m on average, 2.2 m at most |
| The source, GNSS | The source jumps by 100 m while it leads | 3.8 m on average, 8.0 m at most |

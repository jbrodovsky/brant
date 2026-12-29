# Sources of positions

Supply positions, velocities or headings to the autopilot from a source other than GNSS, such as [motion capture](drivers.md#motion-capture) or [tags on the walls](tags.md), rank your sources, and arm without GNSS or a magnetometer.

**Brant doesn't presume any of them.** GNSS comes from its driver. Any other program that finds a position or a velocity in its own way can tell the autopilot, and Brant doesn't have to know how it works. See [Position sources and ranking](../../concepts/position-sources.md) for how Brant checks messages and decides which source leads.

## Before you start

You need a source checkout of Brant with Rust installed to run the Cargo examples below, or a vehicle using `brant-flight`. Know the measurement timestamp on the vehicle's clock and the uncertainty of your source. Read [Position sources and ranking](../../concepts/position-sources.md) to understand how ranking and message checks work.

## Steps

### Example

An x500 flies along a line. After 20 s, GNSS falls silent. A second source sends a position twice a second, good to 2 m,
which takes 200 ms to arrive:

![The distance from the line over the time. Without another source it grows to 66 m in 40 s, and with one it stays below 3 m](../../figures/outside.svg)

A message is one more event of the next step:

```rust
--8<-- "crates/brant-examples/examples/outside.rs:message"
```

```rust
--8<-- "crates/brant-examples/examples/outside.rs:step"
```

Run the example from the Brant workspace:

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
`VehicleEnd::receive` makes the event of it. Such a fix has a `Position` on the Earth or a `LocalPosition` in the
[vehicle's own frame](#start-without-a-place-on-the-earth), and one for the other frame is refused. A program that speaks MAVLink can
[send `ODOMETRY`](../cli/qgroundcontrol.md#positions-from-another-program).

### Set the source ranking

Tell the commander which source you trust most, which comes next and so on:

```rust
use brant_flight::{PositionSource, SourceRanking};

const MOTION_CAPTURE: PositionSource = PositionSource::Outside(SourceId(1));

commander.rank_sources(SourceRanking::new(&[MOTION_CAPTURE, PositionSource::Gnss])?);
```

`SourceRanking::new` puts the sources that it doesn't name last. `SourceRanking::only` leaves them out, so that nobody can
add one. Without a ranking, GNSS is first and the others follow by their number. The ranking can be changed in flight—for
example, to take GNSS out if something detects that the receiver is being deceived.

See [Position sources and ranking](../../concepts/position-sources.md#which-source-goes-first) for the selection rules and why order is yours rather than stated accuracy.

### Arming without GNSS

A disarmed vehicle finds out where it stands from the best source that it has heard for 5 s, so it needs no GNSS. Three things
are different then:

- **The source has to know the height too.** The vehicle starts from its position in all three directions.
- **It has to say where it is in the frame of the vehicle.** For one that navigates on the Earth, a place in a hall has to be turned
  into latitude, longitude and height once. One [in a local frame](#start-without-a-place-on-the-earth) takes it as it is.
- **The vehicle still needs a heading.** That comes from its magnetometer, unless you
  [name another source](#without-a-magnetometer).

While something is missing, `Disarmed::ready` says so, for instance "nothing from position source 1 in the last 5 s". `Disarmed::starts_from` is the source that it would start
from now, or `None` at a [pose that you assign](#start-without-a-place-on-the-earth). **Look at it before you arm:** if the best source is silent, that is the next one.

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

![The way of the vehicle from above. It flies round a square of 40 m and stays within 2 m of it](../../figures/without_gnss.svg)

#### Without a magnetometer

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

### Start without a place on the Earth

There are two ways to start, and the frame of your navigation decides which one you need:

| | `Alignment` of strapdown | `LocalAlignment` of Brant |
|---|---|---|
| Positions are | on the Earth | metres north, east and down of a point that you choose |
| Position from | GNSS, or a source that knows its place on the Earth | a pose that you assign, or a source such as motion capture or tags |
| Heading from | magnetometer, source, or stated | that pose, or a source |
| Ready | after about 12 s at rest | at once on a plane, and after about 12 s at rest with an IMU |

A robot on a floor starts where you say, without an IMU:

```rust
use brant_flight::{LocalAlignment, LocalAlignmentConfig, LocalPose};

let at_the_origin = LocalAlignment::new(LocalAlignmentConfig::planar(LocalPose::default()))?;
```

A multirotor needs its IMU, which shows how it leans and the bias of its gyroscope. Here, motion capture says the rest:

```rust
let config = LocalAlignmentConfig {
    position_from: Some(SourceId(1)),
    heading_from: Some(SourceId(1)),
    ..LocalAlignmentConfig::spatial(LocalPose::default(), &noise, biases)
};
let in_a_hall = LocalAlignment::new(config)?;
```

**Nothing checks a pose that you assign.** If the vehicle can be carried between two starts, take the pose from a source.
**With `position_from` alone, the heading is still the one that you assign,** and north by default. `LocalAlignment` never asks for
GNSS, whatever the ranking says.

**Let the vehicle stand still.** A turn of 0.1° per second looks like a bias of the gyroscope. Without a source of headings, nothing
finds it, and with one it takes a while.

A `Commander` takes either and says what is still missing. Its `frame` has to be the same: `NavigationFrame::Local` for a
`LocalAlignment`. If the fences, the start or the estimator are for the other frame, the vehicle can't be armed, and the commander
says which of them is wrong.

**The start has to be within 100 km of the origin of a local frame.** Further away, it is taken for a place on the Earth, and refused. So
subtract an origin from the coordinates of a national grid or of UTM first.

**A robot at an assigned pose can drive by its wheels alone,** for as long as its position is certain enough. Set the `lost_limits`,
which decide when it stops: the defaults are for aircraft, and let the position get uncertain by 50 m. Its `Disarmed::starts_from`
is `None`. The next mission starts where the last one ended. An aircraft needs a source all the same: without one, it isn't trusted for
longer than the `silence` of its `health_limits`.

**Watch `Status::outside` if there is a source, too.** If the robot stood somewhere else than you said, all that the source says is rejected.
Then the position is doubted after the `silence`, but that doesn't stop the robot. If the source comes and goes, so does the doubt.

### What to send

- **When it was measured,** on the clock of the vehicle. Not when it was sent.
- **How uncertain it is,** with the errors that stay the same from one message to the next. The estimator takes all errors
  for noise. No position is believed to be better than 0.5 m and no velocity than 0.1 m/s, unless you lower
  `outside` in the `CommanderConfig` or the `AutopilotConfig`, as for [motion capture](../../learn/flight/wheels.md). If a source claims much less than its errors are, most of
  its messages are rejected, and the position can be lost as if there were none.
- **Only news.** Ten messages from one picture count as ten measurements.
- **A number for each source,** at most six kinds of message in all.

## Check the result

- Inspect `Status::outside` to confirm whether each source is in use, in reserve, silent, too late, refused or rejected, and check `Status::position_source` and `Status::gnss` to confirm which source leads.
- Before arming without GNSS, check `Disarmed::ready` and `Disarmed::starts_from`.
- In `outside`, source 1 moves from `in reserve` to `in use` at 22.2 s and keeps the vehicle within 2.3 m of the line (compared to 66.4 m without it). In `without_gnss`, source 1 leads from arming and the vehicle lands 0.4 m from its start.

## Limits

All testing is in simulation only, with an x500 that loses GNSS 100 m from its start, hovers there for some three minutes, flies back and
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

Checks find what is implausible, not prove that a source is right: a leader that drifts slowly can still pull the vehicle away. See [Position sources and ranking](../../concepts/position-sources.md#limits) for the ranking test results and failure modes.

## Next

- [Position sources and ranking](../../concepts/position-sources.md): how messages are checked and how Brant decides which source leads.
- [Drivers](drivers.md#motion-capture): connect OptiTrack motion capture.
- [A camera and AprilTags](tags.md): locate a vehicle indoors with AprilTags.

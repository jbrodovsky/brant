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
[vehicle's own frame](#start-without-a-place-on-the-earth), and one for the other frame is refused. If a `LocalPosition` has no height, as from
a flat lidar, let its deviation along down be infinite. A program that speaks MAVLink can
[send `ODOMETRY`](../cli/qgroundcontrol.md#positions-from-another-program). For one that counts from where it was started, see
[Connect visual odometry](visual-odometry.md) or [Connect 3D lidar odometry](lidar-odometry.md).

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

- **On the Earth, the source has to know the height too.** The vehicle starts from its position in all three directions. In a room, a
  [range finder or a barometer](#fly-in-a-room) can show the height instead.
- **It has to say where it is in the frame of the vehicle.** For one that navigates on the Earth, a place in a hall has to be turned
  into latitude, longitude and height once. One [in a local frame](#start-without-a-place-on-the-earth) takes it as it is.
- **The vehicle still needs a heading.** That comes from its magnetometer, unless you
  [name another source](#without-a-magnetometer).

**It can also go without any source.** Tell the alignment where the vehicle is, with `PositionOrigin::Stated`, and its heading with
`HeadingOrigin::Stated`. Then only the uncertainty of its navigation keeps it on the ground, or brings it down. In a local frame, an
aircraft also needs `Commander::go_without_sources(true)`, or it waits for a source.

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

**In flight, an `Ins` doesn't use the headings.** The gyroscopes hold the heading that the vehicle started with, and the positions
correct it when it speeds up or slows down. A `LocalNavigator` [in a room](#fly-in-a-room) uses them all the time.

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
which decide when it stops: the defaults are for aircraft, and let the position get uncertain by 50 m. It
goes on for the time `lasting` after that, which is 5 s unless you say less. Its `Disarmed::starts_from`
is `None`. The next mission starts where the last one ended. An aircraft needs a source all the same: without one, it isn't trusted for
longer than the `silence` of its `health_limits`.

**Watch `Status::outside` if there is a source, too.** If the robot stood somewhere else than you said, all that the source says is rejected.
Then the position is doubted after the `silence`, but that doesn't stop the robot. If the source comes and goes, so does the doubt.

### Fly in a room

This is for code of your own. `brant fly` does it [from a config file](../cli/navigation-frame.md).

A multirotor navigates in a room with strapdown's `LocalNavigator`. It goes by the IMU, by something that sees where the vehicle is, and by
something that shows the height:

| What sees it | Position | Heading | Height |
|---|---|---|---|
| [Motion capture](drivers.md#motion-capture) | yes | yes | yes |
| [Tags on the walls](tags.md) | yes | yes | yes |
| A flat lidar and [a map](../../learn/rooms/localize.md) | yes | yes | no: add a range finder and a barometer |

A `Commander` takes it with limits that suit a room. Those for aircraft would let it fly on until its position is uncertain by 50 m:

```rust
--8<-- "crates/brant-examples/examples/indoors.rs:commander"
```

It starts where a source sees it, or at a pose that you assign, and the navigation begins there:

```rust
--8<-- "crates/brant-examples/examples/indoors.rs:alignment"
```

**Heights count up from the origin, so a height is minus the down coordinate.** Put the origin on the floor, and the range finder shows the
height as it is. If the origin is where the middle of the standing vehicle is, tell the `LocalConfig` that its `floor` is lower.

**A barometer has no floor.** Its first reading after the arming counts as the height of the start, and the later ones show only changes.
The weather changes the pressure as well, often by as much as 20 cm of height in a minute. With a barometer alone, a simulated x500 lost its
height after two and a half minutes.

!!! danger "Never fly by a range finder alone where the floor isn't level"

    A range finder measures to whatever is below. Over a table, the navigation first rejects its readings, and then takes the table for the
    floor. The vehicle climbs by itself, and often no failsafe notices. Commanded to 1.5 m, a simulated x500 was up to 1.4 m too high over
    a table 12 m long and 0.7 m high, and up to 2.3 m behind it.

    **That is no upper limit, and the failsafe may not save it.** The descent goes by the same navigation. In 4 of 32 simulated flights over tables, the
    vehicle didn't notice that it had landed or never came down. Three of them took off again, and were some 100 m up when the
    simulation was stopped.

    - Always have a barometer beside the range finder: the x500 was at most 15 cm off over the same table, and some 35 cm with one that is
      0.3 m high. All of 32 flights over tables landed.
    - Where there is furniture or are stairs, set `floor` of the `LocalConfig` to `None`. The range finder then only finds the ground for the
      landing. The height needs another source, best motion capture or tags: the x500 was 1 cm off with those.

#### By a lidar

A `Localizer` lays the scans on the map. It has to know how the vehicle moved during a scan and since the last one. There are no wheels to
tell it, so that comes from the gyroscope and from the speed of the navigation:

```rust
--8<-- "crates/brant-examples/examples/indoors.rs:motion"
```

**Take the turns from the gyroscope and not from the attitude of the navigation.** That one follows the headings of the lidar itself, which
would count twice. `Estimator::rate` is `None` for a navigation with an IMU.

A `Localizer` is only sure after it has moved a little. On the ground it can't, so the first positions are those that fit to where you
said that it stands:

```rust
--8<-- "crates/brant-examples/examples/indoors.rs:located"
```

These become a position without a height, and a heading:

```rust
--8<-- "crates/brant-examples/examples/indoors.rs:samples"
```

#### By tags

The same vehicle finds itself by [tags](tags.md) with this instead, and needs nobody to tell it its start:

```rust
--8<-- "crates/brant-examples/examples/indoors.rs:locator"
```

#### Run it

A simulated x500 flies round a square of 4 m in a room of 10 m by 8 m, 1.5 m high, once by each:

```bash
cargo run --release -p brant-examples --example indoors
```

```text
how far off, in centimetres:   mean  worst  landing
  by a lidar and a map          2.9    8.1      3.1
  by tags                       2.1   11.9      2.3
without the lidar from 25 s on:
  after 3.1 s: the navigation is lost: the position is too uncertain, so it comes down
  after 6.4 s: it stands on the floor
```

![How far off the position was over the time, by a lidar and by tags. Both stay below 12 cm, and are worst at the corners.](../../figures/indoors.svg)

[Missions and failsafes](../../concepts/missions.md#in-a-room-or-a-harbour) says what happens when a sensor stops, and how much room that takes.

### Sail without GNSS

`brant sail` does this [from a config file](../cli/navigation-frame.md), too.

A boat in a basin or a harbour navigates on a plane, with a `PlanarNavigator` and `otter::planar_config`. It starts at the origin or at a
pose that you assign, without waiting, and it needs no height. Give it the manoeuvres of `otter::harbour_manoeuvres` and the limits of
`otter::harbour_lost`. The rest is as [on open water](../../learn/flight/boats.md).

**Something has to show its position:** cameras or tags on the shore, for example. A log that measures its speed through the water, and a
gyroscope, carry it on for a while. In a current, that log shows the wrong speed over the ground.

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

**In a room, only simulated vehicles have flown.** The simulated lidar leans with the vehicle: a wall then seems further away than it is, and a
beam may end on the floor. The walls reach up to any height, so nothing was tried with low walls or stairs, and [a table](#fly-in-a-room) only
below a range finder. In
the flight above, the vehicle leaned by up to 20° at the corners, and single positions of the lidar were up to 22 cm off then, although the `Localizer`
said 2 cm. Fly gently, or a lidar isn't good for more than that. Several IMUs aren't supported there, and nothing maps a room in
three dimensions.

Checks find what is implausible, not prove that a source is right: a leader that drifts slowly can still pull the vehicle away. See [Position sources and ranking](../../concepts/position-sources.md#limits) for the ranking test results and failure modes.

## Next

- [Position sources and ranking](../../concepts/position-sources.md): how messages are checked and how Brant decides which source leads.
- [Connect visual odometry](visual-odometry.md): send the poses of a program of your own.
- [Connect 3D lidar odometry](lidar-odometry.md): the same for a lidar that turns.
- [Drivers](drivers.md#motion-capture): connect OptiTrack motion capture.
- [A camera and AprilTags](tags.md): locate a vehicle indoors with AprilTags.
- [Missions and failsafes](../../concepts/missions.md#in-a-room-or-a-harbour): what a vehicle does indoors when it sees nothing any more.

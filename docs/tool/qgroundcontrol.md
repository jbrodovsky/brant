# QGroundControl

A simulated Brant shows up in [QGroundControl](https://qgroundcontrol.com), as a vehicle that speaks MAVLink does. You
can watch it, plan its mission, arm it and bring it back.

![QGroundControl shows the x500 on its way round a square of 120 m](../figures/qgroundcontrol.png)

## Fly a mission

**1. Start both programs** on the same computer, in any order:

```bash
cargo run --release -p brant-cli -- fly examples/qgroundcontrol.toml
```

The vehicle appears on the map after a few seconds. It says "Not Ready", because it has no mission.

**2. Plan.** Open *Plan* and click on the vehicle to set the home position. Add a take-off, some waypoints and a return.
Then click *Upload*. Back in the flight view, the vehicle says "Ready".

**3. Arm.** Click on "Ready" and hold the *Arm* button. **The vehicle takes off as soon as it is armed**, and flies the
mission. It lands at the end of the return and disarms itself. The program stops 5 s later, and leaves a
[plot and a log](fly.md#what-comes-out) like any other flight.

The example is a multirotor. For the fixed-wing, copy `[mavlink]` into `examples/demo/fixed-wing.toml` in place of its
`[mission]`. It is launched 1 s after it is armed.

## Buttons for Brant

QGroundControl has its *Return*, *Pause* and *Start Mission* buttons only for the autopilots that it knows, which are PX4
and ArduPilot. For others they are grey, or say "Guided mode not supported by Vehicle". It lets you add your own:

1. Copy `examples/qgroundcontrol-actions.json` to `Documents/QGroundControl/MavlinkActions`.
2. Choose it in the settings of the *Fly View*, under *MAVLink Actions*, and restart QGroundControl.

*Actions* on the left then has *Hold*, *Continue*, *Return* and *Land*. A return goes [back along the
mission](../flight/missions.md), at 80 m or higher, and not straight home. QGroundControl calls that mode "Safe Recovery".

## What it can't do

**What Brant doesn't support, it refuses with a reason**, which QGroundControl shows. Nothing is ignored in silence.

- **Heights** in a mission have to be relative to the start. That is QGroundControl's default.
  A loiter where the vehicle is already can't be at another height, because Brant doesn't climb or descend on the spot.
- **Items** can be take-offs, waypoints, loiters with a time, returns and landings, 32 at most. Speeds, cameras, surveys that
  need them and QGroundControl's landing pattern for a fixed-wing are refused.
- **Fences and rally points** can't be sent.
- **Manual control, and "go to this place"** don't exist.
- **There are no parameters to set.** The settings are in the config.
- **Which source of positions leads can't be changed**, on purpose. Whoever has the link could turn off GNSS with that.

**MAVLink has no passwords.** Whoever can send to the `listen` address can command the vehicle. The example listens only to
its own computer.

## Positions from another program

A camera with visual odometry or a motion capture system can send `ODOMETRY` to the `listen` address. It counts in metres from
an origin, and the config has to say where on the Earth that is:

```toml
[mavlink.odometry]
latitude_deg = 47.397742
longitude_deg = 8.545594
height_m = 488.0            # above the ellipsoid
```

- **The frame is `LOCAL_NED`,** and that of the velocity `BODY_FRD` or `LOCAL_NED`.
- **The message has to say how uncertain it is,** in its covariances. The vehicle uses exactly that, and never takes a
  position to be better than its source says. Without it, the measurement is refused.
- **The heading goes along,** if the covariance says how uncertain it is. A vehicle that
  [has no magnetometer](../extending/outside.md#without-a-magnetometer) can start from it.
- **Its time is that of the vehicle's clock.** `TIMESYNC` tells how far the two clocks are apart.
- **The sender's component id is the number of the source** in the [ranking](../extending/outside.md#which-source-goes-first).

In a test, the x500 loses GNSS for good after 60 s. A source that is good to 0.1 m sends `ODOMETRY` ten times a second:

![Seen from above. The estimated track and the true one lie on each other all the way](../figures/odometry.svg)

Without the source, the same vehicle believes that it is far to the north-east. It notices that its navigation is lost
and comes down where it is:

![The same mission without the source: the estimated track leaves the true one, by 331 m at the end](../figures/without_odometry.svg)

## Another vehicle, or another line

`brant fly` is only one user of [`brant-mavlink`](https://github.com/jbrodovsky/brant/tree/main/crates/brant-mavlink). The
crate has no sockets and no clock: bytes go in, and bytes come out. It knows of the vehicle only what comes over the
[line to the microcontroller](../extending/firmware.md), so it works the same with a real one.

# Drivers

Connect a sensor or robot base to Brant, or write a new driver. `brant-drivers` turns the bytes of a device into
measurements, and `brant::devices` has the simulated devices.

!!! warning "No driver has read a real device yet"
    They are tested on simulated devices that send the same bytes, and on the examples in the manuals.

| Device | What it gives | Serial line |
|---|---|---|
| LD19 and LD06, 2D lidars | points with their own times, and whole turns | 230400 baud, one way |
| RPLIDAR C1 and S1, 2D lidars | the same | 460800 baud for a C1, 256000 for an S1. The driver starts the lidar |
| u-blox M9, M10 and F9, GNSS receivers | position and velocity with their uncertainty, for `strapdown` | as the receiver is set, or USB. The driver sends settings |
| ICM-42688-P, IMU chip | angles and velocities with their times, for `strapdown` | none: an SPI bus of up to 24 MHz |
| OptiTrack, motion capture | position and heading in a hall, for `strapdown` | none: the network |
| iRobot Create 2, and Roomba 500 and 600, robot bases | the counts of the wheels, bumpers and wheel drops. It takes speeds | 115200 baud |
| USB cameras, on Linux | the newest picture in shades of grey, with the time when it was taken | none: USB |

## Before you start

You need a source checkout of Brant with Rust installed to run the Cargo examples below, or a project depending on
`brant-drivers` with the feature for your device (`serial`, `u-blox`, `opti-track`, or `camera`). Read
[When a part fails](../../concepts/failures.md) for how Brant continues when a sensor stops or sends bad data.

## Steps

### A map from the bytes of a lidar

A simulated robot drives through a building. Its lidar sends the packets of an LD19 over a bad line: one byte in 10,000 has a wrong
bit, as many are lost, and each packet is held back for up to 16 ms.

```bash
cargo run --release -p brant-examples --example lidar_driver
```

```text
569 s, 5693 turns of the lidar
the driver read 5691 turns, and 1905 packets were broken
How far off the map's pose of the robot was, in centimetres:
                           worst     end
       without the bytes     7.4     3.2
          from the bytes     7.1     2.8
```

![How far off the robot's pose was over the time, with the scans themselves and with the bytes. Both stay below 8 cm.](../../figures/lidar_driver.svg)

That the bytes did a little better is luck. Over seven such drives, the worst error was 7 to 14 cm without them and 4 to 14 cm with them.

The driver takes byte after byte, and the time when each came. `Turns` puts the points together:

```rust
--8<-- "crates/brant-examples/examples/lidar_driver.rs:read"
```

Mapping takes such a turn as a `LaserScan`, together with the limits of the lidar:

```rust
--8<-- "crates/brant-examples/examples/lidar_driver.rs:scan"
```

On a real robot, the bytes come from a `SerialLine`.
[The README](https://github.com/jbrodovsky/brant/blob/main/crates/brant-drivers/README.md) shows that. Where the lidar sits on the
robot, and which way its front points, is for you to say in the settings of the map.

#### An RPLIDAR

A C1 or S1 of Slamtec stands still until it is told to measure. The driver's `set_up` does that, and starts it again after it lost its
power. From there on, its points go into `Turns` like those of the LD19.

**It doesn't say when it measured.** So the driver finds the pace from the times when the packets come. In a test with packets that are
up to 6 ms late, the points are at most 1 ms off after the first second. Before that they can be off by more than the line is late.

**The older A1, A2 and A3 aren't read.** They send other formats. An S2 or S3 has more points in a turn than `Turns` keeps.

### A GNSS receiver

The driver for u-blox is on top of the open crate [`ublox`](https://docs.rs/ublox), which knows the format of the messages. It is
behind the feature `u-blox`.
[The README](https://github.com/jbrodovsky/brant/blob/main/crates/brant-drivers/README.md) has a program that reads one.

**It is set up again if it lost its power.** The settings go only into the memory that it loses then, so nothing in the receiver is
changed for good.

**No fix isn't no receiver.** A `Report` without a fix says that the receiver works and sees too few satellites.

**With few satellites, it may know its place and not its height.** The fix then says so with `has_height`. The vehicle flies on with
such fixes, and its barometer holds the height, but it can't start from them.

**`latency` is yours to find out:** how long the receiver calculates. Nothing in the bytes shows it.

!!! warning "Say what the estimator does with late fixes"
    A real fix comes some 50 to 200 ms after its moment, and a plain `Ins` doesn't use it. On a computer, make it with
    [`with_rollback`](https://github.com/jbrodovsky/strapdown-rs/blob/main/crates/strapdown/src/ins.rs), and on a microcontroller
    with `with_delayed_horizon`. [Handle late GNSS fixes](../cli/late-gnss.md) shows what that does in a simulated flight. The starter project
    does this already, and so does `brant fly`.

### An IMU chip

The driver for the ICM-42688-P works on any SPI bus with the traits of [`embedded-hal`](https://docs.rs/embedded-hal), on a
microcontroller or on Linux. You say how the chip sits in the vehicle:

```rust
--8<-- "crates/brant-examples/examples/imu_driver.rs:set_up"
```

**No sample is lost if the autopilot is late.** The chip keeps the last 128, and the driver reads all of them at once. If it was
later than that, the driver reports a gap.

**The driver measures the clock of the chip.** The datasheet allows it to be wrong by 1 %, and by more over the temperature. An angle
is the turn rate times the time, so it would be wrong by as much. Here a chip turns for a minute, and its clock is 1 % too fast. It has
no noise and no bias, so that only the clock shows:

```bash
cargo run --release -p brant-examples --example imu_driver
```

```text
How far off the angle was after a minute, in degrees:
  with 1 ms for each sample   56.2
            from the driver    0.0
```

![How far off the angle was over the time. With 1 ms for each sample it grows by nearly a degree each second. From the driver it stays at zero.](../../figures/imu_driver.svg)

**Nothing on this bus has a checksum.** A flipped bit in a number isn't noticed, so keep its wires short.

### A robot base

The iRobot Create 2 is a robot vacuum without the vacuum, made for teaching. You ask the driver for a speed ahead and a turn rate. The
base sends the counts of its wheels, which `strapdown`'s `WheelEncoders` turns into motion:

```rust
--8<-- "crates/brant-examples/examples/robot_base.rs:tick"
```

**The size of the wheels has to be right.** The heading comes from the difference of the two wheels, and an error in it turns
everything that follows. So `TestDrive` finds the size from a drive with a tape measure: straight ahead, and some turns on the spot.
Here a simulated base has worn wheels that are 1 % smaller than new ones and 3 mm further apart than stated. After its test drive it maps an office
and goes to each of the six rooms. All that the program knows comes from the bytes of the base and of an LD19:

```bash
cargo run --release -p brant-examples --example robot_base
```

```text
test drive: 1.49 m and 4.9 turns
mapped the office in 189 s
How far off the robot was then, in centimetres:
     by new wheels, as in the manual     323
       by wheels from the test drive     178
                  with the lidar too       4
 189 s: arrived, 1 cm from the goal, touched nothing
 219 s: arrived, 4 cm from the goal, touched nothing
 248 s: arrived, 5 cm from the goal, touched nothing
 268 s: arrived, 4 cm from the goal, touched nothing
 291 s: arrived, 4 cm from the goal, touched nothing
 322 s: arrived, 4 cm from the goal, touched nothing
at 0.3 m/s the program fell silent: the base stopped after 18 cm
```

![The way of the robot through the office, and the same way by the counts of its wheels alone. After the test drive, these stay nearer to the true way.](../../figures/robot_base.svg)

The wheels alone aren't enough for a long drive either way. With the lidar, they needn't be.

**It stops when the program falls silent.** If nobody asks for a speed in half a second, the driver stops the base. It also does after the cable was
pulled, as soon as it is back.

!!! danger "If the computer dies, the base drives on"
    The Create 2 doesn't notice that nobody talks to it any more. Then only its own sensors stop it, at a cliff or when somebody lifts it. A
    bumper doesn't. So keep it slow, and stay near it.

**After it stopped itself, it waits for you.** `has_stopped_itself` says so, and `resume` lets it drive again.

**Its encoders don't see which way a wheel turns.** They count the way that was asked for. When a wheel changes its way, it rolls on for a
moment, and the driver counts that by how fast the wheel gets slower. It is up to some 3 mm off each time. Without that, the end of this drive
would be 4.8 m off by the wheels alone.

### Motion capture

Cameras on the walls of a hall see where a vehicle is, to a millimetre. OptiTrack's program Motive sends that over the network in its
protocol NatNet. The driver is on top of the open crate [`natnet`](https://docs.rs/natnet), and behind the feature `opti-track`. It needs
a computer: it allocates.

```rust
--8<-- "crates/brant-examples/examples/motion_capture.rs:config"
```

[The README](https://github.com/jbrodovsky/brant/blob/main/crates/brant-drivers/README.md) has a program that connects to Motive. Each
frame becomes a position and a heading:

```rust
--8<-- "crates/brant-examples/examples/motion_capture.rs:events"
```

[Sources of positions](outside.md#without-a-magnetometer) says how an autopilot starts from them, and flies with neither GNSS nor a
magnetometer.

#### Check the axes before the first flight

Motive doesn't know where north is, nor which end of your vehicle is the front.

1. **Make the rigid body while the vehicle stands level and points along Motive's x-axis.** Motive takes that pose for "not turned".
2. **Copy its *Streaming ID*** into `rigid_body`.
3. **Say how the axes lie,** with `Hall::new`: where the origin is on the Earth, where the x-axis points, and which axis is up. That is *Up
   Axis* in Motive's streaming settings, and the y-axis unless somebody changed it. In a hall without a magnetometer, you can call any
   direction north. If the vehicle [navigates in a local frame](../../concepts/frames-and-units.md), use `Hall::local`, without a place on
   the Earth.
4. **Carry the vehicle through the hall, with its motors off,** and print what the driver says:

    ```rust
    --8<-- "crates/brant-examples/examples/motion_capture.rs:check"
    ```

    ```text
    carried by hand:      north  east    up  heading
    on the floor           0.00  0.00  0.00      0°
    2 m to the north       2.00  0.00  0.00      0°
    2 m to the east        2.00  2.00  0.00      0°
    1 m up                 2.00  2.00  1.00      0°
    nose to the east       2.00  2.00  1.00     90°
    ```

!!! danger "Don't fly if one of these is wrong"
    With a wrong sign, the autopilot flies away from its place instead of back to it, and ever faster.

#### How late it is

A frame says when the cameras were exposed and when it was sent, so the driver knows how old it is. Of the network it sees only what
changes from frame to frame. Here an x500 flies round a square of 6 m. Motive takes 8 ms, and a wireless network up to
12 ms more. For one second, the cameras don't see it:

```bash
cargo run --release -p brant-examples --example motion_capture
```

```text
how far off its position was, in centimetres:   mean  worst
  with the time when the cameras saw it          0.2    1.7
  with the time when the frame came              2.6    8.8
it landed 2 cm from the start
```

![How far off the position was over the time. With the time when the frame came it is off by centimetres whenever the vehicle moves. With the time of the cameras it stays below half of one, and reaches 1.7 while they don't see the vehicle.](../../figures/motion_capture.svg)

**A vehicle that isn't seen gives no position.** The frame then says `NotSeen`, and the vehicle goes on with its IMU. `NotSent` means that
Motive streams no rigid body with this number.

**Motive may be newer than the driver.** It reads NatNet 3.0 to 4.1. A newer Motive is asked for 4.1, which it only gives if its
*Transmission Type* is *Unicast*. `too_new` says so if it didn't work.

**Vicon isn't read yet.** Nobody has asked for it.

### A USB camera

For pictures of [tags](tags.md) or for a recording, on Linux. First try the camera. This is what the simulated one of the Linux kernel, `vivid`,
gives:

```bash
cargo run --release -p brant-examples --example camera -- /dev/video0
```

```text
640 times 480 pixels
100 pictures, on average 33.0 ms apart, and between 11.0 and 42.7 ms
after a pause of 500 ms, a picture that is 52.7 ms old
after a pause of 500 ms, a picture that is 54.7 ms old
after a pause of 500 ms, a picture that is 58.0 ms old
after a pause of 500 ms, a picture that is 60.8 ms old
after a pause of 500 ms, a picture that is 63.8 ms old
tags in the last picture: []
saved it as camera.png
```

A number at the end fixes the exposure, in milliseconds: `/dev/video0 2`. The simulated camera refuses that, as it has none.

This opens it:

```rust
--8<-- "crates/brant-examples/examples/camera.rs:open"
```

- **Fix the exposure** if the vehicle moves. At 1 m/s and 2 m from a tag, with a focal length of 560 pixels, a picture of 2 ms is smeared by
  half a pixel, and one of 20 ms by six. A short exposure needs more light.
- **Choose a size that the camera sends without compression.** For most, that is up to 640 by 480 pixels. The driver says so if the camera only
  has compressed pictures at a size.
- **Take the path from `/dev/v4l/by-id`,** which stays the same if the cable is plugged in again.

A picture is there as soon as you ask, and it is always the newest. Those that came while your program was busy are gone:

```rust
--8<-- "crates/brant-examples/examples/camera.rs:newest"
```

`taken_at` is when the picture came, less `Config::latency`. No camera says how long it takes, and 33 ms is only a guess. To measure it, film
the clock on a screen that runs to milliseconds, together with the time that the program shows beside it.

### Both at once, on Linux

[Hardware mode](../vehicle/hardware.md) reads the receiver and the chip on a computer such as a Raspberry Pi, navigates with them and writes a
log. That needs no code.

### When a device fails

- **Broken bytes** cost only the packets that they are in. Points that are missing leave a hole in the turn. The IMU chip's bus is the exception: see above.
- **A device that is silent or sends nonsense** is reported by `state`, with the time since when. No driver ever stops the program.
- **A pulled cable** is reported by `SerialLine::problem`. The port is opened again when the cable is back. On Linux, use a path from
  `/dev/serial/by-id`, which stays the same.

See [When a part fails](../../concepts/failures.md) for how the autopilot responds when a device stops reporting.

### Another device

`ld19.rs` is the one to copy. Without its tests it has less than 200 lines. A driver of Brant

1. **takes bytes and gives measurements,** in `receive`. It opens nothing, waits for nothing and doesn't allocate,
2. **gives each measurement its own time.** Most devices count the time themselves, and `DeviceClock` fits that count to the clock of
   the computer. Without one, take the time when the message came, less what it took on the line, or find the pace as `rplidar.rs` does,
3. **says how it is doing,** with a `Link`,
4. **finds its way back** after a broken message, and loses no good one that follows,
5. **says in the README** whether it has read a real device, and which.

Then write the simulated device from the same manual, without looking at the driver, and test the two against each other: all is read
back as it was sent, broken bytes never give a wrong measurement, and a pulled cable is noticed. Test the driver on the examples of
the manual, too. A maintained crate with a permissive license is just as good as code of our own. It then goes behind the same five
points.

## Check the result

- Run the simulated device examples (`lidar_driver`, `imu_driver`, `robot_base` and `motion_capture`) and confirm their pose, angle and goal-arrival errors match the outputs above.
- For motion capture, carry the vehicle by hand with motors off and confirm north, east, up and heading all have the expected signs and values before attempting flight.
- For a new driver, verify against an independently written simulated device and the manual's examples that every valid packet decodes, broken bytes never yield a wrong measurement, and a pulled cable is reported.

## Limits

No driver has read a real device yet. What a simulated device can't show:

It is only as right as our reading of the manual. Where the LD19's manual says nothing, we guessed: that the time in a packet is that of
its last point, and that a distance of zero means that nothing came back. The RPLIDAR's doesn't say when it sends a packet, nor whether the angle in it is that
of its first point. The cameras were only tried on the simulated one of the Linux kernel, whose exposure can't be fixed. OptiTrack publishes no table of its bytes, so the simulated one follows that of the `natnet` crate, and a mistake in it would be in both. The simulated IMU chip has no noise, no bias and no delay of
its filters. The simulated base has the wheels
of a perfect floor: they don't slip. None of them shows how black, shiny or sunlit walls look, clocks that drift with the temperature, or a supply that is too
weak for the motor.

## Next

- [When a part fails](../../concepts/failures.md): how the autopilot handles silent or faulty sensors.
- [Sources of positions](outside.md): supply motion capture or other external positions to the autopilot.
- [Record real sensors on Linux](../vehicle/hardware.md): log a GNSS receiver and IMU using a vehicle config.
- [Firmware and messages](firmware.md): connect drivers to `step` on a microcontroller.

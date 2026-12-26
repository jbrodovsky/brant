# Drivers

!!! warning "No driver has read a real device yet"
    They are tested on simulated devices that send the same bytes, and on the examples in the manuals.

`brant-drivers` turns the bytes of a device into measurements. `brant-devices` has the simulated devices.

| Device | What it gives | Serial line |
|---|---|---|
| LD19 and LD06, 2D lidars | points with their own times, and whole turns | 230400 baud, one way |
| RPLIDAR C1 and S1, 2D lidars | the same | 460800 baud for a C1, 256000 for an S1. The driver starts the lidar |
| u-blox M9, M10 and F9, GNSS receivers | position and velocity with their uncertainty, for `strapdown` | as the receiver is set, or USB. The driver sends settings |
| ICM-42688-P, IMU chip | angles and velocities with their times, for `strapdown` | none: an SPI bus of up to 24 MHz |
| iRobot Create 2, and Roomba 500 and 600, robot bases | the counts of the wheels, bumpers and wheel drops. It takes speeds | 115200 baud |

## A map from the bytes of a lidar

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
       without the bytes    11.4     6.0
          from the bytes     9.1     3.8
```

![How far off the robot's pose was over the time, with the scans themselves and with the bytes. Both stay below 12 cm.](../figures/lidar_driver.svg)

That the bytes did better is luck. Over seven such drives, the worst error was 7 to 15 cm without them and 4 to 15 cm with them.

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

### An RPLIDAR

A C1 or S1 of Slamtec stands still until it is told to measure. The driver's `set_up` does that, and starts it again after it lost its
power. From there on, its points go into `Turns` like those of the LD19.

**It doesn't say when it measured.** So the driver finds the pace from the times when the packets come. In a test with packets that are
up to 6 ms late, the points are at most 1 ms off after the first second. Before that they can be off by more than the line is late.

**The older A1, A2 and A3 aren't read.** They send other formats. An S2 or S3 has more points in a turn than `Turns` keeps.

## A GNSS receiver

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
    [`with_rollback`](https://github.com/jbrodovsky/strapdown-rs/blob/v2/crates/strapdown/src/ins.rs), and on a microcontroller
    with `with_delayed_horizon`. [Fly](../tool/fly.md#late-gnss-fixes) shows what that does in a simulated flight. The starter project
    does this already, and so does `brant fly`.

## An IMU chip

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

![How far off the angle was over the time. With 1 ms for each sample it grows by nearly a degree each second. From the driver it stays at zero.](../figures/imu_driver.svg)

**Nothing on this bus has a checksum.** A flipped bit in a number isn't noticed, so keep its wires short.

## A robot base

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
mapped the office in 188 s
How far off the robot was then, in centimetres:
     by new wheels, as in the manual     122
       by wheels from the test drive      71
                  with the lidar too       4
 188 s: arrived, 2 cm from the goal, touched nothing
 216 s: arrived, 5 cm from the goal, touched nothing
 245 s: arrived, 3 cm from the goal, touched nothing
 264 s: arrived, 5 cm from the goal, touched nothing
 285 s: arrived, 4 cm from the goal, touched nothing
 315 s: arrived, 4 cm from the goal, touched nothing
at 0.3 m/s the program fell silent: the base stopped after 18 cm
```

![The way of the robot through the office, and the same way by the counts of its wheels alone. After the test drive, these stay nearer to the true way.](../figures/robot_base.svg)

The wheels alone aren't enough for a long drive either way. With the lidar, they needn't be.

**It stops when the program falls silent.** If nobody asks for a speed in half a second, the driver stops the base. It also does after the cable was
pulled, as soon as it is back.

!!! danger "If the computer dies, the base drives on"
    The Create 2 doesn't notice that nobody talks to it any more. Then only its own sensors stop it, at a cliff or when somebody lifts it. A
    bumper doesn't. So keep it slow, and stay near it.

**After it stopped itself, it waits for you.** `has_stopped_itself` says so, and `resume` lets it drive again.

**Its encoders don't see which way a wheel turns.** They count the way that was asked for. When a wheel changes its way, it rolls on for a
moment, and the driver counts that by how fast the wheel gets slower. It is up to some 3 mm off each time. Without that, the end of this drive
would be 2.4 m off by the wheels alone.

## Both at once, on Linux

[`brant record`](../tool/record.md) reads the receiver and the chip on a computer such as a Raspberry Pi, navigates with them and writes a
log. That needs no code.

## When a device fails

- **Broken bytes** cost only the packets that they are in. Points that are missing leave a hole in the turn. The IMU chip's bus is the exception: see above.
- **A device that is silent or sends nonsense** is reported by `state`, with the time since when. No driver ever stops the program.
- **A pulled cable** is reported by `SerialLine::problem`. The port is opened again when the cable is back. On Linux, use a path from
  `/dev/serial/by-id`, which stays the same.

## Another device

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

## What a simulated device can't show

It is only as right as our reading of the manual. Where the LD19's manual says nothing, we guessed: that the time in a packet is that of
its last point, and that a distance of zero means that nothing came back. The RPLIDAR's doesn't say when it sends a packet, nor whether the angle in it is that
of its first point. The simulated IMU chip has no noise, no bias and no delay of
its filters. The simulated base has the wheels
of a perfect floor: they don't slip. None of them shows how black, shiny or sunlit walls look, clocks that drift with the temperature, or a supply that is too
weak for the motor.

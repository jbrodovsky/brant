# Drivers

!!! warning "No driver has read a real device yet"
    They are tested on simulated devices that send the same bytes, and on the examples in the manuals.

`brant-drivers` turns the bytes of a device into measurements. `brant-devices` has the simulated devices.

| Device | What it gives | Serial line |
|---|---|---|
| LD19 and LD06, 2D lidars | points with their own times, and whole turns | 230400 baud, one way |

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

## When a device fails

- **Broken bytes** cost only the packets that they are in. Points that are missing leave a hole in the turn.
- **A device that is silent or sends nonsense** is reported by `state`, with the time since when. No driver ever stops the program.
- **A pulled cable** is reported by `SerialLine::problem`. The port is opened again when the cable is back. On Linux, use a path from
  `/dev/serial/by-id`, which stays the same.

## Another device

`ld19.rs` is the one to copy. Without its tests it has less than 200 lines. A driver of Brant

1. **takes bytes and gives measurements,** in `receive`. It opens nothing, waits for nothing and doesn't allocate,
2. **gives each measurement its own time.** Most devices count the time themselves, and `DeviceClock` fits that count to the clock of
   the computer. Without one, take the time when the message came, less what it took on the line,
3. **says how it is doing,** with a `Link`,
4. **finds its way back** after a broken message, and loses no good one that follows,
5. **says in the README** whether it has read a real device, and which.

Then write the simulated device from the same manual, without looking at the driver, and test the two against each other: all is read
back as it was sent, broken bytes never give a wrong measurement, and a pulled cable is noticed. Test the driver on the examples of
the manual, too. A maintained crate with a permissive license is just as good as code of our own. It then goes behind the same five
points.

## What a simulated device can't show

It is only as right as our reading of the manual. Where the LD19's manual says nothing, we guessed: that the time in a packet is that of
its last point, and that a distance of zero means that nothing came back. It also doesn't show how black, shiny or sunlit walls look,
clocks that drift with the temperature, or a supply that is too weak for the motor.

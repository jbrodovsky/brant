# Firmware and messages

Build Brant's `no_std` flight crates for a microcontroller and connect a companion computer over `brant-msgs`.

!!! warning "No board has run this yet"
    The crates are built for a Cortex-M4F with every change. They have never run on one. On an [emulated
    Cortex-M7](../vehicle/index.md#5-fly-on-an-emulated-chip), a whole flight gives the same digits as on a desktop.

## Before you start

Install Rust with the `thumbv7em-none-eabihf` target (see [Builds](../vehicle/builds.md)). For a complete project layout
with desktop, emulated and board builds, create a starter project with [From numbers to a board](../vehicle/index.md).

## Steps

### On a microcontroller

`strapdown`, `brant`, `brant-msgs` and `strapdown-physics` are `no_std` and never allocate. CI builds
them for this target:

```bash
cargo build -p brant -p brant-msgs --target thumbv7em-none-eabihf
```

That is `brant` without features. Of those, only `msgs`, `mavlink` and `signals` build for a microcontroller.

A firmware has to do three things: turn what the drivers read into `SensorEvent`s, call `step` at a fixed rate, and write
the actuators. `step` is a plain function without threads, a clock or I/O.

The whole of a `Commander` for the x500, with an EKF of 19 error states, takes this much:

| | Built for speed | Built for size |
|---|---|---|
| Code | 300 kB | 180 kB |
| `Commander` in memory | 29.2 kB | 29.2 kB |
| Stack at most | 63 kB | 84 kB |

These are from the machine code, and include the arithmetic for `f64`, which a Cortex-M4F doesn't have. The code and the
stack were measured before the autopilot listened to [other sources of positions](outside.md), so they are a little larger now. **Take a chip
with an FPU for `f64`,** such as an STM32H7, and compile for it with `-C target-cpu=cortex-m7`. Otherwise it calculates
`f64` in software, too. [Builds](../vehicle/builds.md#the-stm32h7) has all settings for it.

### With a second computer

A vehicle often has a Linux computer beside its microcontroller, for route planning. `brant-msgs` has the messages
between the two:

- **Linux asks, and the vehicle decides.** Linux sends missions and requests, never an actuator setting.
- **The vehicle flies on without Linux.** The mission is stored in the vehicle.
- **Damage is noticed.** Each frame has a checksum, and after a broken one the next can be read again.

| From Linux | From the vehicle |
|---|---|
| sign of life, request, mission item, [position or velocity](outside.md) | answer, status, solution, status of those positions |

`VehicleEnd` in `brant::msgs` does the vehicle's side, with the feature `msgs` of `brant`. `brant-msgs` makes and reads bytes. To move them over a serial line is up to your program.

In `brant fly`, a mission already goes through these bytes, although both sides run in one program.
[The README](https://github.com/jbrodovsky/brant/blob/main/crates/brant-msgs/README.md) has the frame and the size of each message.

## Check the result

- `cargo build -p brant -p brant-msgs --target thumbv7em-none-eabihf` completes without errors.
- In a starter project, `just emulate` matches the desktop flight output digit for digit, and `just board` produces the firmware binary (see [From numbers to a board](../vehicle/index.md#6-build-for-the-board)).

## Limits

No real board has run Brant yet. CI builds for Cortex-M4F, and full-flight numerical agreement has been checked only on
an emulated Cortex-M7. The code and stack figures in the table above were measured before outside position sources were
added, so current builds are slightly larger. `brant-msgs` encodes and decodes frames only; serial transport is left to
your program.

## Next

- [From numbers to a board](../vehicle/index.md): go from vehicle numbers to an emulated and board build.
- [Builds](../vehicle/builds.md): compiler flags, profiles and STM32H7 memory layout.
- [Drivers](drivers.md): turn sensor bytes into `SensorEvent`s.

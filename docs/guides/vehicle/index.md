# From numbers to a board

This is the way that we recommend from the numbers of a vehicle to a program for its microcontroller. Every step is one
command, and the same code goes through all of them.

!!! warning "The last step is yours"
    All steps up to an emulated chip are tested with every change. Nobody has run Brant on a real board yet.

## Before you start

Use a source checkout of Brant with Rust and `just` installed. Create the project from that checkout;
run the remaining commands in the new starter project. You need QEMU for the emulated-chip step and the Rust targets listed in [Builds](builds.md).

## Steps

### Create a project

You need [Rust](https://rustup.rs) and [just](https://github.com/casey/just). In a clone of Brant:

```bash
just new ../my-vehicle
cd ../my-vehicle
```

That makes a project of your own, which already flies: a quadrotor of 2 kg takes off, flies round a square of 30 m in a wind
of 5 m/s, and lands.

| Folder | What is in it | Where it runs |
|---|---|---|
| `vehicle/` | the numbers, the autopilot and the simulated world | everywhere |
| `desktop/` | flights with a log, a plot and a table | desktop, companion computer |
| `board/` | the program for the microcontroller | STM32H7 |

The starter is for quadrotors. For a robot on wheels or a fixed-wing, keep the project and put other parts into
`vehicle/`: those of [`on_wheels`](../../learn/flight/wheels.md) or of [Fixed-wing](../../learn/flight/fixed-wing.md).

### 1. Fly

```bash
just fly
```

```text
landed after              47.1 s
off the lines, at most    1.24 m
off its start, landed     0.26 m
touched the ground with   0.57 m/s
with a motor at its limit 3.1 % of the time
the log and the plot are in target/flight
```

![Seen from above: a square of 30 m. The true track and the one of the navigation are less than a metre apart most of the time, and the fixes are scattered round them.](../../figures/starter.svg)

These numbers are from the true state, which the autopilot never sees. The log is `flight.mcap`, and
[`brant fly --replay`](../cli/fly.md#replay-a-flight) can run it
through other filters.

### 2. Put in your numbers

They are all in `vehicle/src/numbers.rs`, each with where to get it. The simulator and the autopilot both read them there, so
they can't disagree. If a number can't be, `just fly` says which one.

The simulated sensors are in `vehicle/src/world.rs`. Put the noise of your IMU there. The fixes of its GNSS receiver come 200 ms
late, as those of a real one can.

If the real IMU turns out noisier than that, the vehicle measures it on the ground, and its navigation is told. `just fly`
then ends with a warning. With more than five times the noise, it isn't armed: `MOST_IMU_NOISE` in `vehicle/src/autopilot.rs`
is that limit. [A noisier IMU](../cli/noisy-imu.md) says what to do about it.

??? note "If you copied the starter before it measured the noise"
    Your copy goes on as it is, and refuses a noisier IMU. To let it measure the noise, change three things in
    `vehicle/src/autopilot.rs`, as the starter has them now:

    1. Set `most_noise: MOST_IMU_NOISE` in the `AlignmentConfig`.
    2. Give the `Commander` a `MeasuredAlignment::from(Alignment::new(ins, alignment)?)`.
    3. Let `navigation` take a `&MeasuredStart`. It begins at `start.state`, with `start.noise` as the noise in its `InsConfig`.

    Whatever else makes a navigation, as in `vehicle/src/flight.rs`, gets a `&MeasuredStart`, too. Don't do only the first: the
    vehicle would fly with a noisy IMU, and its navigation wouldn't know.

### 3. Tune

```bash
just tune
```

It flies with several values of `VELOCITY_TIME_S`, which says how quickly the vehicle corrects its velocity. The other gains
follow from it.

```text
The worst of 8 flights with each value:
velocity time   landed   off the lines   touchdown   motor at its limit
      0.150 s    8 of 8          1.68 m    0.61 m/s               21.3 %
      0.225 s    8 of 8          1.71 m    0.65 m/s                6.9 %
      0.300 s    8 of 8          1.76 m    0.62 m/s                3.1 %
      0.450 s    8 of 8          1.94 m    0.63 m/s                1.1 %
      0.600 s    8 of 8          2.25 m    0.60 m/s                0.3 %
      0.900 s    0 of 8   it hasn't landed after 180 s
```

**Take the shortest time that leaves the motors room**, which is 0.3 s here. A shorter one hardly flies better. If your real vehicle swings, take a longer one first.

### 4. Test

```bash
just test
```

This flies with eight different sets of sensor errors, and fails if one flight breaks a limit in
`desktop/tests/flights.rs`. Set the limits to what you need, and run it after every change.

### 5. Fly on an emulated chip

```bash
just emulate
```

QEMU emulates a Cortex-M7, the core of an STM32H7. The autopilot and the simulated world both run on it, and print where the
vehicle is with every digit. The command fails if one digit differs from the same flight on your computer.

It shows that the program fits into the memory, and that it calculates the same. **It says nothing about time**, because QEMU
doesn't emulate how long an instruction takes.

### 6. Build for the board

```bash
just board
```

The program for an STM32H743 is `target/thumbv7em-none-eabihf/firmware/board`. It is the one of the last step, at other
addresses. What is left for you, in this order:

1. **Run it as it is**, with a debugger that supports semihosting, because that is how it prints. It needs no sensors.
   Compare what it prints with `target/desktop.txt`.
2. **Measure the longest step** at the clock and with the caches that you will fly with. A step has 4 ms. See
   [Builds](builds.md#the-stm32h7) for what to expect.
3. **Put drivers in the place of the world.** They make `SensorEvent`s, a clock calls `step`, and the motors get what it
   returns. [Firmware and messages](../extending/firmware.md) has the rules.
4. **Fly without propellers first.**

## Check the result

`just test` must finish without a failed flight, `just emulate` must match the desktop output digit for digit, and
`just board` must produce the firmware file named above. A successful build is not a hardware flight test.

## Limits

The starter is a quadrotor example. Its emulated flight checks memory fit and numerical agreement, not real-time
execution, sensor wiring or motor output. Brant has not run on a real board. Measure step time and check drivers on
your hardware before attempting flight, as the board step describes.

## Next

- [Builds](builds.md): the settings behind these commands, and why.
- [Check a mission on a board](same-on-a-board.md): the same for a config of `brant fly`, on every number of every step.
- [Missions and failsafes](../../concepts/missions.md).

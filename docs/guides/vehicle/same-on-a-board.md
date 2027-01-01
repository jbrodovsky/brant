# Check a mission on a board

`just chip-test` flies a mission on your computer and again on a microcontroller, and names the first step and the first number that differ. Use it
before you trust a flight in the simulator to say what your board will do, and after a change of compiler, chip or settings.
It also says which step took the chip the longest.

It is a tool for a clone of Brant's repository, and not part of the program `brant`.

## Before you start

You need a config of `brant fly` with a mission file or a planned route, a clone of Brant, Rust, and [`just`](https://github.com/casey/just). Install
[QEMU](https://www.qemu.org) for an emulated chip (`sudo apt install --no-install-recommends qemu-system-arm`), or
[probe-rs](https://probe.rs) 0.32 for a board with a debug probe.

## Steps

### Fly on an emulated chip

In the clone:

```bash
just chip-test examples/demo/multirotor.toml
```

```text
The same on the board: all 130261 steps, with 48 numbers each, bit by bit
Slowest step of the flight: 919840 instructions, step 33251
A step lasts 4.0 ms. At one instruction per cycle, the processor needs 230 MHz for it
```

It builds the program for the chip and the one for your computer. Your computer flies the mission first, in the simulator, and keeps all that the autopilot was given: the measurements, and the bytes of
the mission and the commands. The chip's program then makes the same autopilot, flies on the same, and sends back 48 numbers for each step: what
the autopilot is doing, the actuators, the position, velocity, attitude and sensor biases, and how sure the estimator is of the first three. They have to
have the same bits. The files of both flights are in `target/chip-test`, whatever the config says.

### Fly on a real board

Connect the board, and put the command that runs a program on it behind the config:

```bash
just chip-test my-flight.toml \
    probe-rs run --chip STM32H743ZITx --semihosting-file mission.bin --semihosting-file answers.bin
```

The program is then for an STM32H743 with 2 MB of flash. For another chip, change `crates/brant-board/memory/stm32h743.x`.

The command runs in the folder of the flight, which has `mission.bin` and gets `answers.bin`, and the program's path is added at its end. Any
other tool works that gives the chip these two files by semihosting. An STM32H743 hasn't the memory to
go back in time for a late fix, so such a config needs this:

```toml
[estimator]
late_measurements = "delayed_horizon"
```

[Late GNSS fixes](../cli/late-gnss.md) says what that changes.

## Check the result

The exit code is 0 if all steps are the same, and 1 if one differs or the flight failed. When something differs, it says where. Here, the program for the chip had a gain that was 0.1 % larger:

```text
Not the same on the board, from step 3256 on, at 13.024 s: actuator 1
  on this computer  956.3133821225565
  on the board      956.3237483484669
Slowest step of the flight: 919840 instructions, step 33251
A step lasts 4.0 ms. At one instruction per cycle, the processor needs 230 MHz for it
```

What differs later mostly follows from that, so look for the cause there. If the actuators differ and the position doesn't, for example, it is in the
control loops and not in the estimator.

**The slowest step** is counted in processor cycles on a board, and in instructions in the emulator. Here are the two demo missions in the emulator:

| | Slowest step, in instructions | At one instruction per cycle |
|---|---|---|
| Multirotor | 919 840 | 230 MHz |
| Multirotor, `delayed_horizon` | 423 240 | 106 MHz |
| Fixed-wing | 895 040 | 224 MHz |
| Fixed-wing, `delayed_horizon` | 400 240 | 100 MHz |

It is the slowest one while the vehicle was armed. After the landing, the autopilot makes its estimator ready for the next flight, and a step there may take longer.

## Limits

- **No real board has flown this yet.** The emulator shows that the program calculates the same. It has 16 MB of RAM. With the 512 kB of an STM32H743, both demo missions
  still flew with `delayed_horizon`. It knows nothing of caches or of how many cycles
  an instruction takes, so its MHz are only a guide: a real Cortex-M7 can do two instructions in one cycle, and can wait many cycles for one. Only a board says whether a step is done in time.
- **The chip is given what the sensors measured.** Drivers, interrupts and wiring aren't part of it.
- It takes multirotors and fixed-wings on the Earth, with one IMU, one GNSS receiver and the extended Kalman filter, `ekf`. Whatever else a config asks for
  and the chip's program can't do is refused before the flight, with the reason.
- The program can't be used in flight: it waits for the debug probe.

## Next

- [Builds](builds.md) has the settings that make the program fast enough.
- [Firmware and messages](../extending/firmware.md) is about a program that does fly.

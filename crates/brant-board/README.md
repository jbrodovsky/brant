# brant-board

Flies a mission on a microcontroller that has been flown on a desktop computer, so that the two can be compared step by step. This is the other half of
`brant board`, and [its guide](../../docs/guides/vehicle/same-on-a-board.md) says how to use it.

This crate is part of [Brant](../../README.md).

- **The library** is `no_std`, without allocation. `run` reads a record, which begins with the settings of the vehicle, makes the autopilot, and flies on what
  the sensors measured and what came over the line from the companion computer. It answers each step with a `StepValues`: 48 numbers that are compared bit by
  bit. The tests of `brant-cli` run it on the desktop.
- **The program** does this on a Cortex-M7, and reads and writes files of the computer at the other end of the debug probe, by semihosting. With
  the feature `emulator`, it is for QEMU's `mps2-an500`, and otherwise for an STM32H743.

`Navigator` does the same as the one that `brant fly` uses, which allocates. So it, too, has to change when that one does, and the comparison shows if it
hasn't.

It isn't for flying: it waits for the debug probe at every block of the record.

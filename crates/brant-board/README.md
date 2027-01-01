# brant-board

Flies a mission on a desktop computer and again on a microcontroller, and compares each step. In a clone of [Brant](../../README.md), `just chip-test` builds
and runs it, and [its guide](../../docs/guides/vehicle/same-on-a-board.md) says more. This crate isn't published, and isn't part of the program `brant`.

It is two programs in one. Built for a desktop computer, it flies the mission in the simulator of [`brant-cli`](../brant-cli/), starts the other one, and compares.

Built for a chip, it flies the recorded mission again. It runs on a Cortex-M7, and reads and writes files of the computer at the other end of the debug probe, by semihosting. With the feature `emulator`, it is for
QEMU's `mps2-an500`, and otherwise for an STM32H743. What it does with these files is in [`brant::board`](../brant/src/board/).

The one for the chip isn't for flying: it waits for the debug probe at every block of the record.

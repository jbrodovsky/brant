# brant-board

The program for a microcontroller that flies a recorded mission again, so that each step can be compared with the flight on a desktop computer. This is the other
half of `brant board`, and [its guide](../../docs/guides/vehicle/same-on-a-board.md) says how to use it. It is part of [Brant](../../README.md), and is
built from a clone of it: this crate isn't published.

It runs on a Cortex-M7, and reads and writes files of the computer at the other end of the debug probe, by semihosting. With the feature `emulator`, it is for
QEMU's `mps2-an500`, and otherwise for an STM32H743. What it does with these files is in [`brant::board`](../brant/src/board/).

It isn't for flying: it waits for the debug probe at every block of the record.

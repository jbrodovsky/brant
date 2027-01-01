# brant::board

**This is support for a test, and no part of the autopilot.** You don't need it to build or fly a vehicle.

Flies a mission once more that `brant fly` has flown, on what its autopilot was given, so that the two can be compared step by step. This module is behind the
feature `board` of [`brant`](../../README.md). It is `no_std`, without allocation, and runs on the desktop, too.

`run` reads a record, which begins with the settings of the vehicle, makes the autopilot, and flies on what the sensors measured and what came over the line
from the companion computer. It answers each step with a `StepValues`: 48 numbers that are compared bit by bit.

- [`brant-board`](../../../brant-board/) is the program for the chip around it, and the one for a desktop computer, which writes the
  record, has the chip fly on it, and compares. `just chip-test` runs both, and [its guide](../../../../docs/guides/vehicle/same-on-a-board.md) says how
  to use it. Its tests run this module on the desktop.

`Navigator` does the same as the one that `brant fly` uses, which allocates. So it, too, has to change when that one does, and the comparison shows if it
hasn't.

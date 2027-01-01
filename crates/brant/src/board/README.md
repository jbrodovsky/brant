# brant::board

Flies a mission once more that `brant fly` has flown, on what its autopilot was given, so that the two can be compared step by step. This module is behind the
feature `board` of [`brant`](../../README.md). It is `no_std`, without allocation, and runs on the desktop, too.

`run` reads a record, which begins with the settings of the vehicle, makes the autopilot, and flies on what the sensors measured and what came over the line
from the companion computer. It answers each step with a `StepValues`: 48 numbers that are compared bit by bit.

- [`brant-board`](../../../brant-board/) is the program for the chip around it.
- `brant board` writes the record, has that program run, and compares. [Its guide](../../../../docs/guides/vehicle/same-on-a-board.md) says how to use
  it. The tests of `brant-cli` run this module on the desktop.

`Navigator` does the same as the one that `brant fly` uses, which allocates. So it, too, has to change when that one does, and the comparison shows if it
hasn't.

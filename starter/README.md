# A vehicle on Brant

This project flies a quadrotor of 2 kg in the simulator. Make it yours in this order. You need
[Rust](https://rustup.rs) and [just](https://github.com/casey/just).

1. **`just fly`** flies it once. Look at `target/flight/track.svg`.
2. Put your vehicle's numbers into [`vehicle/src/numbers.rs`](vehicle/src/numbers.rs), and fly again.
3. **`just tune`** tries several values of the one number that says how quickly it reacts. Put the best one into the same file.
4. **`just test`** flies with several sensor errors. The limits are in [`desktop/tests/flights.rs`](desktop/tests/flights.rs).
5. **`just emulate`** flies the same program on an emulated Cortex-M7, and compares every digit.
6. **`just board`** builds it for an STM32H743. Nobody has run it on a real one yet.

| Folder | What is in it | Where it runs |
|---|---|---|
| `vehicle/` | the numbers, the autopilot and the simulated world | everywhere |
| `desktop/` | flights with a log, a plot and a table | desktop, companion computer |
| `board/` | the program for the microcontroller | STM32H7 |

Don't set a `RUSTFLAGS` environment variable: it would replace the flags in `.cargo/config.toml`, and one of those keeps
the failsafes working. The build stops if they are missing.

Brant's guide says more, on its pages "From numbers to a board" and "Builds".

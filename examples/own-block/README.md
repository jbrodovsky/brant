# A block of states of your own

A `brant` whose filter can find out how much too long a radio measures its distances. Brant's guide explains it under
"States of your own".

```sh
cargo run --release -- fly beacons.toml
cargo test --release
```

- `ranging/` has the state and the measurement that shows it. It needs no `std`, so the firmware can use it as it is.
- `program/` is the command line of Brant with the block and the simulated radio in it.

**To begin one of your own**, copy this folder, and set the commit of Brant and strapdown in its `Cargo.toml`. Copy
`starter/.cargo/config.toml` of Brant with it: its flags keep the failsafes working.

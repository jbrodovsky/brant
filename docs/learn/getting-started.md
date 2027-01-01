# Getting started

Install the `brant` program, fly a simulated quadrotor mission with a GNSS outage, and swap one part of the autopilot.

## Before you start

You need [uv](https://docs.astral.sh/uv/), which installs Python programs, and Git for the example configs. No Rust is needed.

The configs that this guide flies are in the folder `examples` of the clone, and name each other from there. **So stay in the
clone for the commands of this guide.** For files of your own, `brant` works in any folder.

## Steps

### Install

Install `brant`, and clone the repository for its examples:

```bash
uv tool install brant
git clone https://github.com/jbrodovsky/brant
cd brant
```

Confirm that `brant` is on your `PATH`:

```bash
brant --help
```

If the shell doesn't find it, run `uv tool update-shell` and open a new one. `uv tool upgrade brant` gets a newer version.

There are two other ways:

- **As a download:** the [releases](https://github.com/jbrodovsky/brant/releases) have the same program for Linux, macOS and Windows, with the
  examples in the same folder. The programs aren't signed, so macOS and Windows warn about them.
- **Built from source:** this needs [Rust](https://rustup.rs), with the linker that its installer asks for, and some minutes.

    ```bash
    RUSTFLAGS="-C llvm-args=-enable-dfa-jump-thread=false" cargo install --locked brant-cli
    ```

    The failsafes need [this compiler flag](../guides/vehicle/builds.md#the-flag-that-every-build-needs), and the build stops without it. In a clone,
    `cargo install --locked --path crates/brant-cli` has it already, as long as no `RUSTFLAGS` environment variable replaces it.

### Fly the demo

Run the simulated multirotor mission:

```bash
brant fly examples/demo/multirotor.toml
```

A simulated quadrotor takes off, flies to a waypoint, loiters for 60 s, returns and lands. A wind of 6 m/s blows, and on the way
there is no GNSS for 30 s. The autopilot gets nothing but what the simulated sensors measure.

You can also fly the same mission with a simulated fixed-wing aircraft:

```bash
brant fly examples/demo/fixed-wing.toml
```

### Swap a part

Open `examples/demo/multirotor.toml`, change `kind = "ekf"` to `"ukf"`, and fly again:

```bash
brant fly examples/demo/multirotor.toml
```

The navigation filter is now an unscented Kalman filter, and all else is as it was. [Fly](../guides/cli/fly.md) lists the other choices.

## Check the result

The multirotor demo takes some seconds and prints a summary of the flight. These are three parts of that output:

```text
The flight took 509.0 s.

It touched the ground at 520.5 s, 0.4 m from its place (0.1 m along its way and 0.4 m across), at 0.48 m/s down and with a bank of 2 degrees.

Without GNSS from 100.0 s to 130.0 s, the position was up to 32.0 m off, or 2.8 standard deviations.
```

The folder `target/demo/multirotor` has a plot of the track, one of the height and the airspeed, and a log (`flight.mcap`).
After swapping `ekf` to `ukf`, the command runs the same mission and prints updated landing and outage numbers for the new filter.

## Limits

- This mission runs in simulation only; it does not establish hardware readiness.
- Commands that use the guide's `examples/` configs must be run from inside the cloned repository.
- Output numbers are repeatable on the same machine with the same config, but can differ in the last digits across
  processor architectures.

## Next

- [Flight](flight/index.md): build an autopilot in Rust and step through multirotor, fixed-wing, rover and boat tutorials.
- [How the parts fit](../concepts/parts.md): understand the loop, interchangeable traits and crates.
- [Examples](examples.md): browse the compiled Rust examples and CLI configs quoted in this guide.
- [Set up](../guides/cli/setup.md): generate a flight config of your own with `brant setup`.
- [Drive](../guides/cli/drive.md): map an unknown simulated office with a lidar and drive to goals with `brant drive`.
- [Doctor](../guides/cli/doctor.md): diagnose navigation faults in PX4, ArduPilot or Brant logs with `brant doctor`.
- [From numbers to a board](../guides/vehicle/index.md): start a project for your own quadrotor.
- [Reference](../reference/index.md): look up declarations, scoreboard results and how to build local rustdoc (`cargo doc --workspace --all-features --no-deps --open`).

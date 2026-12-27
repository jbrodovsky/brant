# Getting started

This page installs the `brant` program, flies a mission in the simulator and swaps a part of the autopilot.

## Install

You need Git and [Rust](https://rustup.rs), with the linker that Rust's installer asks for. Nothing is on crates.io yet, so
`brant` is installed from its source:

```bash
git clone https://github.com/jbrodovsky/brant
cd brant
cargo install --locked --path crates/brant-cli
```

That takes a few minutes, because everything is downloaded and built. Then `brant` is a command like any other:

```bash
brant --help
```

If the shell doesn't find it, add `~/.cargo/bin` to your `PATH`. To get a newer version, run `git pull` and install it again.

!!! warning "Install it from a clone, not with `--git`"
    The build needs [a compiler flag](guides/vehicle/builds.md#the-flag-that-every-build-needs) that is in the repository, and
    `cargo install --git` doesn't read it. Without the flag, a failsafe can go wrong. So the build stops if it is missing. A
    `RUSTFLAGS` environment variable also replaces it.

The configs that this guide flies are in the folder `examples` of the clone, and name each other from there. **So stay in the
clone for the commands of this guide.** For files of your own, `brant` works in any folder.

## Fly the demo

```bash
brant fly examples/demo/multirotor.toml
```

A simulated quadrotor takes off, flies to a waypoint, loiters for 60 s, returns and lands. A wind of 6 m/s blows, and on the way
there is no GNSS for 30 s. The autopilot gets nothing but what the simulated sensors measure. It takes some seconds and prints how
it went. These are three parts of that:

```text
The flight took 509.0 s.

It touched the ground at 520.5 s, 0.4 m from its place (0.1 m along its way and 0.4 m across), at 0.48 m/s down and with a bank of 2 degrees.

Without GNSS from 100.0 s to 130.0 s, the position was up to 32.0 m off, or 2.8 standard deviations.
```

The folder `target/demo/multirotor` has a plot of the track, one of the height and the airspeed, and a log.

A fixed-wing flies the same mission:

```bash
brant fly examples/demo/fixed-wing.toml
```

## Swap a part

Open `examples/demo/multirotor.toml`, change `kind = "ekf"` to `"ukf"`, and fly again. The filter is another one now, and all else
is as it was. [Fly](guides/cli/fly.md) lists the other choices.

## Make a flight of your own

```bash
brant setup > flight.toml
brant fly flight.toml
```

`setup` prints a config that works as it is, with every other option in it as a comment. With `--guided`, it asks you what to fly.
[Set up](guides/cli/setup.md) has more.

## Drive a robot through rooms

```bash
brant drive --to 7.5,9.5 --to 3,13.5
```

A small robot with a lidar maps an office that it doesn't know, and then drives to the two places by that map.
[Drive](guides/cli/drive.md) goes on from there.

## Look into a log of your own

`brant doctor` reads logs of PX4 and ArduPilot, too, and says what is wrong with the navigation:

```bash
brant doctor flight.ulg --html report.html
```

[Doctor](guides/cli/doctor.md) has a made-up log to try it on.

## Read the reference

The documentation of every type, with more examples, comes with the source:

```bash
cargo doc --workspace --all-features --no-deps --open
```

## Next

- [How the parts fit](concepts/parts.md): the crates and what is between them.
- [Flight](learn/flight/index.md): an autopilot in a program of your own.
- [From numbers to a board](guides/vehicle/index.md): a project for your own quadrotor.

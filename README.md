<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/assets/brand/banner-dark.svg">
    <img alt="brant: Open-source autopilot in Rust. The same code in simulation and in flight." src="docs/assets/brand/banner-light.svg" width="100%">
  </picture>
</p>

<p align="center">
  <a href="https://github.com/jbrodovsky/brant/actions/workflows/ci.yml"><img alt="CI" src="https://github.com/jbrodovsky/brant/actions/workflows/ci.yml/badge.svg?branch=main"></a>
  <a href="#the-demo"><img alt="status: flown in simulation only" src="https://img.shields.io/badge/status-flown%20in%20simulation%20only-orange?style=flat"></a>
  <a href="#which-crate-does-what"><img alt="flight code: no_std, allocation-free" src="https://img.shields.io/badge/no__std-allocation--free-F04E23?style=flat"></a>
  <a href="rust-toolchain.toml"><img alt="MSRV 1.100" src="https://img.shields.io/badge/MSRV-1.100-F04E23?style=flat&logo=rust"></a>
  <a href="#license"><img alt="license: MIT OR Apache-2.0" src="https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue?style=flat"></a>
</p>

# Brant

An autopilot for multirotors and fixed-wing aircraft, in Rust. It is in development, and has flown in simulation only.

It also drives [small robots on wheels](docs/learn/flight/wheels.md), with whatever shows how they move: wheel encoders, visual
odometry, an IMU or motion capture. And it takes [boats](docs/learn/flight/boats.md) through whole missions.

It is built on four open crates: [`strapdown`](https://github.com/jbrodovsky/strapdown-rs) for navigation and
simulation, [`estimate`](https://github.com/jbrodovsky/estimate) for filters,
[`regulate`](https://github.com/jbrodovsky/regulate) for controllers and
[`orientate`](https://github.com/jbrodovsky/orientate) for guidance.

## The demo

You need Git and [Rust](https://rustup.rs), with the linker that Rust's installer asks for. Installing
takes a few minutes, because everything is downloaded and built. After that, a flight takes seconds.

```bash
git clone https://github.com/jbrodovsky/brant
cd brant
cargo install --locked --path crates/brant-cli
brant fly examples/demo/multirotor.toml
brant fly examples/demo/fixed-wing.toml
```

Nothing is on crates.io yet. Install from a clone, as here, and not with `cargo install --git`, which misses
[a compiler flag](docs/guides/vehicle/builds.md#the-flag-that-every-build-needs) that the failsafes need. `brant help` lists the commands.

Both vehicles fly [one mission](examples/demo/mission.toml): take off, go to a waypoint, loiter for 60 s, return and
land. A wind of 6 m/s blows, and on the way to the waypoint there is no GNSS for 30 s. The autopilot gets nothing but
what the simulated sensors measure.

<p>
  <img src="examples/demo/multirotor.svg" width="49%" alt="The multirotor's track, a straight line there and back. Without GNSS it drifts 32 m off, and then it returns to the line.">
  <img src="examples/demo/fixed-wing.svg" width="49%" alt="The fixed-wing's track: the launch to the north, the way to a circle round the waypoint, the way back, and a circle and a straight glide down to the start.">
</p>

Each command prints how the flight went, and leaves this plot, one of the height and the airspeed, and a log in
`target/demo`. `brant fly --replay` can run the log through another filter, and `brant-view`
[shows it in 3D](docs/guides/cli/view.md), with what the autopilot did and what it could trust.

You can also plan the mission in QGroundControl and command the vehicle from there:
[here is how](docs/guides/cli/qgroundcontrol.md).

To swap a part, change a word in the config file:

| Part | Key | Choices |
|---|---|---|
| Filter | `kind` in `[estimator]` | `"ekf"`, `"ukf"`, `"full_state_ekf"` |
| Law that steers along the path | `kind` in `[guidance]` | `"vector-field"`, `"line-of-sight"`, `"integral-line-of-sight"`, `"pure-pursuit"` |
| Attitude controller | `kind` in `[controller]` | `"geometric"`, `"pid"` |

All 32 combinations of these with the two vehicles and the first two filters fly in the tests. A part of your own is a trait to implement:
[here is an example of each](crates/brant/README.md#parts-of-your-own).

## A robot in rooms

```bash
brant drive --to 7.5,9.5 --to 3,13.5
```

A small robot with a lidar maps an office that it doesn't know, and then drives where it is told by that map, without ROS.
[The guide](docs/guides/cli/drive.md) goes on from there.

<p>
  <img src="docs/figures/drive.svg" width="70%" alt="The map of an office from above, with the way of the robot through all rooms and then to two goals.">
</p>

## What is wrong in your log

`brant doctor` reads flight logs of PX4 and ArduPilot, too. It says what is wrong with the navigation, how that shows, what
could cause it and what to do:

```bash
brant doctor check flight.ulg --html report.html
```

[The doctor guide](docs/guides/cli/doctor.md) explains the checks. `brant doctor outage` says how far off the navigation in such a
log would have been without GNSS. [`brant convert`](docs/guides/cli/convert.md) turns such a log into one for
`brant fly --replay` or `brant doctor compare`, or into a table for pandas, Polars or DuckDB.

## What it can't do yet

- **Fly a real vehicle.** It has [drivers](docs/guides/extending/drivers.md) for lidars, a GNSS receiver, an IMU chip, motion capture and a robot base that no real one has tried, and no board has run it. CI only builds the flight code for a Cortex-M4F. If you
  want to fly today, use PX4 or ArduPilot.
- **Do everything that a ground station offers.** QGroundControl can watch, plan and command, but
  [some of its buttons](docs/guides/cli/qgroundcontrol.md#buttons-for-brant) need an autopilot that it knows.
- **See obstacles in the air.** Only a robot on wheels maps rooms and drives around things. An aircraft plans around the areas
  and hills that you give it, and knows of nothing else.
- **Stay the same.** Nothing is on crates.io, and any interface can still change.

The [milestones](https://github.com/jbrodovsky/brant/milestones) say what comes next, without dates.

## Which crate does what

| Crate | What it does | `no_std` |
|---|---|---|
| [`brant`](crates/brant/) | The autopilot: guidance, control, mixing, the mission and failsafes, and [block diagrams](crates/brant/src/blocks/) as Rust code. Add this one to build your own | yes |
| [`brant-msgs`](crates/brant-msgs/) | The messages between the microcontroller that flies and a computer that plans | yes |
| [`brant-drivers`](crates/brant-drivers/) | Reads what sensors send. So far 2D lidars, a GNSS receiver, an IMU chip, motion capture and a robot base, tried only in simulation | yes |
| [`brant-cli`](crates/brant-cli/) | The `brant` command: fly in the simulator, plan routes, drive a robot through rooms, sail a boat, and examine logs | no |
| [`brant-board`](crates/brant-board/) | Flies a mission on a desktop computer and again on a chip, and compares the two, with `just chip-test`. It is built from a clone, and not published | yes |
| [`brant-compare`](crates/brant-compare/) | Flies the same missions with Brant and with PX4, and compares them | no |
| [`brant-examples`](crates/brant-examples/) | The programs that the guide quotes | no |

The rest are modules of `brant`, each behind a feature of its name. None is on by default, so an autopilot for a microcontroller has
nothing of them:

| Module | What it does | `no_std` |
|---|---|---|
| `brant::msgs` | The vehicle's end of the line to a computer that plans, with the messages of `brant-msgs` | yes |
| [`brant::mavlink`](crates/brant/src/mavlink/) | Lets QGroundControl and others who speak MAVLink watch, plan and command | yes |
| [`brant::board`](crates/brant/src/board/) | Test support, no part of the autopilot: flies a recorded mission again, for `just chip-test` | yes |
| [`brant::map`](crates/brant/src/map/) | Maps and SLAM from the scans of a 2D lidar, with or without the autopilot | no |
| [`brant::route`](crates/brant/src/route/) | Drives a robot to a place on such a map, around what is in the way | no |
| [`brant::tags`](crates/brant/src/tags/) | Finds AprilTags in the pictures of a camera, and where the vehicle is by them | no |
| [`brant::world`](crates/brant/src/world/) | Simulated rooms, with a lidar and a robot that carries it | no |
| [`brant::devices`](crates/brant/src/devices/) | Simulated devices that send the same bytes as real ones, for testing drivers | no |
| [`brant::logs`](crates/brant/src/logs/) | Reads flight logs of PX4, ArduPilot and Brant | no |
| [`brant::doctor`](crates/brant/src/doctor/) | Finds what is wrong with the navigation in such a log | no |

The guide is in [`docs/`](docs/index.md). `uvx --with-requirements docs/requirements.txt mkdocs serve` shows it.

## Where the history is from

The crates were part of strapdown v2 until December 2026, and came here with their history. In commits from before the
move, issue and pull request numbers are those of
[strapdown-rs](https://github.com/jbrodovsky/strapdown-rs).

## Running the full CI locally

To build and fly Brant, you need [Rust](https://rustup.rs) and the linker that its installer asks for (on Ubuntu, `sudo
apt install build-essential`). The tools below are optional. With all of them, `just ci` runs every job of
[`ci.yml`](.github/workflows/ci.yml) on your computer, the embedded ones included, and each recipe also runs alone. The
commands are for Ubuntu, and the recipes need a Linux with bash and coreutils, for `timeout` around the emulator.

| Tool | Recipes that need it | Install |
|---|---|---|
| Python 3 and [jq](https://jqlang.org) | `just release-scripts` | `sudo apt install python3 jq` |
| [just](https://github.com/casey/just) | all of them | `cargo install --locked just` |
| [cargo-deny](https://github.com/EmbarkStudios/cargo-deny) 0.19 or newer | `just deny`, `just audit` | `cargo install --locked cargo-deny` |
| [uv](https://docs.astral.sh/uv/) | `just user-guide`, `just viewer`, `just python`, `just scoreboard-check`, `just serve`, `just view`, `just scoreboard`, `just fmt-fix` | from its site |
| [cargo-about](https://github.com/EmbarkStudios/cargo-about) | `just python` | `cargo install --locked cargo-about --features cli` |
| [QEMU](https://www.qemu.org) | `just starter`, `just board` and `just chip-test`: flights on an emulated Cortex-M7 | `sudo apt install --no-install-recommends qemu-system-arm` |

The ARM builds need no cross compiler: [`rust-toolchain.toml`](rust-toolchain.toml) adds the `thumbv7em-none-eabihf`
target with the first `cargo` command, `just bare-metal` builds libraries, which no linker touches, Rust's own linker
links the starter's firmware, and no dependency builds C code, which `just no-c` checks. So there is no
`arm-none-eabi-gcc` to install. `just starter` also builds for `aarch64-unknown-linux-musl`, which the starter's own
`rust-toolchain.toml` adds.

`just ci` also flies the long flights that CI leaves out on a pull request, so it takes longer than CI does there.

## Contributing

Bug reports and pull requests are welcome: see [CONTRIBUTING.md](CONTRIBUTING.md). For a security problem, follow
[SECURITY.md](SECURITY.md).

## License

Licensed under either the [Apache License, Version 2.0](LICENSE-APACHE) or the [MIT license](LICENSE-MIT), at your option.

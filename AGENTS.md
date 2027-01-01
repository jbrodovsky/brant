# Repository guidelines

Brant is an autopilot on the navigation of [strapdown](https://github.com/jbrodovsky/strapdown-rs). Its design is
still in strapdown's [design document](https://github.com/jbrodovsky/strapdown-rs/blob/main/docs/superpowers/specs/2026-12-21-strapdown-v2-design.md).

## Layout

**What is a crate and what is a module:** something that could be used without the autopilot by somebody else, or is a program of its own, is
a crate. Everything else is a module of `brant` behind a feature of its name, and no such feature is on by default. Few crates are better than many:
each that is published has to be maintained. James decides about an exception.

- `crates/brant/`: the autopilot, missions and failsafes, for all kinds of vehicles. `no_std` without features, and with `board`, `msgs`, `mavlink` and `signals`.
  The modules below that need `std` turn on its feature `std`. Nothing of the autopilot may use any module of a feature, and their tests are in
  `tests/<module>/`, with an entry in `Cargo.toml` that names the features. Its control loops are moving onto diagrams of
  `brant::blocks`, one at a time, and each flies the same bits as before.
- `crates/brant/src/map/`: maps from the scans of a 2D lidar. For a Linux computer: it allocates. It uses nothing of the autopilot, nor the
  other way round.
- `crates/brant/src/route/`: brings a robot to a place on such a map. As `brant::map`, on which it builds.
- `crates/brant/src/world/`: simulated rooms with a lidar and a robot that carries it. For a desktop computer.
- `crates/brant/src/tags/`: finds AprilTags in pictures, and the vehicle by them. As `brant::map`, and it uses no other module.
- `crates/brant-drivers/`: drivers that turn the bytes of a device into measurements. `no_std`, and it depends on no other crate
  of Brant. Opening a serial port is behind its `serial` feature, and motion capture, which allocates, behind `opti-track`. Its README says which devices have been tried for real.
- `crates/brant/src/devices/`: simulated devices that send the same bytes, for testing the drivers. For a desktop computer. It must
  not use `brant-drivers` or `brant::tags` outside of its tests, or a mistake could cancel itself.
- `crates/brant-msgs/`: the messages between the microcontroller and a computer that plans. `no_std`, and it depends on no other crate of
  Brant.
- `crates/brant/src/msgs/`: the vehicle's end of that line, and the messages made of the autopilot's types. `no_std`.
- `crates/brant/src/logs/`: reads logs of PX4, ArduPilot and Brant into one form. ArduPilot's code is GPL: read its public
  documents, never its source.
- `crates/brant/src/doctor/`: the rules of `brant doctor` and its reports. Neither this nor `brant::logs` uses
  the autopilot.
- `crates/brant/src/mavlink/`: the adapter between those messages and MAVLink, for ground stations. `no_std`, but it runs
  beside the flight code and never in it.
- `crates/brant-cli/`: the `brant` binary with its `setup`, `fly`, `drive`, `sail`, `diagram`, `convert` and `doctor`
  commands. Vehicle commands accept simulator, recording and hardware sources. Logs, plots and replays use
  `strapdown-cli`.
- `crates/brant-board/`: a test of microcontrollers, which `just chip-test` runs. Built for a chip, it flies a recorded mission. Built for a desktop computer, it flies that mission in the
  simulator of `brant-cli` first, and compares each step. Not published, and no part of `brant`: who wants it has a clone.
- `crates/brant/src/board/`: what that program does, without the chip. Support for that test, and no part of the autopilot. `no_std`, and the tests of `brant-board` run it on the desktop. Its navigator has to do what that of `strapdown-cli` does, bit by bit, and `just board` checks it.
- `crates/brant-compare/`: flies the same mission with Brant and with PX4, and scores both. For a desktop computer. PX4 is a
  program of its own that somebody has built elsewhere: nothing of it is in here, and CI doesn't fly it.
- `crates/brant/src/blocks/`: block diagrams, with the `diagram!` macro. `no_std`, and behind no feature, because the autopilot is made with
  them. It must use nothing else of `brant`, so that it could become a crate of its own again.
- `crates/brant-macros/`: what `diagram!` runs in the compiler. Rust wants a crate of its own for that. The code that it makes names only
  `::brant::blocks` and `::core`.
- `crates/brant-diagram-syntax/`: reads, checks and draws what is in a `diagram!`, for the macro and for `brant diagram`, so
  that both find the same mistakes. A desktop computer runs it, and nothing of it gets into the vehicle.
- `crates/brant-examples/`: the programs that the guide quotes. With `--figure`, each draws its figure into `docs/figures`.
  `src/logs/` makes logs up, with a fault in each, for tests and for the guide.
- `viewer/`: `brant-view`, a Python package that shows flights in Rerun, on top of strapdown's `viewer/`. No crate
  depends on it.
- `python/`: `brant`, a Python package that runs the `brant` binary, which its wheel contains, and gives its results as
  data frames. It has no Rust of its own.
- `scoreboard/`: compares Brant's navigation with PX4's EKF2 on public flight logs, and writes the tables of `docs/reference/scoreboard.md`. With
  `just mapping-scoreboard` it compares Brant's maps with those of slam_toolbox, which runs in ROS 2 as a program of its own. It is under the LGPL: never
  read its source, nor link it. With `just driving-scoreboard` it compares how Brant and Nav2, also a program of its own, drive a simulated robot. A Python package on which nothing depends. EKF2 is C++, so it is built in strapdown's `benchmarks/`, never in this workspace.
- `examples/`: config files for `brant fly`, `brant drive`, `brant sail` and `brant doctor compare`.
- `examples/own-navigation/`: a package outside of this workspace that flies on an estimator of its own. It has a lock file of its
  own: when a dependency moves, run `cargo check` there, too.
- `examples/own-block/`: a workspace outside of this one, too, whose `brant` has a block of states of its own. Its `ranging` crate is `no_std`.
- `starter/`: what `just new` copies for a vehicle of one's own, with the build settings that we recommend. It is a
  workspace of its own. Work on it in a copy, or with `just starter`: in here, cargo also reads this repository's
  `.cargo/config.toml`.
- `docs/` and `mkdocs.yml`: the guide, organised into Learn, Guides, Reference and Concepts. Follow
  [CONTRIBUTING-DOCS.md](CONTRIBUTING-DOCS.md) for page types, the page map and figure rules. Generated CLI/config
  references and schemas live under `docs/reference/` (`just docs-gen` regenerates them). Its commands are those of somebody who has installed `brant`, such as
  `brant fly`, and never `cargo run -p brant-cli`. The colours and marks are from Brant's brand kit.
  It quotes the examples between `// --8<-- [start:name]` and `[end:name]`, and their
  output: if one changes, run it again and bring its page up to date.

## Commands

[`just`](https://github.com/casey/just) is the task runner: `cargo install just`, or your system's package. The
[`justfile`](justfile) wraps plain cargo, and `rust-toolchain.toml` pins Rust 1.100. Before pushing, run `just ci`,
which does what CI does on `main`. On a pull request, CI leaves out the long flights (`closed_loop` in `brant`),
so there `just ci` is what finds a flight that got worse before it is merged:

```bash
just fmt          # formatting; `just fmt-fix` applies it
just deny         # licenses, sources, duplicates: `cargo install cargo-deny`
just clippy       # every warning is an error
just test         # with overflow checks, and the doctests
just rustdoc
just docs-check   # regenerate CLI/config reference and fail on drift; `just docs-gen` writes them
just user-guide   # the guide, strictly; `just serve` shows it
just bare-metal   # brant, also with `mavlink`, brant-msgs and brant-drivers for thumbv7em
just no-c         # no dependency may need a C toolchain
just board        # `just chip-test` with the demo missions: here and on an emulated Cortex-M7: needs the same QEMU as `just starter`
just starter      # `starter/` on three targets, and `examples/own-block/`: `apt install qemu-system-arm`
just own-navigation   # the example that uses Brant from outside
just viewer       # format, lint, licenses and tests of viewer/; needs uv
just python       # the same for python/; needs `cargo install cargo-about --features cli`, too. `just licenses` after a change of dependencies
just scoreboard-check   # the same for scoreboard/
just package      # builds each crate as crates.io would get it, and uploads nothing
```

## strapdown

The three strapdown crates have one version, which `Cargo.toml` names exactly. To move to a newer one, change it in all three places,
in the three of `starter/Cargo.toml`, and in the two of `examples/own-block/Cargo.toml`. To try a change to strapdown before it is
merged, give cargo a file with a `[patch.crates-io]` section that names a local
checkout: `cargo --config <file> ...`. Don't commit the `Cargo.lock` that this makes. `viewer/pyproject.toml` pins
strapdown's viewer by a commit.

## Code

- Names are descriptive `snake_case` (types `CamelCase`, constants `SCREAMING_SNAKE_CASE`);
  avoid abbreviations and mathematical symbols.
- Keep functions short and focused on one task.
- Every public item has a doc comment, and a fallible function has an `# Errors` section.
- Library code never panics: no `unwrap`, `expect` or `panic!` outside tests.
- Lints are denied for the whole workspace. If one is wrong here, relax it once in
  `[workspace.lints]` with a reason, never with an `#[allow]` at the call site.
- No GPL, LGPL or AGPL dependencies, dev-dependencies included. MPL-2.0 is the one copyleft license
  allowed, for crates used unmodified. Never add another copyleft license or an exception to deny.toml unless James
  approves it.
- No crate here depends on a closed one.
- Filters belong in `estimate`, general control laws in `regulate`, guidance laws in `orientate`, and navigation and
  vehicle physics in `strapdown`. What depends on the kind of vehicle and flies it is here.

## Commits

Commit subjects are short, imperative and plain. Commit messages carry no attribution lines.

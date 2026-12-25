# Contributing to Brant

Thanks for your interest in Brant. Bug reports, questions and pull requests are all welcome.

- **Something is wrong?** Open a bug report. A panic in library code is always a bug.
- **Something is missing?** Look at the [milestones](https://github.com/jbrodovsky/brant/milestones) first. Before you write
  anything large, or change a public trait, open an issue, so that we can agree on its shape.
- **A security problem?** Follow [SECURITY.md](SECURITY.md), and don't open a public issue.

Filters belong in [`estimate`](https://github.com/jbrodovsky/estimate), general control laws in
[`regulate`](https://github.com/jbrodovsky/regulate), guidance laws in
[`orientate`](https://github.com/jbrodovsky/orientate), and navigation and vehicle physics in
[`strapdown`](https://github.com/jbrodovsky/strapdown-rs). What depends on the kind of vehicle and flies it is here.

## Setup

| Tool | Needed for | Install |
|---|---|---|
| [rustup](https://rustup.rs) | everything | from its site |
| [just](https://github.com/casey/just) | the recipes in the [`justfile`](justfile) | `cargo install just` |
| [cargo-deny](https://github.com/EmbarkStudios/cargo-deny) 0.19 | `just deny`, `just audit` | `cargo install cargo-deny` |
| [uv](https://docs.astral.sh/uv/) | the guide: `just user-guide`, `just serve` | from its site |
| [QEMU](https://www.qemu.org) | `just starter`, on an emulated Cortex-M7 | `apt install qemu-system-arm` |

The first `cargo` command installs the Rust version that [`rust-toolchain.toml`](rust-toolchain.toml) pins. Use that one:
the lints change between versions.

## Before you open a pull request

Run what CI runs:

```bash
just ci
```

The simulated flights in it can take from 5 to 25 minutes, depending on the computer. While you work, test one crate, or
one group of flights:

```bash
cargo test --release -p brant-msgs
cargo test --release -p brant-flight --test closed_loop on_wheels
```

`just` alone lists all recipes.

## Code

[AGENTS.md](AGENTS.md) has the rules, for people as well as for coding agents. In short:

- Library code never panics and has no `unsafe`. What flies is `no_std` and never allocates.
- Every public item has a doc comment, and a fallible function has an `# Errors` section.
- Every warning is an error. A lint is relaxed only in `[workspace.lints]`, with the reason.
- No GPL, LGPL or AGPL dependencies.
- A change to how something flies comes with a test that flies it.
- If the output of an example changes, its page and its figure in `docs/` change with it.

## Pull requests

Keep each one to one change. Say what changed, how you checked it and what it can't do yet. A plot says more than a
paragraph.

Everyone who takes part is expected to follow the [Code of Conduct](CODE_OF_CONDUCT.md).

## License

Unless you explicitly state otherwise, any contribution intentionally submitted for inclusion in the work by you, as defined
in the Apache-2.0 license, shall be dual licensed under the [MIT](LICENSE-MIT) and [Apache-2.0](LICENSE-APACHE) licenses,
without any additional terms or conditions.

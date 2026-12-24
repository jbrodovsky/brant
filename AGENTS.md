# Repository guidelines

Brant is an autopilot on the navigation of [strapdown](https://github.com/jbrodovsky/strapdown-rs/tree/v2). Its design is
still in strapdown's [design document](https://github.com/jbrodovsky/strapdown-rs/blob/v2/docs/superpowers/specs/2026-12-21-strapdown-v2-design.md).

## Layout

- `crates/brant-flight/`: the autopilot, missions and failsafes. `no_std`.
- `crates/brant-msgs/`: the messages between the microcontroller and a computer that plans. `no_std`.
- `crates/brant-cli/`: the `brant` binary with its `fly` and `plan` commands. Logs, plots and replays are from
  `strapdown-cli`.
- `crates/brant-examples/`: the programs that the guide quotes. With `--figure`, each draws its figure into `docs/figures`.
- `examples/`: config files for `brant fly` and `brant plan`.
- `docs/` and `mkdocs.yml`: the guide. It quotes the examples between `// --8<-- [start:name]` and `[end:name]`, and their
  output: if one changes, run it again and bring its page up to date.

## Commands

Plain cargo; `rust-toolchain.toml` pins Rust 1.100. These are what CI runs:

```bash
cargo fmt-check   # cargo fmt --all --check
cargo lint        # cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace --release
cargo docs        # cargo doc --workspace --no-deps
cargo build -p brant-flight -p brant-msgs --target thumbv7em-none-eabihf
cargo deny --locked check   # licenses, sources, duplicates, advisories: `cargo install cargo-deny`
uvx --with-requirements docs/requirements.txt mkdocs build --strict   # the guide
cargo tree --workspace -e normal,build --prefix none   # must list no cc, cmake or bindgen
```

## strapdown

The three strapdown crates are git dependencies, all from one commit, which `Cargo.toml` pins. To move to a newer one,
change `rev` in all three places. To try a change to strapdown before it is merged, give cargo a file with a
`[patch."https://github.com/jbrodovsky/strapdown-rs"]` section that names a local checkout: `cargo --config <file> ...`.
Don't commit the `Cargo.lock` that this makes.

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

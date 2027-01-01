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

[Rust](https://rustup.rs) and a linker are enough to build and test one crate. For all that CI runs, the README lists the
tools, which recipe of the [`justfile`](justfile) needs each, and how to install them:
[Running the full CI locally](README.md#running-the-full-ci-locally).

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

If users will notice the change, add a line under `## [Unreleased]` in [CHANGELOG.md](CHANGELOG.md).

Everyone who takes part is expected to follow the [Code of Conduct](CODE_OF_CONDUCT.md).

## Releasing

The crates, the program and the Python package share one version. The [`Publish`](.github/workflows/publish.yml) workflow releases
them all when a tag such as `v0.1.0` is pushed: the crates to crates.io, the Python package to PyPI, and downloads of the program to
the release on GitHub. What is published can be yanked, but never replaced.

1. In a pull request, set the new version in `Cargo.toml` and in `python/pyproject.toml`, and let the lock files follow. Move the
   entries of `## [Unreleased]` in `CHANGELOG.md` under `## [x.y.z] - date`. `.github/check-release.sh vx.y.z` says whether they agree.
   Every dependency has to be on crates.io, so release `strapdown` first if this needs a newer one.
2. Merge it, and run the `Publish` workflow by hand on `main`. It does everything but the uploads. Try one of its downloads.
3. Create a GitHub release with the new tag. If the `release` environment has a reviewer, approve both uploads in the workflow run.

If an upload fails halfway, run its job again: it leaves out what is there already.

### Once, before the first release

1. On GitHub, under Settings > Environments, make `release`, only for tags `v*`, with yourself as the reviewer.
2. On PyPI, add a pending publisher for `brant`: owner `jbrodovsky`, repository `brant`, workflow `publish.yml`, environment `release`.
3. On crates.io, make a token that may publish new crates and expires soon, and put it into the environment as the secret
   `NEW_CRATES_TOKEN`. Since crates.io takes only five new crates at once and then one every ten minutes, the first upload can take a
   while.
4. After the first release, delete that secret and the token, and add a trusted publisher to each crate on crates.io with the same values
   as on PyPI. Do the same again for a crate that is new in a later release.

## License

Unless you explicitly state otherwise, any contribution intentionally submitted for inclusion in the work by you, as defined
in the Apache-2.0 license, shall be dual licensed under the [MIT](LICENSE-MIT) and [Apache-2.0](LICENSE-APACHE) licenses,
without any additional terms or conditions.

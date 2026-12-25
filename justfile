# The task runner. `just ci` runs every job of .github/workflows/ci.yml; keep the two in sync. The recipes have the same
# names as in strapdown-rs, estimate, regulate and orientate.
#
# Don't export RUSTFLAGS or RUSTDOCFLAGS here, as those do: they would replace the flags in .cargo/config.toml, and one
# of those works around a compiler bug.

# List recipes.
default:
    @just --list

# Every CI job, in order.
ci: fmt deny clippy test rustdoc user-guide bare-metal no-c viewer

# rustfmt: check formatting.
fmt:
    cargo fmt --all --check

# Apply formatting, in viewer/ too (not a CI job; the fix for a failing `fmt`).
fmt-fix:
    cargo fmt --all
    cd viewer && uv run ruff format

# Rules and reasons are in deny.toml. Needs `cargo install cargo-deny`.
# dependencies: no GPL, LGPL or AGPL, crates.io and strapdown-rs as the only sources, one copy of the shared crates.
deny:
    cargo deny --locked check bans licenses sources

# Not in `just ci`: the Audit workflow runs it weekly and when dependencies change.
# Security advisories, yanked versions and unmaintained direct dependencies.
audit:
    cargo deny --locked check advisories

# clippy
clippy:
    cargo clippy --workspace --all-targets -- -D warnings

# The reason for each command is in ci.yml.
# test (unit tests, consistency tests and doctests), with overflow checks
test:
    cargo metadata --locked --format-version 1 > /dev/null
    CARGO_PROFILE_RELEASE_OVERFLOW_CHECKS=true cargo test --workspace --release
    RUSTC_BOOTSTRAP=1 cargo test --doc --workspace

# examples: run every program that the user guide quotes (not a CI job).
examples:
    cargo build --release -p brant-examples --examples
    for file in crates/brant-examples/examples/*.rs; do cargo run --quiet --release -p brant-examples --example "$(basename "$file" .rs)" || exit 1; done

# The figures of `brant fly` (demo_*.svg and fly_*.svg) are copied by hand.
# Redraw the examples' figures in docs/figures (not a CI job). Commit what changes.
figures:
    cargo build --release -p brant-examples --examples
    for file in crates/brant-examples/examples/*.rs; do cargo run --quiet --release -p brant-examples --example "$(basename "$file" .rs)" -- --figure > /dev/null || exit 1; done

# rustdoc
rustdoc:
    cargo doc --workspace --no-deps

# user guide (mkdocs), strict build.
user-guide:
    uvx --with-requirements docs/requirements.txt mkdocs build --strict

# Not a CI job. Opening site/index.html directly doesn't work: the pages link to directories, which only a server turns
# into pages. `just serve 8123` picks another port. The pages quote the examples and configs, so those are watched too.
# Serve the user guide at http://localhost:8000/, rebuilding on save.
serve port="8000":
    uvx --with-requirements docs/requirements.txt mkdocs serve --livereload --dev-addr localhost:{{port}} --watch crates/brant-examples --watch examples

# bare metal (thumbv7em-none-eabihf): any use of std in the no_std crates fails to build.
bare-metal:
    cargo build -p brant-flight -p brant-msgs --target thumbv7em-none-eabihf

# no C toolchain: fails if a dependency builds or binds C code.
no-c:
    #!/usr/bin/env bash
    set -euo pipefail
    tree=$(cargo tree --workspace -e normal,build --prefix none)
    if grep -E '^(cc|cmake|bindgen) ' <<<"$tree"; then
        echo "error: a dependency needs a C toolchain" >&2
        exit 1
    fi

# The tests read logs that the commands here write, so they notice a change of the format.
# viewer: format, lint, licenses and tests of the Python package in viewer/. Needs uv.
viewer:
    cargo run --release -p brant-cli -- fly examples/demo/multirotor.toml
    cargo run --release -p brant-cli -- fly examples/demo/fixed-wing.toml
    cd viewer && uv run --locked ruff format --check
    cd viewer && uv run --locked ruff check
    cd viewer && uv run --locked --with pip-licenses==5.5.0 pip-licenses --allow-only="0BSD;Apache-2.0;Apache-2.0 OR BSD-2-Clause;BSD License;BSD-2-Clause;BSD-3-Clause;BSD-3-Clause AND 0BSD AND MIT AND Zlib AND CC0-1.0;MIT;MIT License;MIT OR Apache-2.0;MIT-CMU;PSF-2.0"
    cd viewer && uv run --locked pytest

# Not a CI job. `just view flight.mcap --follow` shows a log while it is written.
# Show a log in the Rerun viewer.
view *arguments:
    uv run --project viewer brant-view {{arguments}}

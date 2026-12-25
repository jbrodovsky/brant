# The task runner. `just ci` runs every job of .github/workflows/ci.yml; keep the two in sync. The recipes have the same
# names as in strapdown-rs, estimate, regulate and orientate.
#
# Don't export RUSTFLAGS or RUSTDOCFLAGS here, as those do: they would replace the flags in .cargo/config.toml, and one
# of those works around a compiler bug.

# List recipes.
default:
    @just --list

# Every CI job, in order.
ci: fmt deny clippy test rustdoc user-guide bare-metal no-c

# rustfmt: check formatting.
fmt:
    cargo fmt --all --check

# Apply formatting (not a CI job; the fix for a failing `fmt`).
fmt-fix:
    cargo fmt --all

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
    cargo clippy --workspace --all-targets --all-features -- -D warnings

# The reason for each command is in ci.yml.
# test (unit tests, consistency tests and doctests), with overflow checks
test:
    cargo metadata --locked --format-version 1 > /dev/null
    CARGO_PROFILE_RELEASE_OVERFLOW_CHECKS=true cargo test --workspace --all-features --release
    RUSTC_BOOTSTRAP=1 cargo test --doc --workspace --all-features

# examples: run every program that the user guide quotes (not a CI job).
examples:
    cargo build --release -p brant-examples --examples
    for file in crates/brant-examples/examples/*.rs; do cargo run --quiet --release -p brant-examples --example "$(basename "$file" .rs)" || exit 1; done

# The figures of `brant fly` (demo_*.svg, fly_*.svg and *odometry.svg) and of QGroundControl are copied by hand.
# Redraw the examples' figures in docs/figures (not a CI job). Commit what changes.
figures:
    cargo build --release -p brant-examples --examples
    for file in crates/brant-examples/examples/*.rs; do cargo run --quiet --release -p brant-examples --example "$(basename "$file" .rs)" -- --figure > /dev/null || exit 1; done

# rustdoc
rustdoc:
    cargo doc --workspace --all-features --no-deps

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
    cargo build -p brant-flight -p brant-msgs -p brant-mavlink --target thumbv7em-none-eabihf
    cargo build -p brant-blocks --target thumbv7em-none-eabihf
    cargo build -p brant-blocks --all-features --target thumbv7em-none-eabihf

# no C toolchain: fails if a dependency builds or binds C code.
no-c:
    #!/usr/bin/env bash
    set -euo pipefail
    tree=$(cargo tree --workspace -e normal,build --prefix none)
    if grep -E '^(cc|cmake|bindgen) ' <<<"$tree"; then
        echo "error: a dependency needs a C toolchain" >&2
        exit 1
    fi

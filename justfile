# The task runner. `just ci` runs every job of .github/workflows/ci.yml; keep the two in sync. The recipes have the same
# names as in strapdown-rs, estimate, regulate and orientate.
#
# Don't export RUSTFLAGS or RUSTDOCFLAGS here, as those do: they would replace the flags in .cargo/config.toml, and one
# of those works around a compiler bug.

# List recipes.
default:
    @just --list

# Every CI job, in order.
ci: release-scripts fmt deny clippy test rustdoc docs-check user-guide bare-metal no-c board starter own-navigation viewer python scoreboard-check package

# package: builds each crate as crates.io would get it, and uploads nothing.
package:
    cargo publish --workspace --dry-run --locked --allow-dirty
    bash .github/check-packages.sh

# The scripts that publish a release, without publishing anything. Needs python3 and jq.
release-scripts:
    python3 -m unittest discover -s .github/tests

# rustfmt: check formatting.
fmt:
    cargo fmt --all --check

# Apply formatting, in viewer/ and python/ too (not a CI job; the fix for a failing `fmt`).
fmt-fix:
    cargo fmt --all
    cd examples/own-block && cargo fmt
    cd examples/own-navigation && cargo fmt
    cd viewer && uv run ruff format
    cd python && uv run ruff format
    cd scoreboard && uv run ruff format

# Rules and reasons are in deny.toml. Needs `cargo install cargo-deny`.
# dependencies: no GPL, LGPL or AGPL, crates.io as the only source, one copy of the shared crates.
deny:
    cargo deny --locked check bans licenses sources
    cargo deny --locked --manifest-path starter/Cargo.toml --config deny.toml check bans licenses sources
    cargo deny --locked --manifest-path examples/own-block/Cargo.toml --config deny.toml check bans licenses sources
    cargo deny --locked --manifest-path examples/own-navigation/Cargo.toml --config deny.toml check bans licenses sources

# Not in `just ci`: the Audit workflow runs it weekly and when dependencies change.
# Security advisories, yanked versions and unmaintained direct dependencies.
audit:
    cargo deny --locked check advisories
    cargo deny --locked --manifest-path starter/Cargo.toml --config deny.toml check advisories

# clippy
clippy:
    cargo clippy --workspace --all-targets --all-features -- -D warnings

# The reason for each command is in ci.yml.
# test (unit tests, consistency tests and doctests), with overflow checks
test:
    cargo metadata --locked --format-version 1 > /dev/null
    CARGO_PROFILE_RELEASE_OVERFLOW_CHECKS=true cargo test --workspace --all-features --release
    cargo test --release -p brant --test blocks_drawing --test blocks_diagram --test loops
    RUSTC_BOOTSTRAP=1 cargo test --doc --workspace --all-features

# examples: run every program that the user guide quotes (not a CI job).
examples:
    cargo build --release -p brant-examples --examples
    for file in crates/brant-examples/examples/*.rs; do cargo run --quiet --release -p brant-examples --example "$(basename "$file" .rs)" || exit 1; done

# The figures of `brant fly` (demo_*.svg, fly_*.svg and *odometry.svg), of `brant drive` (drive.svg), of `brant sail` (sail.svg) and of QGroundControl
# are copied by hand.
# Redraw the examples' figures in docs/figures (not a CI job). Commit what changes.
figures:
    cargo build --release -p brant-examples --examples
    for file in crates/brant-examples/examples/*.rs; do cargo run --quiet --release -p brant-examples --example "$(basename "$file" .rs)" -- --figure > /dev/null || exit 1; done

# rustdoc
rustdoc:
    cargo doc --workspace --all-features --no-deps

# The pages of the guide that a program writes, so that they can't differ from it. The guide itself needs no Rust:
# commit what this changes. Add each generator as a dependency below.
# Rewrite the generated pages of the guide.
docs-gen: docs-gen-cli docs-gen-config

# Rewrite the CLI reference from clap's command definitions.
docs-gen-cli:
    mkdir -p docs/reference
    cargo run --quiet --locked -p brant-cli -- reference > docs/reference/cli.md.new
    mv docs/reference/cli.md.new docs/reference/cli.md

# Needs a clean tree: what differs from the last commit is what `docs-gen` changed.
# docs-gen, and fail if that changed a page of the guide, or made one: the same as the `docs-gen` job of ci.yml.
docs-check: docs-gen
    git diff --exit-code HEAD -- docs
    test -z "$(git ls-files --others --exclude-standard -- docs)"

# user guide (mkdocs), strict build.
user-guide:
    uvx --with-requirements docs/requirements.txt mkdocs build --strict

# Not a CI job. Opening site/index.html directly doesn't work: the pages link to directories, which only a server turns
# into pages. `just serve 8123` picks another port. The pages quote the examples and configs, so those are watched too.
# Serve the user guide at http://localhost:8000/, rebuilding on save.
serve port="8000":
    uvx --with-requirements docs/requirements.txt mkdocs serve --livereload --dev-addr localhost:{{port}} --watch crates/brant-examples --watch examples --watch starter

# bare metal (thumbv7em-none-eabihf): any use of std in the no_std crates fails to build.
bare-metal:
    cargo build -p brant -p brant-msgs -p brant-drivers --target thumbv7em-none-eabihf
    cargo build -p brant --features board,mavlink,signals --target thumbv7em-none-eabihf
    cargo build -p brant-drivers --features u-blox --target thumbv7em-none-eabihf
    cargo build --release -p brant-board --target thumbv7em-none-eabihf

# Both demo missions, on this computer and on an emulated Cortex-M7, have to give the same bits. Needs `qemu-system-arm`.
# board: fly the demo missions here and on an emulated chip, and fail if one number differs.
board:
    just chip-test examples/demo/multirotor.toml
    just chip-test examples/demo/fixed-wing.toml

# On an emulated Cortex-M7, which needs `qemu-system-arm`, or on a real board with the command that runs a program on it:
# `just chip-test my-flight.toml probe-rs run --chip STM32H743ZITx --semihosting-file mission.bin --semihosting-file answers.bin`.
# Fly a mission in the simulator and again on a chip, and say where the two first differ.
[positional-arguments]
chip-test config *command:
    #!/usr/bin/env bash
    set -euo pipefail
    target=$(cargo metadata --no-deps --format-version 1 | python3 -c 'import json, sys; print(json.load(sys.stdin)["target_directory"])')
    shift
    features=
    if [ $# -eq 0 ]; then features=emulator; fi
    cargo build --release -p brant-board --features "$features" --target thumbv7em-none-eabihf
    cargo run --release -p brant-board -- "{{config}}" --program "$target/thumbv7em-none-eabihf/release/brant-board" -- "$@"

# no C toolchain: fails if a dependency builds or binds C code.
no-c:
    #!/usr/bin/env bash
    set -euo pipefail
    tree=$(cargo tree --workspace --all-features -e normal,build --prefix none)
    tree+=$'\n'$(cargo tree --manifest-path starter/Cargo.toml --workspace --target all -e normal,build --prefix none)
    if grep -E '^(cc|cmake|bindgen) ' <<<"$tree"; then
        echo "error: a dependency needs a C toolchain" >&2
        exit 1
    fi

# Start a vehicle of your own: copies `starter/` to a new folder, outside of this repository. `just new ../my-vehicle`
new folder:
    #!/usr/bin/env bash
    set -euo pipefail
    if [ -e "{{folder}}" ]; then
        echo "error: {{folder}} exists already" >&2
        exit 1
    fi
    mkdir -p "{{folder}}"
    tar -C starter --exclude=./target -cf - . | tar -C "{{folder}}" -xf -
    # The copy finds Brant's crates in this clone.
    # Not with `sed`, for which some characters of a path have a meaning.
    clone="$PWD" awk '
        BEGIN { old = "path = \"../crates/" }
        at = index($0, old) {
            $0 = substr($0, 1, at - 1) "path = \"" ENVIRON["clone"] "/crates/" substr($0, at + length(old))
        }
        { print }
    ' starter/Cargo.toml > "{{folder}}/Cargo.toml"
    echo "{{folder}} is ready. Its README.md says how to go on."

# In a copy, because in here cargo would also read this repository's .cargo/config.toml. Needs `qemu-system-arm`.
# starter: what `just new` makes builds for the desktop, a companion computer and the STM32H7, and flies.
starter:
    #!/usr/bin/env bash
    set -euo pipefail
    folder=$(mktemp -d)
    trap 'rm -rf "$folder"' EXIT
    just new "$folder/vehicle"
    # Keeps what was built for the next time.
    mkdir -p target/starter
    ln -s "$PWD/target/starter" "$folder/vehicle/target"
    cd "$folder/vehicle"
    cargo metadata --locked --format-version 1 > /dev/null
    cargo fmt --all --check
    cargo clippy --workspace --all-targets -- -D warnings
    cargo clippy -p board --target thumbv7em-none-eabihf -- -D warnings
    just fly test emulate board companion
    cd - > /dev/null
    just own-block

# own block: a program outside of this workspace that brings states of its own, and those states for the three targets.
own-block:
    #!/usr/bin/env bash
    set -euo pipefail
    cd examples/own-block
    cargo metadata --locked --format-version 1 > /dev/null
    cargo fmt --all --check
    cargo clippy --workspace --all-targets -- -D warnings
    CARGO_PROFILE_RELEASE_OVERFLOW_CHECKS=true cargo test --workspace --release
    cargo build -p ranging --release --target thumbv7em-none-eabihf
    cargo build -p ranging --release --features config --target aarch64-unknown-linux-musl

# own navigation: the example that uses Brant from outside of this workspace, with an estimator of its own.
own-navigation:
    #!/usr/bin/env bash
    set -euo pipefail
    cd examples/own-navigation
    cargo metadata --locked --format-version 1 > /dev/null
    cargo fmt --check
    cargo clippy --all-targets -- -D warnings
    CARGO_PROFILE_RELEASE_OVERFLOW_CHECKS=true cargo test --release

# The tests read logs that the commands here write, so they notice a change of the format.
# viewer: format, lint, licenses and tests of the Python package in viewer/. Needs uv.
viewer:
    cargo run --release -p brant-cli -- fly examples/demo/multirotor.toml
    cargo run --release -p brant-cli -- fly examples/demo/fixed-wing.toml
    cargo run --release -p brant-cli -- drive --to 7.5,9.5 --to 3,13.5 --output target/demo/drive
    cd viewer && uv run --locked ruff format --check
    cd viewer && uv run --locked ruff check
    cd viewer && uv run --locked --with pip-licenses==5.5.0 pip-licenses --allow-only="0BSD;Apache-2.0;Apache-2.0 OR BSD-2-Clause;BSD License;BSD-2-Clause;BSD-3-Clause;BSD-3-Clause AND 0BSD AND MIT AND Zlib AND CC0-1.0;MIT;MIT License;MIT OR Apache-2.0;MIT-CMU;PSF-2.0"
    cd viewer && uv run --locked pytest

# The package is installed from a wheel, as its users get it.
# Run it when a dependency changes, and commit the result. Needs `cargo install cargo-about --features cli`.
# Write the licenses of the crates in the program into the file that goes into the Python package (not a CI job).
licenses output="python/THIRD-PARTY-LICENSES.txt":
    cargo about generate --locked --fail --all-features -c python/licenses.toml -m crates/brant-cli/Cargo.toml python/licenses.hbs -o "{{output}}"

# python: format, lint, licenses and tests of the Python package in python/. Needs uv and cargo-about.
python:
    #!/usr/bin/env bash
    set -euo pipefail
    folder=$(mktemp -d)
    trap 'rm -rf "$folder"' EXIT
    just licenses "$folder/licenses.txt"
    if ! cmp "$folder/licenses.txt" python/THIRD-PARTY-LICENSES.txt; then
        echo "The crates in the program have changed. Run \`just licenses\` and commit the result." >&2
        exit 1
    fi
    cd python
    uv run --locked ruff format --check
    uv run --locked ruff check
    uv run --locked --with pip-licenses==5.5.0 pip-licenses --allow-only="0BSD;Apache-2.0;Apache-2.0 OR BSD-2-Clause;BSD License;BSD-2-Clause;BSD-3-Clause;BSD-3-Clause AND 0BSD AND MIT AND Zlib AND CC0-1.0;MIT;MIT License;MIT OR Apache-2.0;MIT-CMU;PSF-2.0"
    uv build --wheel --out-dir "$folder"
    uv run --isolated --no-project --with "$(ls "$folder"/*.whl)" --with "pytest>=8" pytest

# Not a CI job. `just view flight.mcap --follow` shows a log while it is written.
# Show a log in the Rerun viewer.
view *arguments:
    uv run --project viewer brant-view {{arguments}}

# scoreboard: format, lint, licenses and tests of the Python package in scoreboard/. It downloads and scores nothing.
scoreboard-check:
    cd scoreboard && uv run --locked ruff format --check
    cd scoreboard && uv run --locked ruff check
    cd scoreboard && uv run --locked --with pip-licenses==5.5.0 pip-licenses --allow-only="0BSD;Apache-2.0;Apache-2.0 OR BSD-2-Clause;BSD License;BSD-2-Clause;BSD-3-Clause;BSD-3-Clause AND 0BSD AND MIT AND Zlib AND CC0-1.0;MIT;MIT License;MIT OR Apache-2.0;MIT-CMU;PSF-2.0"
    cd scoreboard && uv run --locked pytest

# Runs Brant's navigation and PX4's EKF2 on public flight logs, and writes docs/reference/scoreboard.md (not a CI job: it downloads some
# 2 GB and takes an hour or so). Needs a C++ compiler and CMake.
scoreboard:
    cd scoreboard && uv run --locked brant-scoreboard run

# Maps public recordings of a 2D lidar with Brant and with slam_toolbox, and writes docs/reference/mapping-scoreboard.md (not a CI job: it takes
# three hours). Needs ROS 2 with slam_toolbox. Outside of its shell, `--ros` says what starts a command in it.
mapping-scoreboard *ARGS:
    cd scoreboard && uv run --locked brant-scoreboard slam {{ ARGS }}

# Drives a simulated robot from room to room with Brant and with Nav2, and writes docs/reference/driving-scoreboard.md (not a CI job: it takes
# an hour, on a computer that does nothing else). Needs ROS 2 with Nav2. Outside of its shell, `--ros` says what starts a command in it.
driving-scoreboard *ARGS:
    cd scoreboard && uv run --locked brant-scoreboard rooms {{ ARGS }}

# Config references and JSON Schemas, from the config source and its doc comments.
docs-gen-config:
    cargo run --quiet --locked -p brant-cli --features config-reference --example config_reference
    cargo test --quiet --locked -p brant-cli --features config-reference --example config_reference

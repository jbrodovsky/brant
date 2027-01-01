#!/usr/bin/env bash
# Checks that every crate for crates.io has the licenses and the math renderer of the repository, unchanged.
set -euo pipefail
cd "$(dirname "$0")/.."

folders=$(cargo metadata --no-deps --locked --format-version 1 \
  | jq -r '.packages[] | select(.publish != []) | .manifest_path | rtrimstr("/Cargo.toml")')
while read -r folder; do
  for shared in LICENSE-MIT LICENSE-APACHE katex-header.html; do
    cmp "$shared" "$folder/$shared"
  done
done <<<"$folders"
for shared in LICENSE-MIT LICENSE-APACHE; do
  cmp "$shared" "python/$shared"
done

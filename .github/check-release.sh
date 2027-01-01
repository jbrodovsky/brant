#!/usr/bin/env bash
# Fails unless the tag, every crate for crates.io, the Python package and the changelog name the same version.
#
# Usage: check-release.sh v0.1.0
set -euo pipefail
cd "$(dirname "$0")/.."

if [[ $# != 1 || $1 != v[0-9]* ]]; then
  echo "::error::Usage: check-release.sh v<version>"
  exit 1
fi
version=${1#v}
crates=$(cargo metadata --no-deps --locked --format-version 1 \
  | jq -r '.packages[] | select(.publish != []) | "\(.name) \(.version)"')
if [ -z "$crates" ]; then
  echo "::error::Every crate has \`publish = false\`."
  exit 1
fi
if other=$(grep -vE " ${version//./\\.}\$" <<<"$crates"); then
  echo "::error::The tag is $1, but Cargo.toml says: $other"
  exit 1
fi
if ! grep -qFx "version = \"$version\"" python/pyproject.toml; then
  echo "::error::The tag is $1, but python/pyproject.toml has another version."
  exit 1
fi
if ! awk -v heading="## [$version] - " \
  'index($0, heading) == 1 && substr($0, length(heading) + 1) ~ /^[0-9]{4}-[0-9]{2}-[0-9]{2}$/ { found = 1 } END { exit !found }' CHANGELOG.md; then
  echo "::error::CHANGELOG.md has no dated section for $version."
  exit 1
fi

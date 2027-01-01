#!/usr/bin/env bash
# Publishes the crates of the workspace whose version is not on crates.io yet, in the order in which they need each other.
# Arguments go to `cargo publish`: with `--dry-run`, it uploads nothing.
#
# crates.io takes five new crates at once and then one every ten minutes. When it refuses one for that, this waits and goes on.
set -euo pipefail
cd "$(dirname "$0")/.."

wait_s=${WAIT_S:-610}
output=$(mktemp)
index=$(mktemp)
trap 'rm -f "$output" "$index"' EXIT
crates=$(cargo metadata --no-deps --locked --format-version 1 \
  | jq -r '.packages[] | select(.publish != []) | "\(.name) \(.version)"')

# Sets `missing` to the arguments that name these crates.
find_missing() {
  missing=()
  local name version url status published
  while read -r name version; do
    [ -n "$name" ] || continue
    # The path in the index for names of four characters and more, which all of ours have.
    url="https://index.crates.io/${name:0:2}/${name:2:2}/$name"
    status=$(curl --silent --show-error --retry 3 --output "$index" --write-out '%{http_code}' "$url")
    case $status in
      200) ;;
      404) : > "$index" ;;
      *) echo "::error::crates.io answered $status for $name"; exit 1 ;;
    esac
    # Apart from the condition below: an invalid answer must stop the run, and not count as a missing version.
    published=$(jq --slurp --arg version "$version" 'any(.[]; .vers == $version)' "$index")
    if [ "$published" = true ]; then
      echo "$name $version is on crates.io already."
    else
      missing+=(--package "$name")
    fi
  done <<<"$crates"
}

# A round after a wait publishes one crate or more. So these are more rounds than it can need.
for _ in $crates; do
  find_missing
  if [ ${#missing[@]} -eq 0 ]; then
    echo "Nothing is left to publish."
    exit 0
  fi
  # CI has built these packages from the same commit. Without a second build, no code of a dependency runs beside the token.
  if cargo publish --locked --no-verify "${missing[@]}" "$@" 2>&1 | tee "$output"; then
    exit 0
  fi
  if ! grep -qi 'too many requests\|published too many' "$output"; then
    exit 1
  fi
  echo "crates.io takes no more new crates for now. Going on in $wait_s s."
  sleep "$wait_s"
done
echo "::error::Some crates are still missing."
exit 1

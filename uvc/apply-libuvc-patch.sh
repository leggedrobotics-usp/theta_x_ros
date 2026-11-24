#!/bin/bash
set -euo pipefail
src=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo=${1:?Specify the pinned libuvc checkout}
expected=e4c9786064bf120abf054df412c820b8813d27b0
actual=$(git -C "$repo" rev-parse HEAD)
if [[ "$actual" != "$expected" ]]; then
    printf 'THETA libuvc patch requires revision %s, found %s\n' "$expected" "$actual" >&2
    exit 1
fi
git -C "$repo" apply --index --check "$src/libuvc-theta-close.patch"
git -C "$repo" apply --index "$src/libuvc-theta-close.patch"

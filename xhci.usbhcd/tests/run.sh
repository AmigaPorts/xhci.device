#!/bin/sh
# SPDX-License-Identifier: MPL-2.0
set -eu

cd "$(dirname "$0")/.."
temp=$(mktemp -d)
trap 'rm -f "$temp/test"; rmdir "$temp"' EXIT

for source in tests/test_*.c; do
    "${CC:-cc}" -std=c17 -Wall -Wextra -Werror -Iinclude/internal ${CFLAGS:-} "$source" -o "$temp/test"
    if [ -n "${RUNNER:-}" ]; then
        "$RUNNER" "$temp/test"
    else
        "$temp/test"
    fi
done

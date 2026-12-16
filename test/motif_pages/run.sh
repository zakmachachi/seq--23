#!/usr/bin/env bash
set -euo pipefail
motif_test_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
motif_project_dir="$(cd -- "$motif_test_dir/../.." && pwd)"
motif_test_binary="$(mktemp "${TMPDIR:-/tmp}/motif-pages.XXXXXX")"
trap 'rm -f "$motif_test_binary"' EXIT
"${CXX:-c++}" -std=c++17 -Wall -Wextra -fsanitize=address,undefined \
  -I"$motif_project_dir/include" \
  "$motif_test_dir/test.cpp" \
  -o "$motif_test_binary"
"$motif_test_binary"

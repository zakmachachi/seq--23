#!/usr/bin/env bash
set -euo pipefail
micro_test_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
micro_project_dir="$(cd -- "$micro_test_dir/../.." && pwd)"
micro_test_binary="$(mktemp "${TMPDIR:-/tmp}/microtiming.XXXXXX")"
trap 'rm -f "$micro_test_binary"' EXIT
"${CXX:-c++}" -std=c++17 -O1 -Wall -Wextra -fsanitize=address,undefined \
  -fno-sanitize-recover=undefined -I"$micro_project_dir/include" \
  "$micro_test_dir/test.cpp" -o "$micro_test_binary"
"$micro_test_binary"

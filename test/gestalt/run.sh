#!/usr/bin/env bash
# GESTALT on the Kick Seed against the original GESTALT C, bit for bit.
set -euo pipefail
cd "$(dirname "$0")/../.."
T="${TMPDIR:-/tmp}/gestalt_test.$$"; mkdir -p "$T"; trap 'rm -rf "$T"' EXIT
V=daisy-kick/vendor/gestalt
CF="-O2 -w -DPUMP_DT -DPUMP_CEILING -DPC_TEST_PARAMS -Itest/gestalt/stub -I$V"
cc $CF -c $V/rads.c -o "$T/rads.o"
cc $CF -c $V/pump.c -o "$T/pump.o"
cc -O2 -w -I$V -c test/gestalt/tables.c -o "$T/tables.o"
c++ -std=c++17 -O2 -Wall -Wextra -Wno-unused-function -Wno-unused-const-variable -Wno-unused-variable \
    -I$V -Idaisy-kick test/gestalt/bitexact.cpp "$T/rads.o" "$T/pump.o" "$T/tables.o" -o "$T/bitexact"
"$T/bitexact"
# GESTALT inside the kick firmware: it never touches the kick, and the input
# reaches the output through the bus compressor.
c++ -std=c++17 -O2 -w -I daisy-kick/host/stubs test/gestalt/kick_untouched.cpp "$T/tables.o" -o "$T/kick_untouched"
"$T/kick_untouched"

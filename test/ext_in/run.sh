#!/usr/bin/env bash
# EXT IN: the Kick Seed's audio input, ducked by the kick (sidechain
# compressor), in the production audio callback.
set -euo pipefail
cd "$(dirname "$0")/../.."
T="${TMPDIR:-/tmp}/ext_in_test.$$"; mkdir -p "$T"; trap 'rm -rf "$T"' EXIT
c++ -std=c++17 -O2 -w -I daisy-kick/host/stubs test/ext_in/sidechain.cpp -o "$T/sidechain"
"$T/sidechain"

#!/usr/bin/env bash
# The Kick Seed's output handover against a model of the converter's DMA.
set -euo pipefail
cd "$(dirname "$0")/../.."
T="${TMPDIR:-/tmp}/output_handover.$$"; mkdir -p "$T"; trap 'rm -rf "$T"' EXIT
c++ -std=c++17 -O2 -Wall -Wextra test/output_handover/handover.cpp -o "$T/handover"
"$T/handover"

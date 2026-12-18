#!/usr/bin/env bash
# EXT IN: the Kick Seed's audio input, ducked by the kick (sidechain
# compressor), in the production audio callback.
# stutter.cpp covers pad 5's beat repeat on the input.
# highpass.cpp covers the input's 90 Hz high-pass (K5 press).
# sidechain.cpp covers the pathway in the firmware. parked.cpp covers the
# build with the pathway parked (-DKICK_AUDIO_IN=0): the inputs never reach
# the output, and the kick alone is the same sample for sample both ways.
set -euo pipefail
cd "$(dirname "$0")/../.."
T="${TMPDIR:-/tmp}/ext_in_test.$$"; mkdir -p "$T"; trap 'rm -rf "$T"' EXIT
c++ -std=c++17 -O2 -w -I daisy-kick/host/stubs test/ext_in/sidechain.cpp -o "$T/sidechain"
c++ -std=c++17 -O2 -w -I daisy-kick/host/stubs test/ext_in/stutter.cpp -o "$T/stutter"
"$T/stutter"
c++ -std=c++17 -O2 -w -I daisy-kick/host/stubs test/ext_in/highpass.cpp -o "$T/highpass"
"$T/highpass"
"$T/sidechain"
c++ -std=c++17 -O2 -w -DKICK_AUDIO_IN=0 -I daisy-kick/host/stubs test/ext_in/parked.cpp -o "$T/parked"
c++ -std=c++17 -O2 -w -DKICK_AUDIO_IN=1 -I daisy-kick/host/stubs test/ext_in/parked.cpp -o "$T/parked_on"
"$T/parked" "$T/kick_parked.f32"
"$T/parked_on" "$T/kick_on.f32" > /dev/null
if cmp -s "$T/kick_parked.f32" "$T/kick_on.f32"; then
  echo "PASS  parked: the kick alone is the same sample for sample with the pathway parked and on"
else
  echo "FAIL  parked: the kick alone differs between the parked build and the build with the pathway on"; exit 1
fi

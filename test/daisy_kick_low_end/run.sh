#!/usr/bin/env bash
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd -- "$here/../.." && pwd)"
work="$(mktemp -d "${TMPDIR:-/tmp}/daisy-kick-low-end.XXXXXX")"
trap 'rm -rf "$work"' EXIT
# fx_routes.py below checks the audio input pathway's routing, so its
# renderer is built with the pathway on whatever the firmware's default is;
# output_stage.cpp and distortion.cpp do the same.
"${CXX:-c++}" -std=c++17 -O2 -w -fsanitize=address,undefined -DKICK_AUDIO_IN=1 \
  -I "$root/daisy-kick/host/stubs" \
  "$root/daisy-kick/host/kick_host.cpp" -o "$work/render"
"${CXX:-c++}" -std=c++17 -O2 -w -fsanitize=address,undefined \
  -I "$root/daisy-kick/host/stubs" "$here/locked_core.cpp" -o "$work/locked_core"
"$work/locked_core"
"${CXX:-c++}" -std=c++17 -O2 -w -fsanitize=address,undefined \
  -I "$root/daisy-kick/host/stubs" "$here/sweep.cpp" -o "$work/sweep"
"$work/sweep"
# Output stage and aliasing: long renders (~1 h of audio), so no sanitizers.
"${CXX:-c++}" -std=c++17 -O2 -w \
  -I "$root/daisy-kick/host/stubs" "$here/output_stage.cpp" -o "$work/output_stage"
"$work/output_stage"
"${CXX:-c++}" -std=c++17 -O2 -w \
  -I "$root/daisy-kick/host/stubs" "$here/distortion.cpp" -o "$work/distortion"
"$work/distortion" > "$work/distortion.txt" || { cat "$work/distortion.txt"; exit 1; }
tail -1 "$work/distortion.txt"
"${CXX:-c++}" -std=c++17 -O2 -w \
  -I "$root/daisy-kick/host/stubs" "$here/layering.cpp" -o "$work/layering"
"$work/layering" > "$work/layering.txt" || { cat "$work/layering.txt"; exit 1; }
tail -1 "$work/layering.txt"
"${CXX:-c++}" -std=c++17 -O2 -w \
  -I "$root/daisy-kick/host/stubs" "$here/return_bank.cpp" -o "$work/return_bank"
"$work/return_bank" > "$work/return_bank.txt" || { cat "$work/return_bank.txt"; exit 1; }
tail -1 "$work/return_bank.txt"
"${CXX:-c++}" -std=c++17 -O2 -w \
  -I "$root/daisy-kick/host/stubs" "$here/bpf_glide.cpp" -o "$work/bpf_glide"
"$work/bpf_glide"
"${CXX:-c++}" -std=c++17 -O2 -w \
  -I "$root/daisy-kick/host/stubs" "$here/tube_low.cpp" -o "$work/tube_low"
"$work/tube_low"
"${CXX:-c++}" -std=c++17 -O2 -w -fsanitize=address,undefined \
  -I "$root/daisy-kick/host/stubs" "$here/reliability.cpp" -o "$work/reliability"
"$work/reliability"
"${CXX:-c++}" -std=c++17 -O2 -w -fsanitize=address,undefined \
  -I "$root/daisy-kick/host/stubs" "$here/bass_shelf.cpp" -o "$work/bass_shelf"
"$work/bass_shelf" > "$work/shelf.csv"
"${CXX:-c++}" -std=c++17 -O2 -w -fsanitize=address,undefined \
  -I "$root/daisy-kick/host/stubs" "$here/reverb.cpp" -o "$work/reverb"
"$work/reverb"
"${CXX:-c++}" -std=c++17 -O2 -w -fsanitize=address,undefined \
  -I "$root/daisy-kick/host/stubs" "$here/euro.cpp" -o "$work/euro"
"$work/euro"
"${CXX:-c++}" -std=c++17 -O2 -fsanitize=address,undefined "$here/erosion.cpp" -o "$work/erosion"
"$work/erosion"
"${CXX:-c++}" -std=c++17 -O2 -w -fsanitize=address,undefined \
  -I "$root/daisy-kick/host/stubs" "$here/fx_menu.cpp" -o "$work/fx_menu"
"$work/fx_menu"
python3 "$here/fx_routes.py" "$work/render" "$work"
# check.py asserts the retired multi-lane/sub-shelf/hard-gate topology. Keep it
# as a historical comparison only; raw-909 voice, retrigger, external routing,
# and gain behavior are covered by locked_core.cpp, reliability,
# and fx_routes.py above.

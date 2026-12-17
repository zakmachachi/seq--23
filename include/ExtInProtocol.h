#pragma once
// EXT IN: the Kick Seed's audio input, ducked by the kick.
//
// The input goes through a sidechain compressor whose detector hears only
// the kick: each kick turns the input down and it comes back afterwards. The
// kick itself is not processed. Input and kick are then mixed to the outputs.
//
// SEQ-23 sends these on the Kick Seed's MIDI channel from channel 7's EXT IN
// mode. At power-on the compressor is off and the input passes at unity.
#include <math.h>
#include <stdint.h>

namespace extin {

enum : uint8_t {
    ENABLE  = 11,  // 0..63 off, 64..127 on
    DEPTH   = 12,  // threshold on the kick: 0 = 0 dBFS (never ducks) .. 127 = -48 dBFS
    RATIO   = 13,  // 0 = 1.5:1 .. 126 = 20:1, 127 = the kick shuts the input (limit)
    ATTACK  = 14,  // 0 = 0.5 ms .. 127 = 50 ms
    RELEASE = 15,  // 0 = 20 ms .. 127 = 1 s
    LEVEL   = 16,  // input volume: 0 = muted, 100 = 0 dB, 127 = +10.8 dB
};

constexpr uint8_t DEFAULT_DEPTH   = 64;   // -24 dBFS
constexpr uint8_t DEFAULT_RATIO   = 48;   // 4:1
constexpr uint8_t DEFAULT_ATTACK  = 38;   // 2 ms
constexpr uint8_t DEFAULT_RELEASE = 65;   // 150 ms
constexpr uint8_t DEFAULT_LEVEL   = 100;  // 0 dB

inline float ThresholdDb(int v) { return -48.0f * float(v) / 127.0f; }
// The ratio as n:1; 127 has none (returns 0): above the threshold the input
// falls 1 dB for every dB of kick.
inline float Ratio(int v) { return v >= 127 ? 0.0f : 1.5f * powf(20.0f / 1.5f, float(v) / 126.0f); }
// 1 - 1/ratio: dB of gain reduction per dB of kick over the threshold.
inline float Slope(int v) { return v >= 127 ? 1.0f : 1.0f - 1.0f / Ratio(v); }
inline float AttackMs(int v) { return 0.5f * powf(100.0f, float(v) / 127.0f); }
inline float ReleaseMs(int v) { return 20.0f * powf(50.0f, float(v) / 127.0f); }
// Input volume in dB; 0 is muted (returns -200).
inline float LevelDb(int v) { return v <= 0 ? -200.0f : (float(v) - 100.0f) * 0.4f; }

}  // namespace extin

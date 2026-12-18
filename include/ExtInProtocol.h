#pragma once
// EXT IN: the Kick Seed's audio input, ducked by the kick.
//
// The input goes through a sidechain compressor whose detector hears only
// the kick: each kick turns the input down and it comes back afterwards. The
// kick itself is not processed. Input and kick are then mixed to the outputs.
//
// The detector hears the kick through a high-pass (SC HPF), so the punch
// ducks the input and the sub underneath it does not. AUTO puts the high-pass
// a fixed distance above the note the kick is playing.
//
// SEQ-23 sends these on the Kick Seed's MIDI channel from channel 7's EXT IN
// mode. At power-on the compressor is off, the input's high-pass is off and
// the input passes at unity.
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
    SC_HPF  = 17,  // the detector's high-pass: 0 = AUTO, 1 = 40 Hz .. 127 = 2 kHz
    ROUTE   = 18,  // 0..31 idle, 32..95 in use, 96..127 bypass (see below)
    HPF     = 19,  // 0..63 off, 64..127 on: the input's own high-pass (see below)
};

// HPF: a 90 Hz, 48 dB per octave high-pass on the audio input, the first
// thing in its chain (before pad 5's stutter, the PUMP and the compressor),
// so it is heard on every route. Off, it is not in the path and does not run.
constexpr float HPF_HZ = 90.0f;

// ROUTE: what stands between the inputs and the mix.
//   idle    (the Seed's power-on state, and SEQ-23 outside EXT IN) the input
//           gate is in the path: it keeps the pickup of an unplugged socket
//           out, and shuts on anything quieter than -46 dBFS.
//   in use  (SEQ-23 with channel 7 in EXT IN) no gate: a source plays at any
//           level. Then the PUMP, the compressor and IN LEVEL.
//   bypass  the two inputs go to the mix as they are, sample for sample: no
//           gate, no PUMP, no compressor, no IN LEVEL, and none of them runs.
constexpr uint8_t ROUTE_IDLE = 0, ROUTE_IN_USE = 64, ROUTE_BYPASS = 127;
inline int Route(int v) { return v < 32 ? 0 : (v < 96 ? 1 : 2); }

constexpr uint8_t DEFAULT_DEPTH   = 64;   // -24 dBFS
constexpr uint8_t DEFAULT_RATIO   = 48;   // 4:1
constexpr uint8_t DEFAULT_ATTACK  = 38;   // 2 ms
constexpr uint8_t DEFAULT_RELEASE = 65;   // 150 ms
constexpr uint8_t DEFAULT_LEVEL   = 100;  // 0 dB
constexpr uint8_t DEFAULT_SC_HPF  = 0;    // AUTO
// AUTO: the high-pass sits this many times above the kick's note, kept
// between the two limits (the kick's notes run from 24 to 120 Hz).
constexpr float SC_HPF_AUTO_RATIO = 3.0f;
constexpr float SC_HPF_AUTO_MIN_HZ = 90.0f, SC_HPF_AUTO_MAX_HZ = 400.0f;

inline float ThresholdDb(int v) { return -48.0f * float(v) / 127.0f; }
// The ratio as n:1; 127 has none (returns 0): above the threshold the input
// falls 1 dB for every dB of kick.
inline float Ratio(int v) { return v >= 127 ? 0.0f : 1.5f * powf(20.0f / 1.5f, float(v) / 126.0f); }
// 1 - 1/ratio: dB of gain reduction per dB of kick over the threshold.
inline float Slope(int v) { return v >= 127 ? 1.0f : 1.0f - 1.0f / Ratio(v); }
inline float AttackMs(int v) { return 0.5f * powf(100.0f, float(v) / 127.0f); }
inline float ReleaseMs(int v) { return 20.0f * powf(50.0f, float(v) / 127.0f); }
// The detector's high-pass in Hz; 0 is AUTO (returns 0).
inline float ScHpfHz(int v) { return v <= 0 ? 0.0f : 40.0f * powf(50.0f, float(v - 1) / 126.0f); }
inline float ScHpfAutoHz(float kick_hz)
{
    const float hz = kick_hz * SC_HPF_AUTO_RATIO;
    return hz < SC_HPF_AUTO_MIN_HZ ? SC_HPF_AUTO_MIN_HZ : (hz > SC_HPF_AUTO_MAX_HZ ? SC_HPF_AUTO_MAX_HZ : hz);
}
// Input volume in dB; 0 is muted (returns -200).
inline float LevelDb(int v) { return v <= 0 ? -200.0f : (float(v) - 100.0f) * 0.4f; }

}  // namespace extin

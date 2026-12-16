/* SPDX-License-Identifier: GPL-2.0-or-later
 * GESTALT on the Kick Seed's audio input: the SEQ-23 / Seed protocol.
 *
 * GESTALT (RADS wave table destruction into the PUMP compressor) is by Robbie,
 * https://github.com/ClaidArremer/digitakt-gestalt (GPL-2.0-or-later). The
 * knob values here are the ones its Digitakt pages edit; the rate table and
 * the family names are from that package.
 *
 * All on the kick MIDI channel (15). TABLE is 0 (OFF) or 1..512 (table
 * 0..511), sent as TABLE_HI then TABLE_LO: the Seed applies it on TABLE_LO.
 */
#pragma once
#include <stdint.h>

namespace gestalt {

enum Cc : uint8_t {
    TABLE_HI = 11,  // table >> 7 (0..4)
    TABLE_LO = 12,  // table & 127; applies the pair
    DRIVE    = 13,  // 0..127, -12 .. +51.5 dB in half dBs (24 = 0 dB)
    SRR      = 14,  // 0..127, 200 Hz .. 48 kHz (127 = off)
    MIX      = 15,  // 0..127, RADS dry / wet
    COMP     = 16,  // 0 = OFF, 1..127
    REL      = 17,  // 0..127: PUMP (fast) .. GLUE .. LEVEL (slow)
    WARM     = 18,  // 0 = OFF, 1..127
    OUT      = 19   // 0..127, -32 .. +6 dB (64 = 0 dB)
};

constexpr uint16_t TABLE_OFF = 0, TABLE_MAX = 512;   // 1..512 = table 0..511
constexpr uint8_t FAMILY_SIZE = 16, FAMILY_COUNT = 32;

// Everything off: the audio input passes untouched until a knob is turned.
constexpr uint16_t DEFAULT_TABLE = TABLE_OFF;
constexpr uint8_t DEFAULT_DRIVE = 24, DEFAULT_SRR = 127, DEFAULT_MIX = 127;
constexpr uint8_t DEFAULT_COMP = 0, DEFAULT_REL = 64, DEFAULT_WARM = 0, DEFAULT_OUT = 64;

// DRIVE in tenths of a dB.
constexpr int DriveDb10(uint8_t v) { return -120 + 5 * int(v > 127 ? 127 : v); }

// OUT in tenths of a dB: half a dB a step below 64, 6 dB over the 63 above.
constexpr int OutDb10(uint8_t v) {
    return v <= 64 ? (int(v) - 64) * 5 : ((int(v > 127 ? 127 : v) - 64) * 60 + 31) / 63;
}

// SRR's rate in Hz (127: 48000, shown as OFF).
inline uint32_t SrrHz(uint8_t v) {
    static const uint16_t hz10[128] = {
        20, 21, 23, 24, 26, 28, 29, 31, 33, 36, 38, 41, 43, 46, 49, 53,
        56, 60, 64, 68, 72, 77, 82, 88, 94, 100, 105, 110, 115, 120, 126, 132,
        138, 145, 152, 159, 166, 174, 182, 191, 200, 209, 219, 230, 241, 252, 264, 276,
        289, 303, 317, 332, 348, 365, 382, 400, 417, 434, 452, 471, 490, 511, 532, 554,
        577, 601, 626, 652, 680, 708, 737, 768, 800, 827, 856, 885, 916, 947, 980, 1013,
        1048, 1084, 1122, 1160, 1200, 1232, 1264, 1298, 1332, 1368, 1404, 1441, 1479, 1518, 1559, 1600,
        1644, 1689, 1735, 1783, 1832, 1882, 1933, 1986, 2041, 2097, 2154, 2213, 2274, 2336, 2400, 2500,
        2604, 2712, 2825, 2943, 3065, 3193, 3326, 3464, 3608, 3758, 3915, 4078, 4247, 4424, 4608, 4800,
    };
    return uint32_t(hz10[v & 127]) * 10u;
}

// The family of table value 1..512 (0..31), and its name.
constexpr uint8_t Family(uint16_t table) { return table ? uint8_t(((table - 1) / FAMILY_SIZE) % FAMILY_COUNT) : 0; }
inline const char* FamilyName(uint8_t family) {
    static const char* const names[FAMILY_COUNT] = {
        "WARM", "SINE FOLD", "TRI FOLD", "LOPSIDED", "CLIP", "STAIRS", "HARMONICS", "WRAP",
        "RECTIFY", "CROSSOVER", "RIPPLE", "EXPAND", "DOUBLE FOLD", "PULSE", "BELLS", "CHIRP",
        "XOR", "AND", "GRAY", "BIT REVERSE", "DRIFT", "JUMBLE", "SHATTER", "HOLES",
        "SKEW WRAP", "ARCHES", "INTERLEAVE", "SINC", "PARTIALS", "FRACTAL", "LEAN", "NOISE",
    };
    return names[family % FAMILY_COUNT];
}

// TABLE as GESTALT shows it: "OFF", "00".."FF" (tables 0..255), "00.".."FF." (256..511).
inline void TableLabel(uint16_t table, char out[4]) {
    if (table == TABLE_OFF || table > TABLE_MAX) { out[0] = 'O'; out[1] = 'F'; out[2] = 'F'; out[3] = 0; return; }
    const uint16_t t = uint16_t(table - 1);
    static const char hex[] = "0123456789ABCDEF";
    out[0] = hex[(t >> 4) & 15]; out[1] = hex[t & 15]; out[2] = t >= 256 ? '.' : 0; out[3] = 0;
}

// REL's three regions, as the page names them.
inline const char* RelName(uint8_t v) { return v < 43 ? "PUMP" : v < 85 ? "GLUE" : "LEVEL"; }

}  // namespace gestalt

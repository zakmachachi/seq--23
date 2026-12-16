// GESTALT on the Kick Seed (daisy-kick/effects/Gestalt.h, a sample at a time,
// mono) against the original C (vendor/gestalt/rads.c and pump.c, 32-frame
// stereo blocks, the same signal on both channels): every output sample must
// be the same integer. Also: the packed tables unpack to the original tables.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>
extern "C" {
#include "rads_pack.h"
extern int digirads_tbl, digirads_gan, digirads_srt, digirads_mix, digirads_active;
extern int digipump_on, digipump_squash, digipump_pump, digipump_warm, digipump_out, digipump_rat;
void digipump_render(int32_t* pair);
void digipump_owner_sync(void);
const unsigned char* gestalt_raw_tables(void);
}
#define GESTALT_WITH_PACKED_TABLES
#include "effects/GestaltTables.h"
#include "effects/Gestalt.h"

static uint32_t rng = 0x1234567u;
static uint32_t Rnd() { rng = rng * 1664525u + 1013904223u; return rng >> 8; }

struct Settings { int table, drive, srr, mix, comp, rel, warm, out; };

// As GESTALT's page hands its settings to the original engine.
static void ApplyOriginal(const Settings& s)
{
    digipump_on = s.comp > 0;
    if(s.comp > 0) digipump_squash = s.comp;
    digipump_rat = 0;
    digirads_active = s.table > 0;
    if(s.table > 0) digirads_tbl = s.table - 1;
    digirads_gan = s.drive; digirads_srt = s.srr; digirads_mix = s.mix;
    digipump_pump = 127 - s.rel; digipump_warm = s.warm; digipump_out = s.out;
}
static void ApplyPort(gestalt::Engine& e, const Settings& s)
{
    e.table = s.table; e.drive = s.drive; e.srr = s.srr; e.mix = s.mix;
    e.comp = s.comp; e.rel = s.rel; e.warm = s.warm; e.out = s.out;
}

int main()
{
    int fail = 0;
    // 1. the packed tables
    const unsigned char* raw = gestalt_raw_tables();
    static uint8_t unpacked[512 * 256];
    for(int t = 0; t < 512; t++) gestalt::UnpackTable(t, unpacked + t * 256);
    const bool same = !memcmp(unpacked, raw, sizeof unpacked);
    printf("%s  the 512 packed tables unpack to the original tables (checksum %08x)\n",
           same ? "PASS" : "FAIL", gestalt::TablesChecksum(unpacked, sizeof unpacked));
    fail |= !same;

    // the header check the firmware does at boot
    {
        static uint8_t image[sizeof(gestalt::TablesHeader) + 512 * 256];
        gestalt::TablesHeader h = {gestalt::TABLES_MAGIC_A, gestalt::TABLES_MAGIC_B, gestalt::TABLES_BYTES,
                                   gestalt::TablesChecksum(unpacked, sizeof unpacked)};
        memcpy(image, &h, sizeof h); memcpy(image + sizeof h, unpacked, sizeof unpacked);
        bool ok = gestalt::FindTables(image) == image + sizeof h;
        image[sizeof h + 70000] ^= 1;
        ok = ok && gestalt::FindTables(image) == nullptr;
        memset(image, 0xff, sizeof image);
        ok = ok && gestalt::FindTables(image) == nullptr;
        printf("%s  the boot check takes a good image and refuses a damaged or an erased one\n", ok ? "PASS" : "FAIL");
        fail |= !ok;
    }

    // 2. the port against the original
    static gestalt::Engine port;
    port.SetTables(unpacked);
    Settings s = {0, 24, 127, 127, 0, 64, 0, 64};
    ApplyOriginal(s); ApplyPort(port, s);
    const int blocks = 400000;          // 267 s of audio
    long long mismatches = 0, first = -1, processed = 0, changed = 0;
    int peak = 0, modes[5] = {0, 0, 0, 0, 0};
    double phase = 0, freq = 110;
    int source = 0, amp = 1 << 21;
    for(int b = 0; b < blocks; b++)
    {
        if(b % 40 == 0)
        {
            const unsigned r = Rnd() % 100;
            if(r < 22) s.table = Rnd() % 4 == 0 ? 0 : 1 + int(Rnd() % 512);
            else if(r < 34) s.drive = int(Rnd() % 128);
            else if(r < 44) s.srr = Rnd() % 3 ? int(Rnd() % 128) : 127;
            else if(r < 54) s.mix = Rnd() % 4 ? int(Rnd() % 128) : (Rnd() % 2 ? 127 : 0);
            else if(r < 66) s.comp = Rnd() % 3 ? int(Rnd() % 128) : 0;
            else if(r < 74) s.rel = int(Rnd() % 128);
            else if(r < 84) s.warm = Rnd() % 2 ? int(Rnd() % 128) : 0;
            else if(r < 92) s.out = Rnd() % 3 ? int(Rnd() % 128) : 64;
            else if(r < 96) { source = int(Rnd() % 4); freq = 30 + Rnd() % 4000; }
            else amp = 1 << (10 + Rnd() % 14);
            if(b % 4000 == 0) s = {0, 24, 127, 127, 0, 64, 0, 64};      // everything off for a while
            ApplyOriginal(s); ApplyPort(port, s);
        }
        if(b % 3 == 0) { digipump_owner_sync(); port.Sync(); }           // the UI task, every 2 ms
        int32_t pair[64]; int in[32];
        for(int i = 0; i < 32; i++)
        {
            int v;
            phase += freq / 48000.0; phase -= floor(phase);
            if(source == 0) v = int(sin(phase * 6.283185307179586) * amp);
            else if(source == 1) v = int((int32_t(Rnd() << 8) >> 8) * double(amp) / 8388608.0);
            else if(source == 2) v = (b / 200) % 2 ? 0 : int((phase * 2 - 1) * amp);    // bursts and silence
            else v = int(sin(phase * 6.283185307179586) * amp * 3.9);                    // over full scale
            v = v > 8388607 ? 8388607 : v < -8388607 ? -8388607 : v;
            in[i] = v; pair[2 * i] = pair[2 * i + 1] = int32_t(uint32_t(v) << 8);
        }
        digipump_render(pair);
        for(int i = 0; i < 32; i++)
        {
            const float y = port.Process(float(in[i]) * (1.f / 8388608.f));
            const int mine = int(lrintf(y * 8388608.f)), theirs = pair[2 * i] >> 8;
            if(mine != theirs) { if(first < 0) first = processed; mismatches++; }
            if(pair[2 * i] != pair[2 * i + 1]) { mismatches++; }
            if(theirs != in[i]) { changed++; if(abs(theirs) > peak) peak = abs(theirs); }
            processed++;
        }
        modes[(s.table > 0) + 2 * (s.comp > 0)]++; if(s.warm && s.comp) modes[4]++;
    }
    printf("%s  %lld samples through the original and the port: %lld differ%s\n", mismatches ? "FAIL" : "PASS",
           processed, mismatches, mismatches ? "" : " (every output sample is the same integer)");
    if(first >= 0) printf("      first difference at sample %lld (block %lld)\n", first, first / 32);
    printf("      blocks with both off %d, RADS only %d, PUMP only %d, both %d, WARM on %d; %lld samples changed by the effect; peak %.4f\n",
           modes[0], modes[1], modes[2], modes[3], modes[4], changed, peak / 8388608.0);
    fail |= mismatches != 0;
    const bool held = peak <= 0x740000;
    printf("%s  no sample the effect changed passes its ceiling (0.9063), with the input up to 3.9x full scale\n", held ? "PASS" : "FAIL");
    fail |= !held;

    // 3. everything off: the sample comes back untouched (not even rounded to 24 bits)
    {
        static gestalt::Engine off;
        off.SetTables(unpacked);
        bool exact = true;
        for(int i = 0; i < 48000; i++)
        {
            if(i % 64 == 0) off.Sync();
            const float x = sinf(i * .01f) * .7f + 1e-9f * float(i % 7);
            exact = exact && off.Process(x) == x;
        }
        printf("%s  TABLE OFF, COMP OFF, OUT 0 dB: the input comes back bit for bit\n", exact ? "PASS" : "FAIL");
        fail |= !exact;
    }
    // 4. no tables on the Seed: TABLE does nothing, PUMP still works
    {
        static gestalt::Engine bare;
        bare.table = 300; bool exact = true, pumped = false;
        for(int i = 0; i < 48000; i++)
        {
            if(i % 64 == 0) bare.Sync();
            const float x = sinf(i * .02f) * .5f;
            exact = exact && bare.Process(x) == x;
        }
        bare.comp = 100;
        for(int i = 0; i < 48000; i++)
        {
            if(i % 64 == 0) bare.Sync();
            const float x = sinf(i * .02f) * .5f;
            pumped = pumped || fabsf(bare.Process(x) - x) > .01f;
        }
        printf("%s  without tables TABLE does nothing and PUMP still works\n", exact && pumped ? "PASS" : "FAIL");
        fail |= !(exact && pumped);
    }
    return fail;
}

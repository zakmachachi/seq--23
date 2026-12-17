// Kick output stage: full-scale clip, bus compressor, level calibration, latency.
//
// Everything except the compressor's static curve runs through the
// production audio callback in the hardware's 2-sample blocks, set up with
// real MIDI CCs.
//   1. Ceiling: a grid of WAVE x character model x BPF x compressor x line
//      gain x dub echo x EXT IN (passthrough and EXT KICK, full-scale sines),
//      note / SHAPE / DECAY cycled, hits retriggered at 185 BPM. There is no
//      limiter: the output is finite and never passes 1.0 because it is
//      clipped there, and the test reports how many settings clip.
//   2. Compressor: static curve 4:1 with a soft knee, a 15 ms attack that lets
//      the strike through, exact bypass when off or at amount 0, no zipper
//      when the amount moves or it is switched.
//   3. Calibration: the default kick at CC53 = 64 peaks near -9 dBFS (the
//      oscillator is 6 dB down, KICK_OSCILLATOR_LEVEL) and does not clip.
//   4. Latency: the end of the chain adds no delay whatever the gain, the
//      compressor none, each character model the same delay at any amount,
//      and the kick's onset does not move with line gain or compressor.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
#include <string>
#include <algorithm>
#include "../../include/KickShapeModel.h"
// The audio input pathway is parked in the firmware (KICK_AUDIO_IN 0); this
// test covers it, so it builds the firmware with the pathway on.
#define KICK_AUDIO_IN 1
#define main firmware_main
#include "../../daisy-kick/midi_oled_monitor.cpp"
#undef main
namespace daisy { uint32_t System::now_ms = 0; }
static GPIO_TypeDef gpio_storage{};
static USART_TypeDef uart_storage{};
GPIO_TypeDef* GPIOC = &gpio_storage;
USART_TypeDef* USART3 = &uart_storage;

static const double kRate = 48000.0, kPi = 3.14159265358979323846;
static int failures = 0;
#define CHECK(cond, ...) do{ if(!(cond)){ ++failures; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } }while(0)
static double Db(double x){ return 20.0 * log10(std::max(x, 1e-30)); }

// ------------------------------------------------------------- rendering
static double g_tone_hz = 0, g_tone_level = 0; static uint64_t g_samples = 0;
// Which input carries the tone: 1, 2, or 3 for both. The firmware sums the two to mono.
static int g_tone_inputs = 1;
static void Midi(int a, int b, int c){ ProcessMidiByte(a); ProcessMidiByte(b); ProcessMidiByte(c); }
static void CC(uint8_t key, int v){ Midi(0xb0 | MIDI_CHANNEL_KICK, key, std::max(0, std::min(127, v))); }
static void NoteOn(int note){ CC(CC_KICK_TAIL_PITCH, 64); Midi(0x90 | MIDI_CHANNEL_KICK, note, 100); }
static void NoteOff(int note){ Midi(0x80 | MIDI_CHANNEL_KICK, note, 0); }
static void Render(std::vector<float>& bus, size_t samples)
{
    float input[2], silence[2] = {0, 0}, left[2], right[2]; float* out[2] = {left, right};
    const float* in[2] = {(g_tone_inputs & 1) ? input : silence, (g_tone_inputs & 2) ? input : silence};
    for(size_t done = 0; done < samples; done += 2)
    {
        for(int i=0;i<2;++i) input[i] = (float)(g_tone_level * sin(2*kPi*g_tone_hz*(double)(g_samples+i)/kRate));
        hw.callback(in, out, 2);
        for(int i=0;i<2;++i){ bus.push_back(left[i]); if(!(left[i] == right[i])) { ++failures; } }
        g_samples += 2;
        daisy::System::now_ms = (uint32_t)(g_samples * 1000ull / 48000ull);
    }
}
static void Boot()
{
    try{ firmware_main(); }catch(const daisy::HostAudioStarted&){}
    kick_trigger_pending = false;
    perf_quarter_note_ms = 60000.f / 185.f;
    g_tone_hz = g_tone_level = 0; g_tone_inputs = 1;
}
static int CcForHz(float hz){ int best=0; for(int c=0;c<128;++c) if(fabsf(kickdaisy::bpfHz((uint8_t)c)-hz) < fabsf(kickdaisy::bpfHz((uint8_t)best)-hz)) best=c; return best; }
static double Peak(const std::vector<float>& v, size_t from = 0, size_t to = ~size_t(0))
{
    double p = 0; for(size_t i = from; i < std::min(to, v.size()); ++i) p = std::max(p, (double)fabsf(v[i])); return p;
}
static double Rms(const std::vector<float>& v, size_t from, size_t n)
{
    double s = 0; for(size_t i = from; i < from + n && i < v.size(); ++i) s += (double)v[i]*v[i]; return sqrt(s / n);
}

// ===================================================== 1. DAC ceiling grid
static void CeilingGrid()
{
    const int waves[] = {0, 64, 127};
    const int models[] = {-1, 0, 1, 2};          // off, Mackie, Tube, RAT (all at 127)
    const int lines[] = {64, 100, 127};          // 0, +12, +21 dB
    const int notes[] = {24, 31, 36, 41, 46, 53};
    const int shapes[] = {0, 64, 127};
    const int decays[] = {0, 64, 127};
    struct Ext { int kind; double hz; };           // 0 none, 1 passthrough, 2 EXT KICK
    const Ext exts[] = {{0, 0}, {1, 60}, {1, 1000}, {2, 60}, {2, 9000}};
    const size_t hit = (size_t)(kRate * 60.0 / 185.0 / 4.0) / 2 * 2;   // 16ths at 185 BPM
    size_t configs = 0, clipping_configs = 0, clipping_kick_only = 0, kick_only = 0; uint64_t clipped = 0, samples = 0;
    double worst = 0; std::string worst_name;
    for(int wi = 0; wi < 3; ++wi) for(int mi = 0; mi < 4; ++mi) for(int bpf = 0; bpf < 2; ++bpf)
    for(int comp = 0; comp < 2; ++comp) for(int li = 0; li < 3; ++li) for(int dub = 0; dub < 2; ++dub)
    for(int ei = 0; ei < 5; ++ei)
    {
        const int note = notes[configs % 6], shape = shapes[(configs / 6) % 3], decay = decays[(configs / 18) % 3];
        Boot();
        const Ext ext = exts[ei];
        CC(CC_MIX_EXT_KICK_MODE, ext.kind == 2 ? 127 : 0);
        CC(CC_CHARACTER_MODEL, models[mi] == 1 ? 127 : models[mi] == 2 ? 64 : 0);
        CC(CC_MACKIE_AMOUNT, models[mi] == 0 ? 127 : 0);
        CC(CC_TUBE_AMOUNT, models[mi] == 1 ? 127 : 0);
        CC(CC_RAT_AMOUNT, models[mi] == 2 ? 127 : 0);
        const int band = CcForHz(std::max(85.f, MidiNoteToFrequency((uint8_t)note)));
        CC(CC_BPF_LAYER1_FREQUENCY, band); CC(CC_BPF_LAYER2_FREQUENCY, band); CC(CC_BPF_LAYER3_FREQUENCY, band);
        CC(CC_BPF_LAYER_COUNT, bpf ? 127 : 0); CC(CC_BPF_RETURN_MIX, bpf ? 127 : 64);
        CC(CC_MIX_LINE_GAIN, lines[li]);
        CC(CC_KICK_COMP_AMOUNT, comp ? 127 : 0); CC(CC_KICK_COMP_ENABLE, comp ? 127 : 0);
        CC(CC_KICK_DUB_ECHO, dub ? 127 : 0);
        CC(CC_HARMONICS, waves[wi]); CC(CC_KICK_SHAPE_ABSOLUTE, shape); CC(CC_DECAY_ABSOLUTE, decay);
        g_tone_hz = ext.hz; g_tone_level = ext.kind ? 1.0 : 0.0;   // full-scale EXT IN
        std::vector<float> bus; bus.reserve(48000 * 3);
        Render(bus, 4800);
        const uint32_t clipped_before = output_clip.clipped_samples;
        // 8 hits at 16ths, 4 at 8ths (retrigger handover mid-strike and mid-tail).
        for(int h = 0; h < 12; ++h){ NoteOn(note); Render(bus, h < 8 ? hit : 2 * hit); }
        NoteOff(note);
        Render(bus, 24000);
        const double peak = Peak(bus);
        bool finite = true; for(float v : bus) finite = finite && std::isfinite(v);
        char name[200];
        snprintf(name, sizeof name, "WAVE %d model %d bpf %d comp %d line %d dub %d ext %d/%.0f note %d shape %d decay %d",
                 waves[wi], models[mi], bpf, comp, lines[li], dub, ext.kind, ext.hz, note, shape, decay);
        CHECK(finite, "%s: non-finite output", name);
        CHECK(peak <= 1.0, "%s: DAC peak %.4f", name, peak);
        const uint32_t now_clipped = output_clip.clipped_samples - clipped_before;
        clipped += now_clipped; clipping_configs += now_clipped != 0;
        if(ext.kind == 0){ ++kick_only; clipping_kick_only += now_clipped != 0; }
        samples += bus.size();
        if(peak > worst){ worst = peak; worst_name = name; }
        ++configs;
    }
    printf("full scale: %zu configurations, %.1f s at 185 BPM: DAC peak max %.4f (%s); no limiter, so %zu of them clip "
           "(%zu of the %zu with nothing at the input), %.3f%% of all samples\n",
           configs, samples / kRate, worst, worst_name.c_str(), clipping_configs, clipping_kick_only, kick_only,
           100.0 * clipped / (double)samples);
}

// ======================================================= 2. compressor
// The firmware's CC68 mapping (v = value / 127).
static float CompGainDb(KickBusCompressor& c, float level, float amount, size_t samples)
{
    float y = 0; for(size_t i = 0; i < samples; ++i) y = c.Process(level, amount, true);
    return (float)Db(y / level);
}
static void Compressor()
{
    // Static curve at amount 1 (threshold -24 dBFS, makeup +6 dB). A DC level
    // is the detector's peak; 6 s settles the slow path too.
    KickBusCompressor c;
    float gain_at[64]; int n = 0;
    printf("comp static (amount 127): in dBFS -> gain dB:");
    for(int db = -42; db <= 0; db += 3)
    {
        c.Reset();
        const float g = CompGainDb(c, powf(10.f, db / 20.f), 1.f, 6 * 48000);
        gain_at[n++] = g; printf(" %d:%+.2f", db, g);
    }
    printf("\n");
    // -42 .. -30: below the knee (-27 .. -21 dBFS), gain = makeup.
    for(int i = 0; i <= 4; ++i) CHECK(fabsf(gain_at[i] - 6.f) < .05f, "below threshold gain %+.2f dB, expected makeup +6", gain_at[i]);
    // -18 .. 0: above the knee, output slope 1/4 (gain slope -3/4 per dB).
    const float slope = 1.f + (gain_at[n-1] - gain_at[8]) / (0.f - (-18.f));
    printf("comp ratio above knee: %.3f:1 (output slope %.4f)\n", 1.f / slope, slope);
    CHECK(fabsf(slope - .25f) < .01f, "slope %.4f, expected 0.25 (4:1)", slope);
    // Soft knee: at the threshold itself a hard 4:1 would not reduce at all;
    // the 6 dB quadratic knee is already 0.56 dB down there.
    CHECK(gain_at[6] < 6.f - .3f && gain_at[6] > 6.f - 1.f, "knee at -24 dBFS: %+.2f dB", gain_at[6]);

    // Attack: silence then a 0 dBFS step (target reduction 18 dB).
    c.Reset();
    for(int i = 0; i < 48000; ++i) c.Process(0.f, 1.f, true);
    printf("comp attack (0 dBFS step, static reduction 18 dB), reduction after:");
    float r1 = 0, r60 = 0;
    for(int i = 1; i <= 4800; ++i)
    {
        const float y = c.Process(1.f, 1.f, true);
        const float red = 6.f - (float)Db(y);
        if(i == 48) r1 = red;
        if(i == 2880) r60 = red;
        if(i == 48 || i == 144 || i == 480 || i == 720 || i == 1440 || i == 2880 || i == 4800) printf(" %.0fms:%.1fdB", i / 48.f, red);
    }
    printf("\n");
    CHECK(r1 < 1.5f, "reduction after 1 ms %.2f dB: the strike should pass", r1);
    CHECK(r60 > 16.f, "reduction after 60 ms %.2f dB, expected near 18", r60);

    // No zipper: the amount moving in CC steps every 10 ms, and the switch
    // toggling, on a 0 dBFS DC level: the largest per-sample gain change.
    c.Reset();
    for(int i = 0; i < 48000; ++i) c.Process(.5f, 0.f, true);
    float last = .5f, step_amount = 0, step_switch = 0;
    for(int v = 1; v <= 127; ++v) for(int i = 0; i < 480; ++i){ const float y = c.Process(.5f, v / 127.f, true); if(v > 2) step_amount = std::max(step_amount, fabsf(y - last)); last = y; }
    for(int k = 0; k < 6; ++k) for(int i = 0; i < 4800; ++i){ const float y = c.Process(.5f, 1.f, (k & 1) != 0); step_switch = std::max(step_switch, fabsf(y - last)); last = y; }
    printf("comp zipper: largest per-sample gain step %.5f dB while the amount moves in CC steps, %.4f dB when switched (10 ms ramp, %.1f dB apart)\n",
           Db((.5 + step_amount) / .5), Db((.5 + step_switch) / .5), -Db(last / .5));
    CHECK(step_amount / .5f < 1e-4f, "gain step %.6f per sample while the amount moves", step_amount / .5f);
    CHECK(step_switch / .5f < .004f, "gain step %.5f per sample when switched", step_switch / .5f);

    // Exact bypass through the callback: off, enabled at amount 0, and
    // amount 127 but disabled must all be bit-identical to the default.
    std::vector<float> ref;
    const char* names[] = {"off", "enabled, amount 0", "amount 127, disabled", "enabled then disabled"};
    for(int k = 0; k < 4; ++k)
    {
        Boot();   // Boot() keeps CC-driven parameters: set every one used here
        CC(CC_MIX_LINE_GAIN, 64); CC(CC_KICK_COMP_AMOUNT, 0); CC(CC_KICK_COMP_ENABLE, 0);
        CC(CC_HARMONICS, 64); CC(CC_KICK_DUB_ECHO, 127);
        if(k == 1){ CC(CC_KICK_COMP_ENABLE, 127); CC(CC_KICK_COMP_AMOUNT, 0); }
        if(k == 2){ CC(CC_KICK_COMP_AMOUNT, 127); CC(CC_KICK_COMP_ENABLE, 0); }
        std::vector<float> bus;
        if(k == 3){ CC(CC_KICK_COMP_AMOUNT, 127); CC(CC_KICK_COMP_ENABLE, 127); }
        Render(bus, 4800);
        if(k == 3){ CC(CC_KICK_COMP_ENABLE, 0); }
        Render(bus, 4800);
        const size_t from = bus.size();
        for(int h = 0; h < 6; ++h){ NoteOn(36); Render(bus, 7780); }
        Render(bus, 24000);
        std::vector<float> tail(bus.begin() + (long)from, bus.end());
        if(k == 0) ref = tail;
        else
        {
            size_t diff = 0; for(size_t i = 0; i < tail.size(); ++i) diff += tail[i] != ref[i];
            printf("comp bypass %-24s %zu of %zu samples differ from off\n", names[k], diff, tail.size());
            CHECK(diff == 0, "comp %s is not an exact bypass", names[k]);
        }
    }
}

// ===================================================== 3. calibration
struct Level { double peak, rms; uint32_t clipped; };
static Level DefaultKick(int line_cc)
{
    Boot();
    CC(CC_MIX_LINE_GAIN, line_cc);
    std::vector<float> bus;
    Render(bus, 24000);
    const size_t from = bus.size();
    const uint32_t clipped_before = output_clip.clipped_samples;
    NoteOn(36); Render(bus, 24000); NoteOff(36); Render(bus, 24000);
    return {Peak(bus, from), Rms(bus, from, 24000), output_clip.clipped_samples - clipped_before};
}
static void Calibration()
{
    double previous = 0;
    for(int line : {0, 64, 96, 127})
    {
        const Level l = DefaultKick(line);
        printf("calibration: default kick, CC53 %3d (line %+5.1f dB): DAC peak %.4f (%.2f dBFS), RMS first 500 ms %.4f (%.2f dBFS), %u samples clipped\n",
               line, Db(OutputGainFromCC((uint8_t)line)), l.peak, Db(l.peak), l.rms, Db(l.rms), l.clipped);
        if(line == 64)
        {
            // -3 dBFS with the oscillator at full level; it is KICK_OSCILLATOR_LEVEL below that.
            const double expected = .70 * KICK_OSCILLATOR_LEVEL;
            CHECK(l.peak > .94 * expected && l.peak < 1.06 * expected, "default kick peak %.4f, expected ~%.2f", l.peak, expected);
            CHECK(l.clipped == 0, "default kick clips (%u samples)", l.clipped);
        }
        CHECK(l.peak <= 1.0, "CC53 %d peak %.4f", line, l.peak);
        CHECK(l.rms > previous, "CC53 %d is not louder than the setting below", line);
        previous = l.rms;
    }
}

// ======================================================= 4. latency
static void Latency()
{
    // The end of the chain alone: an impulse comes out at once at any level,
    // clipped or not.
    for(float a : {.01f, .5f, 2.f, 30.f})
    {
        OutputClip lim; lim.Reset();
        int at = -1; float best = 0;
        for(int i = 0; i < 200; ++i){ const float y = fabsf(lim.Process(i == 10 ? a : 0.f)); if(y > best){ best = y; at = i - 10; } }
        printf("latency: end of chain impulse %5.2f -> peak %.4f at +%d samples\n", a, best, at);
        CHECK(at == OUTPUT_STAGE_LATENCY_SAMPLES, "impulse %.2f peaks at %d, expected %d", a, at, OUTPUT_STAGE_LATENCY_SAMPLES);
    }
    // The compressor is a VCA: no delay at any amount.
    for(float amount : {0.f, .5f, 1.f})
    {
        KickBusCompressor c; c.Reset();
        for(int i = 0; i < 4800; ++i) c.Process(0.f, amount, true);
        int at = -1; float best = 0;
        for(int i = 0; i < 100; ++i){ const float y = fabsf(c.Process(i == 10 ? .5f : 0.f, amount, true)); if(y > best){ best = y; at = i - 10; } }
        CHECK(at == 0, "compressor amount %.1f delays an impulse by %d", amount, at);
    }
    // Character models (wet lane, small-signal impulse): the same delay at
    // every amount and level, within a sample of the 48-sample dry delay.
    const uint8_t saved_model = macro_character_model;
    const float saved_amounts[3] = {macro_mackie_amount, macro_tube_amount, macro_rat_amount};
    for(int model = 0; model < 3; ++model)
    {
        int first = -1;
        for(float a : {1e-4f, 1e-2f}) for(float amount : {.3f, 1.f})
        {
            macro_character_model = (uint8_t)model; macro_mackie_amount = macro_tube_amount = macro_rat_amount = amount;
            MacroCharacterProcessor& p = macro_character_processor; p.Reset();
            for(int i = 0; i < 48000; ++i) p.ProcessSelectedWet(0.f);
            int at = -1; float best = 0;
            for(int i = 0; i < 400; ++i){ const float y = fabsf(p.ProcessSelectedWet(i == 0 ? a : 0.f)); if(y > best){ best = y; at = i; } }
            if(first < 0){ first = at; printf("latency: %s wet impulse peak at %d samples (dry 48)\n", model == 0 ? "Mackie" : model == 1 ? "Tube  " : "RAT   ", at); }
            CHECK(at == first && at >= 48 && at <= 50, "model %d amp %g amount %.1f: wet peak at %d", model, a, amount, at);
        }
    }
    macro_character_model = saved_model;
    macro_mackie_amount = saved_amounts[0]; macro_tube_amount = saved_amounts[1]; macro_rat_amount = saved_amounts[2];
    macro_character_processor.Reset();
    // The whole bus where it is linear at the onset: the kick's first 32
    // samples from its onset against the unity render (normalised
    // cross-correlation peak, +/-16 samples). Limiting or a nonlinear model
    // reshapes the onset itself, so their delay is the stage checks above.
    struct Cfg { const char* name; int line, comp; };
    const Cfg cfgs[] = { {"unity", 64, 0}, {"line -15 dB", 0, 0}, {"line +3 dB", 73, 0}, {"comp 127", 64, 127} };
    std::vector<float> reference;
    const size_t window = 32, pad = 16; size_t start = 0;
    for(const Cfg& c : cfgs)
    {
        Boot();
        CC(CC_MIX_LINE_GAIN, c.line);
        CC(CC_KICK_COMP_AMOUNT, c.comp); CC(CC_KICK_COMP_ENABLE, c.comp);
        std::vector<float> bus; Render(bus, 24000);
        const size_t from = bus.size();
        NoteOn(36); Render(bus, 4800);
        std::vector<float> x(bus.begin() + (long)from, bus.end());
        int onset = -1; const double first = 1e-3 * Peak(x);
        for(size_t i = 0; i < x.size(); ++i) if(fabs(x[i]) > first){ onset = (int)i; break; }
        if(reference.empty()){ reference = x; start = (size_t)onset - 4; printf("latency: unity kick, note-on to first sample above -60 dB of its peak: %d samples\n", onset); continue; }
        int lag = 0; double best = -2;
        for(int l = -(int)pad; l <= (int)pad; ++l)
        {
            double xy = 0, xx = 0, yy = 0;
            for(size_t i = start; i < start + window; ++i){ const double r = reference[i], y = x[(size_t)((int)i + l)]; xy += r*y; xx += r*r; yy += y*y; }
            const double rho = xy / sqrt(xx * yy + 1e-30);
            if(rho > best){ best = rho; lag = l; }
        }
        printf("latency: %-12s delay vs unity %+d samples (correlation %.4f)\n", c.name, lag, best);
        CHECK(lag == 0, "%s: delay %+d samples against unity", c.name, lag);
    }
}

// ==================================================== 5. retrigger
// A retriggered hit must not be louder than a fresh one by enough to clip
// at unity KICK GAIN, and its body must match a fresh hit's.
static void Retrigger()
{
    for(int wave : {0, 127}) for(double bpm : {150.0, 185.0})
    {
        Boot();
        CC(CC_MIX_EXT_KICK_MODE, 0); CC(CC_CHARACTER_MODEL, 0);
        CC(CC_MACKIE_AMOUNT, 0); CC(CC_TUBE_AMOUNT, 0); CC(CC_RAT_AMOUNT, 0);
        CC(CC_BPF_LAYER_COUNT, 0); CC(CC_BPF_RETURN_MIX, 64); CC(CC_MIX_LINE_GAIN, 64);
        CC(CC_KICK_COMP_AMOUNT, 0); CC(CC_KICK_COMP_ENABLE, 0); CC(CC_KICK_DUB_ECHO, 0);
        CC(CC_HARMONICS, wave); CC(CC_KICK_SHAPE_ABSOLUTE, 64); CC(CC_KICK_SWEEP_TIME, 64);
        CC(CC_DECAY_ABSOLUTE, 76); CC(CC_TAIL_DELAY_ABSOLUTE, 127);
        // Boot() keeps the patch of the test before. The BPF layer count is
        // latched at a Note-On and its boost then fades over a few ms, so
        // the first hit after layers are switched off still has a boosted
        // strike: play one hit to settle the patch before the reference.
        std::vector<float> bus; Render(bus, 24000);
        NoteOn(43); Render(bus, 960); NoteOff(43); Render(bus, 144000);
        const size_t hit = (size_t)(kRate * 60.0 / bpm / 4.0) / 2 * 2;
        const size_t fresh = bus.size();
        NoteOn(43); Render(bus, 960); NoteOff(43); Render(bus, 240000);
        const uint32_t clipped_before = output_clip.clipped_samples;
        const size_t first = bus.size();
        for(int h = 0; h < 8; ++h){ NoteOn(43); Render(bus, hit); }
        NoteOff(43);
        const double fresh_peak = Peak(bus, fresh, fresh + hit), retrigger_peak = Peak(bus, first + hit);
        const double fresh_body = Peak(bus, fresh + 1920, fresh + 3840);
        const double retrigger_body = Peak(bus, first + 5 * hit + 1920, first + 5 * hit + 3840);
        printf("retrigger: WAVE %3d, 16ths at %.0f BPM, line 0 dB: peak %.3f vs fresh %.3f (x%.2f), %u samples clipped, body 40-80 ms %+.2f dB vs fresh\n",
               wave, bpm, retrigger_peak, fresh_peak, retrigger_peak / fresh_peak,
               output_clip.clipped_samples - clipped_before, Db(retrigger_body / fresh_body));
        CHECK(fresh_peak > .66 * KICK_OSCILLATOR_LEVEL && fresh_peak < .76 * KICK_OSCILLATOR_LEVEL,
              "WAVE %d %.0f BPM: reference hit peak %.3f, expected ~%.2f", wave, bpm, fresh_peak, .71 * KICK_OSCILLATOR_LEVEL);
        CHECK(output_clip.clipped_samples == clipped_before, "WAVE %d %.0f BPM: retriggers clip %u samples", wave, bpm, output_clip.clipped_samples - clipped_before);
        CHECK(retrigger_peak <= 1.12 * fresh_peak, "WAVE %d %.0f BPM: retriggered peak %.2f x fresh", wave, bpm, retrigger_peak / fresh_peak);
        CHECK(fabs(Db(retrigger_body / fresh_body)) < .05, "WAVE %d %.0f BPM: retriggered body %+.2f dB vs fresh", wave, bpm, Db(retrigger_body / fresh_body));
    }
}

// ============================================ EXT IN: both inputs, mono
// A source on either input socket is heard at the same level, and both
// together add up: the two inputs are summed to mono ahead of the gate.
static void InputSum()
{
    double level[4] = {0, 0, 0, 0};
    for(int inputs = 1; inputs <= 3; ++inputs)
    {
        Boot();
        CC(CC_MIX_LINE_GAIN, 64);       // unity: the earlier tests leave it elsewhere
        g_tone_inputs = inputs; g_tone_hz = 997; g_tone_level = 0.1;
        std::vector<float> bus; Render(bus, 48000);
        level[inputs] = Rms(bus, 24000, 24000);
    }
    g_tone_inputs = 1;
    printf("EXT IN 997 Hz at 0.1: input 1 alone %.5f, input 2 alone %.5f, both %.5f (%.2f dB above one)\n",
           level[1], level[2], level[3], Db(level[3] / level[1]));
    CHECK(level[1] > 0.01, "input 1 alone is not heard (rms %.6f)", level[1]);
    CHECK(fabs(level[2] - level[1]) < 1e-6, "input 2 alone (%.6f) is not at input 1's level (%.6f)", level[2], level[1]);
    CHECK(fabs(Db(level[3] / level[1]) - 6.02) < 0.2, "both inputs are %.2f dB above one, not 6 dB", Db(level[3] / level[1]));
}

int main()
{
    printf("output_stage: production callback, 2-sample blocks\n");
    Calibration();   // first: the power-on patch (Boot() keeps CC-driven parameters)
    Latency();
    Compressor();
    CeilingGrid();
    Retrigger();
    InputSum();
    if(failures){ printf("output_stage: %d FAILED checks\n", failures); return 1; }
    printf("output_stage: PASS\n");
    return 0;
}

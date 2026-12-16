// The layered kick: EQ -> distortion -> 100 Hz high-pass, plus the clean kick.
//
// Every model (Mackie, Tube, RAT) is wired the same way, see
// MacroCharacterProcessor in the firmware. This checks the three things that
// wiring promises, on the production code:
//
//   1. High-pass. The distorted layer alone (clean kick muted) has lost its
//      fundamental below 100 Hz.
//   2. Phase. Around the 100 Hz corner the distorted layer adds to the clean
//      kick instead of cancelling it, for every model.
//   3. The whole kick through the audio callback, MIDI in, 2-sample blocks:
//      the sub falls smoothly with the amount to the clean kick's share and
//      never below it, at every note; there is no hole in the body; and a
//      model at amount 0 leaves the output bit-identical to no model.
//
//   layering            check
//   layering --report   print the table only
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
#include <algorithm>
#include "../../include/KickShapeModel.h"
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
static bool report = false;
#define CHECK(cond, ...) do{ if(!(cond) && !report){ ++failures; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } }while(0)

static uint64_t g_samples = 0;
static void Midi(int a, int b, int c){ ProcessMidiByte(a); ProcessMidiByte(b); ProcessMidiByte(c); }
static void CC(uint8_t k, int v){ Midi(0xb0 | MIDI_CHANNEL_KICK, k, v); }
static void Render(std::vector<float>& bus, size_t n)
{
    float input[2] = {0, 0}, l[2], r[2];
    const float* in[2] = {input, input};
    float* out[2] = {l, r};
    for(size_t d = 0; d < n; d += 2)
    {
        hw.callback(in, out, 2);
        for(int i = 0; i < 2; ++i) bus.push_back(l[i]);
        g_samples += 2;
        daisy::System::now_ms = (uint32_t)(g_samples * 1000ull / 48000ull);
    }
}
static void Boot()
{
    try { firmware_main(); } catch(const daisy::HostAudioStarted&) {}
    kick_trigger_pending = false;
    perf_quarter_note_ms = 500.f;
    g_samples = 0;
}
static const char* kModel[] = {"none", "Mackie", "Tube", "RAT"};
// model: 0 none, 1 Mackie, 2 Tube, 3 RAT
static void Patch(int model, int amount, int eq_layers)
{
    Boot();
    CC(CC_MACKIE_AMOUNT, 0); CC(CC_TUBE_AMOUNT, 0); CC(CC_RAT_AMOUNT, 0);
    CC(CC_BPF_LAYER_COUNT, eq_layers ? 127 : 0);
    CC(CC_MIX_LINE_GAIN, 30);          // low line gain: the limiter stays out
    CC(CC_DECAY_ABSOLUTE, 127);
    CC(CC_CHARACTER_MODEL, model == 2 ? 127 : model == 3 ? 64 : 0);
    if(model == 1) CC(CC_MACKIE_AMOUNT, amount);
    if(model == 2) CC(CC_TUBE_AMOUNT, amount);
    if(model == 3) CC(CC_RAT_AMOUNT, amount);
}
// One second of the second hit of a note, after the settings have settled.
static std::vector<float> Kick(int model, int amount, int note, int eq_layers = 0)
{
    Patch(model, amount, eq_layers);
    std::vector<float> bus;
    Render(bus, 24000);
    Midi(0x90 | MIDI_CHANNEL_KICK, note, 100); Render(bus, 24000);
    const size_t s = bus.size();
    Midi(0x90 | MIDI_CHANNEL_KICK, note, 100); Render(bus, 48000);
    return std::vector<float>(bus.begin() + (long)s, bus.end());
}
// Amplitude of the component at hz (Hann-windowed projection).
static double Tone(const float* x, size_t n, double hz)
{
    double re = 0, im = 0, norm = 0;
    for(size_t i = 0; i < n; ++i)
    {
        const double w = .5 - .5 * cos(2 * kPi * i / (n - 1)), ph = 2 * kPi * hz * i / kRate;
        re += x[i] * w * cos(ph); im += x[i] * w * sin(ph); norm += w;
    }
    return 2 * sqrt(re * re + im * im) / norm;
}
static double Db(double ratio){ return 20 * log10(ratio + 1e-30); }
// Lowest 10 ms rms level of x relative to ref between 10 and 150 ms.
static double Dip(const std::vector<float>& x, const std::vector<float>& ref)
{
    double lowest = 1e9;
    for(size_t start = 480; start + 480 <= 7200; start += 120)
    {
        double a = 0, b = 0;
        for(size_t i = start; i < start + 480; ++i){ a += (double)x[i] * x[i]; b += (double)ref[i] * ref[i]; }
        if(b > 1e-9) lowest = std::min(lowest, sqrt(a / b));
    }
    return Db(lowest);
}

// The distortion stage on its own, driven directly with a steady sine. The
// clean inputs are the same sine delayed by the stage's 48 samples.
// clean_on: feed the clean kick (plain) as the callback does, or mute it.
static double StageTone(int model, double hz, bool clean_on)
{
    Patch(model, 127, 0);
    std::vector<float> bus; Render(bus, 24000);   // the amount settles at full
    float delay[48] = {}; int pos = 0;
    std::vector<float> y;
    for(int i = 0; i < 72000; ++i)
    {
        const float x = 0.5f * (float)sin(2 * kPi * hz * i / kRate);
        const float delayed = delay[pos]; delay[pos] = x; if(++pos == 48) pos = 0;
        const float out = macro_character_processor.ProcessWet(
            clean_on ? delayed : 0.0f, delayed, x);
        if(i >= 24000) y.push_back(out);
    }
    return Tone(y.data(), y.size(), hz) / 0.5;
}

int main(int argc, char** argv)
{
    report = argc > 1 && !strcmp(argv[1], "--report");
    const float clean_level = MacroCharacterProcessor::CLEAN_KICK_LEVEL;

    // 1. High-pass: the distorted layer alone.
    printf("distorted layer alone, fundamental re the input sine (dB):\n");
    for(int model = 1; model <= 3; ++model)
    {
        const double at50 = Db(StageTone(model, 50, false)), at65 = Db(StageTone(model, 65, false)),
                     at400 = Db(StageTone(model, 400, false));
        printf("  %-6s  50 Hz %+6.1f   65 Hz %+6.1f   400 Hz %+6.1f\n", kModel[model], at50, at65, at400);
        CHECK(at50 <= at400 - 18.0, "%s: 50 Hz is only %.1f dB under 400 Hz in the distorted layer", kModel[model], at400 - at50);
        CHECK(at65 <= at400 - 10.0, "%s: 65 Hz is only %.1f dB under 400 Hz in the distorted layer", kModel[model], at400 - at65);
    }

    // 2. Phase: with the clean kick in, the fundamental is never below the
    // clean kick's own share around the corner.
    printf("layered, fundamental re the clean kick's share (dB):\n");
    for(int model = 1; model <= 3; ++model)
    {
        printf("  %-6s", kModel[model]);
        for(double hz : {70.0, 85.0, 100.0, 120.0, 150.0, 200.0})
        {
            const double gain = Db(StageTone(model, hz, true) / clean_level);
            printf("  %3.0f Hz %+5.1f", hz, gain);
            CHECK(gain >= -0.5, "%s: at %.0f Hz the layers cancel, %.1f dB under the clean kick alone", kModel[model], hz, gain);
        }
        printf("\n");
    }

    // 3. Whole kicks through the callback.
    printf("whole kick re the kick with no model (dB): sub = fundamental in the tail, dip = lowest 10 ms level in 10-150 ms\n");
    for(int note : {30, 36, 41, 43, 46})
    {
        const double f0 = 440.0 * pow(2.0, (note - 69) / 12.0);
        const std::vector<float> ref = Kick(0, 0, note);
        const double ref_sub = Tone(ref.data() + 7200, 12000, f0);
        for(int model = 1; model <= 3; ++model)
        {
            printf("  note %d (%3.0f Hz) %-6s", note, f0, kModel[model]);
            double previous = 0.3, full = 0;
            double subs[4]; int k = 0;
            for(int amount : {32, 64, 96, 127})
            {
                const std::vector<float> x = Kick(model, amount, note);
                const double sub = Db(Tone(x.data() + 7200, 12000, f0) / ref_sub), dip = Dip(x, ref);
                printf(" | %3d: sub %+5.1f dip %+5.1f", amount, sub, dip);
                subs[k++] = sub; full = sub;
                CHECK(sub <= previous + 0.3, "note %d %s %d: sub rises with the amount (%.1f after %.1f dB)", note, kModel[model], amount, sub, previous);
                CHECK(dip >= -9.5, "note %d %s %d: hole in the body, %.1f dB", note, kModel[model], amount, dip);
                previous = sub;
            }
            printf("\n");
            // At full amount the sub is the clean kick's share (-6 dB at
            // 0.50) plus whatever in-phase fundamental the distorted layer
            // still carries; never less.
            CHECK(full >= Db(clean_level) - 0.3 && full <= 0.0, "note %d %s: sub at full amount %.1f dB, clean share %.1f dB", note, kModel[model], full, Db(clean_level));
            for(int i = 0; i < 3; ++i)
                CHECK(subs[i] >= full - 0.3, "note %d %s: sub dips to %.1f dB at a part amount, %.1f dB at full", note, kModel[model], subs[i], full);
        }
    }

    // A model at amount 0 is no model: bit-identical. The row for "none"
    // shows the comparison itself repeats exactly. The first render after
    // the EQ setting changes is thrown away: re-booting the firmware inside
    // one process leaves the EQ's coefficient ramp where the last run had
    // it (1e-6 of difference), which a power-on never sees.
    for(int eq_layers : {0, 3})
    {
        Kick(0, 0, 36, eq_layers);
        const std::vector<float> none = Kick(0, 0, 36, eq_layers);
        for(int model = 0; model <= 3; ++model)
        {
            const std::vector<float> x = Kick(model, 0, 36, eq_layers);
            size_t different = 0; double worst = 0;
            for(size_t i = 0; i < x.size(); ++i) if(x[i] != none[i]){ ++different; worst = std::max(worst, (double)fabsf(x[i] - none[i])); }
            printf("  %-6s at amount 0, %d EQ bands: %zu of %zu samples differ from no model (largest %.2g)\n", kModel[model], eq_layers, different, x.size(), worst);
            CHECK(different == 0, "%s at amount 0 changes the kick (%zu samples, %d EQ bands)", kModel[model], different, eq_layers);
        }
    }

    if(report) return 0;
    if(failures){ printf("layering: %d FAILED checks\n", failures); return 1; }
    printf("layering: high-pass, phase and whole-kick checks pass for Mackie, Tube and RAT\n");
    return 0;
}

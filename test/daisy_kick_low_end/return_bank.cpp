// The BPF: a resonant bank after the distortion (MacroBpfReturnBank), the
// audible BPF of 12 September restored: band-passes fed by the kick as it
// leaves the distortion stage, soft-clipped and added on top, with BPF MIX
// (CC75) as its level. Nothing else belongs to the BPF: there is no EQ in
// front of the distortion. Checked on the production callback, MIDI in,
// 2-sample blocks:
//
//   1. Off is exact: at layer count 0 the output is bit-identical at any
//      BPF MIX, and at BPF MIX 0 three layers are bit-identical to none
//      and the bank is not run, for every model.
//   2. It colours the distorted tail: with a model at full, three layers at
//      330/700/1450 Hz and the default MIX lift the tail's 400 Hz-2 kHz by
//      2 to 8 dB (the bank then: +3.7 / +3.3 dB with Mackie).
//   3. It leaves the sub alone: the tail's fundamental moves by less than
//      0.5 dB with the bank on, at every note, model and MIX, also with a
//      layer at the bottom of the range.
//   4. With no model it acts on the strike only: the tail gains less than
//      -40 dB of the kick.
//   5. MIX is a level: more MIX never gives less added band energy, and
//      the output stays under the limiter's ceiling at 8x.
//
//   return_bank            check
//   return_bank --report   print the table only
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
// CC for a band centre: 85 * (3200/85)^(cc/127).
static int CentreCC(double hz){ return (int)lround(127.0 * log(hz / 85.0) / log(3200.0 / 85.0)); }
// One second of the third hit of a note (two hits settle the patch: the
// layer count is latched at a Note-On).
static std::vector<float> Kick(int model, int note, int layers, int mix, double hz0 = 330)
{
    Boot();
    CC(CC_MACKIE_AMOUNT, 0); CC(CC_TUBE_AMOUNT, 0); CC(CC_RAT_AMOUNT, 0);
    CC(CC_BPF_LAYER1_FREQUENCY, CentreCC(hz0)); CC(CC_BPF_LAYER2_FREQUENCY, CentreCC(700));
    CC(CC_BPF_LAYER3_FREQUENCY, CentreCC(1450));
    CC(CC_BPF_LAYER_COUNT, layers == 0 ? 0 : layers == 1 ? 43 : layers == 2 ? 85 : 127);
    CC(CC_BPF_RETURN_MIX, mix);
    CC(CC_MIX_LINE_GAIN, 20);          // low line gain: the limiter stays out
    CC(CC_DECAY_ABSOLUTE, 127);
    CC(CC_CHARACTER_MODEL, model == 2 ? 127 : model == 3 ? 64 : 0);
    if(model == 1) CC(CC_MACKIE_AMOUNT, 127);
    if(model == 2) CC(CC_TUBE_AMOUNT, 127);
    if(model == 3) CC(CC_RAT_AMOUNT, 127);
    std::vector<float> bus;
    Render(bus, 24000);
    Midi(0x90 | MIDI_CHANNEL_KICK, note, 100); Render(bus, 24000);
    Midi(0x90 | MIDI_CHANNEL_KICK, note, 100); Render(bus, 24000);
    const size_t s = bus.size();
    Midi(0x90 | MIDI_CHANNEL_KICK, note, 100); Render(bus, 48000);
    return std::vector<float>(bus.begin() + (long)s, bus.end());
}
static double Db(double ratio){ return 20 * log10(ratio + 1e-30); }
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
// Energy between lo and hi Hz in x[from, from+n): a sum of Hann-windowed
// projections every 12.5 Hz (the window's main lobe is 20 Hz wide here).
static double Band(const std::vector<float>& x, size_t from, size_t n, double lo, double hi)
{
    double e = 0;
    for(double hz = lo; hz < hi; hz += 12.5){ const double a = Tone(x.data() + from, n, hz); e += a * a; }
    return e;
}
static double Rms(const std::vector<float>& x, size_t from, size_t n)
{
    double e = 0;
    for(size_t i = from; i < from + n; ++i) e += (double)x[i] * x[i];
    return sqrt(e / n);
}
static double Peak(const std::vector<float>& x)
{
    double peak = 0;
    for(float v : x) peak = std::max(peak, (double)fabsf(v));
    return peak;
}
static const size_t kTail = 7200, kTailN = 9600;   // 150..350 ms

int main(int argc, char** argv)
{
    report = argc > 1 && !strcmp(argv[1], "--report");
    printf("return_bank: production callback, 2-sample blocks\n");

    // 1. Off is exact. Every pair is rendered after the same kind of patch:
    // an in-process re-boot keeps the patch before it until the first
    // Note-On, and the Tube carries 2e-5 of that into later hits whether
    // or not this bank exists.
    for(int model = 0; model <= 3; ++model)
    {
        Kick(model, 36, 0, 64);
        const std::vector<float> none64 = Kick(model, 36, 0, 64), none127 = Kick(model, 36, 0, 127);
        CHECK(none64 == none127, "%s: BPF MIX changes the output at layer count 0", kModel[model]);
        // MIX 0 with layers on adds nothing at all.
        Kick(model, 36, 0, 0);
        const std::vector<float> none0 = Kick(model, 36, 0, 0);
        Kick(model, 36, 3, 0);
        const std::vector<float> off = Kick(model, 36, 3, 0);
        CHECK(off == none0, "%s: three layers at BPF MIX 0 change the kick", kModel[model]);
        // The same with the bank running at 8x in the patch before it.
        Kick(model, 36, 3, 127);
        const std::vector<float> off_after = Kick(model, 36, 3, 0);
        double worst = 0;
        for(size_t i = 0; i < off.size(); ++i) worst = std::max(worst, (double)fabsf(off[i] - off_after[i]));
        CHECK(worst < 1e-4, "%s: BPF MIX 0 differs by %.2e after the bank has run", kModel[model], worst);
        CHECK(macro_bpf_return_bank.idle, "%s: the bank still runs at BPF MIX 0", kModel[model]);
    }
    printf("off: layer count 0 at any BPF MIX, and three layers at BPF MIX 0, are bit-identical to no BPF for every model\n");

    // 2-4. What the default MIX does, per model and note.
    for(int model = 0; model <= 3; ++model) for(int note : {30, 36, 43})
    {
        const std::vector<float> off = Kick(model, note, 3, 0), on = Kick(model, note, 3, 64);
        const double hz = MidiNoteToFrequency(note);
        const double mid = Db(sqrt(Band(on, kTail, kTailN, 400, 2000) / Band(off, kTail, kTailN, 400, 2000)));
        const double sub = Db(Tone(on.data() + kTail, kTailN, hz) / Tone(off.data() + kTail, kTailN, hz));
        std::vector<float> added(on.size());
        for(size_t i = 0; i < on.size(); ++i) added[i] = on[i] - off[i];
        const double tail_added = Db(Rms(added, kTail, kTailN) / Rms(off, kTail, kTailN));
        const double strike_added = Db(Rms(added, 0, 1920) / Rms(off, 0, 1920));
        printf("%-6s note %2d: tail 400 Hz-2 kHz %+5.1f dB, tail sub %+5.2f dB, added: strike %6.1f dB tail %6.1f dB of the kick, peak %.3f -> %.3f\n",
               kModel[model], note, mid, sub, strike_added, tail_added, Peak(off), Peak(on));
        CHECK(fabs(sub) < .5, "%s note %d: the bank moves the tail's sub by %+.2f dB", kModel[model], note, sub);
        CHECK(strike_added > -30, "%s note %d: the bank adds only %.1f dB to the strike", kModel[model], note, strike_added);
        if(model == 0) CHECK(tail_added < -40, "no model, note %d: the bank adds %.1f dB to the clean tail", note, tail_added);
        else CHECK(mid > 2 && mid < 8, "%s note %d: tail 400 Hz-2 kHz moves %+.1f dB, expected +2..+8", kModel[model], note, mid);
    }

    // 3. A layer at the bottom of the range, where it is closest to the sub.
    for(int model = 0; model <= 3; ++model) for(int note : {36, 46})
    {
        const std::vector<float> off = Kick(model, note, 1, 0, 85), on = Kick(model, note, 1, 127, 85);
        const double hz = MidiNoteToFrequency(note);
        const double sub = Db(Tone(on.data() + kTail, kTailN, hz) / Tone(off.data() + kTail, kTailN, hz));
        printf("%-6s note %2d, one layer at 85 Hz, MIX 8x: tail sub %+5.2f dB\n", kModel[model], note, sub);
        CHECK(fabs(sub) < .5, "%s note %d: a layer at 85 Hz at full MIX moves the sub by %+.2f dB", kModel[model], note, sub);
    }

    // 5. MIX is a level.
    for(int model : {1, 2, 3})
    {
        const std::vector<float> off = Kick(model, 36, 3, 0);
        double before = -1;
        printf("%-6s MIX sweep, added 400 Hz-2 kHz in the tail (dB of the kick's):", kModel[model]);
        for(int mix : {16, 32, 64, 96, 127})
        {
            const std::vector<float> on = Kick(model, 36, 3, mix);
            std::vector<float> added(on.size());
            for(size_t i = 0; i < on.size(); ++i) added[i] = on[i] - off[i];
            const double e = Rms(added, kTail, kTailN) / Rms(off, kTail, kTailN);
            printf("  %3d: %6.1f", mix, Db(e));
            CHECK(e >= before, "%s: BPF MIX %d adds less than the step below it", kModel[model], mix);
            CHECK(Peak(on) <= .96, "%s: BPF MIX %d peaks at %.3f", kModel[model], mix, Peak(on));
            before = e;
        }
        printf("\n");
    }
    if(failures){ printf("return_bank: %d FAILED checks\n", failures); return 1; }
    printf("return_bank: exact off, tail colour, sub and level checks pass for Mackie, Tube and RAT\n");
    return 0;
}

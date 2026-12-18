// BPF frequency knob: no stepping ("zipper") when it is turned.
//
// The knob arrives as a 7-bit CC: 128 positions half a semitone apart. The
// bank used to move its centre to each new position in 5 ms, so a sweep was a
// run of audible jumps (grainy). While the knob moves the centre now glides
// over about 40 ms; a held pad or the BPF LFO still moves it in 5 ms.
//   1. One knob step: after 5 ms the centre has covered under a fifth of it,
//      and after 250 ms it has arrived.
//   2. A centre moved by anything else (pad / LFO path) covers most of the
//      same step in 5 ms.
//   3. A 2 s knob sweep over a sustained Mackie kick, BPF MIX full: sent as
//      CC steps it differs from the same sweep moved continuously by at least
//      50 dB below the bank's own sound (39 dB with the 5 ms glide).
//   4. BPF MIX 0: sweeping the knob changes no output sample, and the bank
//      does no tuning work at all. (It used to re-tune 1000 times a second
//      while the knob moved, heard or not: bursts of work at an audible
//      rate, which this board's analogue output picks up as noise.)
//   5. The bank never tunes more than one band in a block: one knob moved
//      is one band every third block, all three moved is one band in every
//      block (it was every moving band in every block, three bands' worth
//      when a pad moved them all). Settled or silent, it tunes nothing.
//   6. The bank's level changes without a corner in the waveform: BPF MIX
//      taken to 0, and pad 13's LFO taking the bank over and giving it back
//      (three layers on, transport stopped, in the middle of a ringing
//      kick), each stay under -70 dBFS. (BPF MIX moved in under a
//      millisecond and the trim for the number of layers stepped: -60, -63
//      and -68 dBFS.)
#include <cmath>
#include <cstdio>
#include <functional>
#include <cstring>
#include <vector>
#define main firmware_main
#include "../../daisy-kick/midi_oled_monitor.cpp"
#undef main
namespace daisy { uint32_t System::now_ms = 0; }
static GPIO_TypeDef gpio_storage{};
static USART_TypeDef uart_storage{};
GPIO_TypeDef* GPIOC = &gpio_storage;
USART_TypeDef* USART3 = &uart_storage;
static void Midi(int a, int b, int c){ ProcessMidiByte(a); ProcessMidiByte(b); ProcessMidiByte(c); }
static void CC(uint8_t k, int v){ Midi(0xb0 | MIDI_CHANNEL_KICK, k, v); }
static size_t g_n = 0;
static void Boot(int mix)
{
    try{ firmware_main(); }catch(const daisy::HostAudioStarted&){}
    kick_trigger_pending = false; daisy::System::now_ms = 0; g_n = 0;
    CC(CC_CHARACTER_MODEL, 0); CC(CC_MACKIE_AMOUNT, 64); CC(CC_TUBE_AMOUNT, 0); CC(CC_RAT_AMOUNT, 0);
    CC(CC_MIX_LINE_GAIN, 64); CC(CC_KICK_COMP_ENABLE, 0); CC(CC_DECAY_ABSOLUTE, 127);
    CC(CC_BPF_LAYER_COUNT, 42); CC(CC_BPF_RETURN_MIX, mix); CC(CC_BPF_LAYER1_FREQUENCY, 40);
}
static void Render(size_t samples, std::vector<float>* out = nullptr)
{
    for(size_t i = 0; i < samples; i += 2, g_n += 2)
    {
        if(g_n % 19200 == 0) Midi(0x90 | MIDI_CHANNEL_KICK, 36, 110);
        if(g_n % 19200 == 4800) Midi(0x80 | MIDI_CHANNEL_KICK, 36, 0);
        float z[2] = {0, 0}, l[2], r[2]; const float* in[2] = {z, z}; float* o[2] = {l, r};
        hw.callback(in, o, 2);
        if(out){ out->push_back(l[0]); out->push_back(l[1]); }
        daisy::System::now_ms = uint32_t((g_n + 2) * 1000ull / 48000ull);
    }
}
// mode 0: BPF MIX 0; 1: the sweep as CC steps; 2: the same sweep, continuous
static std::vector<float> Sweep(int mode)
{
    Boot(mode == 0 ? 0 : 127);
    Render(96000);
    std::vector<float> out; int last = 40;
    for(size_t n = 0; n < 48000 * 4; n += 2)
    {
        const double ph = fmod(double(n) / 96000.0, 2.0), v = 20 + 90 * (ph < 1 ? ph : 2 - ph);
        if(mode == 2){ macro_bpf_target_hz[0] = MacroBpfFrequencyHz(float(v / 127.0)); macro_bpf_knob_glide_samples[0] = BPF_KNOB_HOLD_SAMPLES; }
        else { const int iv = int(lround(v)); if(iv != last){ CC(CC_BPF_LAYER1_FREQUENCY, iv); last = iv; } }
        Render(2, &out);
    }
    return out;
}
int main()
{
    int fail = 0;
    // 1, 2: one step, by the knob and by anything else
    Boot(127); Render(48000);
    const float from = macro_bpf_return_bank.current_hz[0];
    CC(CC_BPF_LAYER1_FREQUENCY, 48);
    const float to = macro_bpf_target_hz[0];
    Render(240); const float knob_5ms = (macro_bpf_return_bank.current_hz[0] - from) / (to - from);
    Render(12000); const float knob_250ms = (macro_bpf_return_bank.current_hz[0] - from) / (to - from);
    Boot(127); Render(48000);
    macro_bpf_target_hz[0] = to;                       // what a pad or the LFO does
    Render(240); const float other_5ms = (macro_bpf_return_bank.current_hz[0] - from) / (to - from);
    bool ok = to > from * 1.2f && knob_5ms < 0.2f && knob_250ms > 0.995f && other_5ms > 0.55f;
    printf("%s  one step of the BPF knob: the centre has covered %.0f%% of it after 5 ms and %.1f%% after 250 ms; moved by a pad or the LFO, %.0f%% after 5 ms\n",
           ok ? "PASS" : "FAIL", 100 * knob_5ms, 100 * knob_250ms, 100 * other_5ms);
    fail |= !ok;
    // 3: stepping noise of a sweep
    const std::vector<float> none = Sweep(0), step = Sweep(1), smooth = Sweep(2);
    double bank = 0, zip = 0;
    for(size_t i = 0; i < none.size(); ++i){ const double b = smooth[i] - none[i], z = step[i] - smooth[i]; bank += b * b; zip += z * z; }
    const double db = -10 * log10(zip / bank + 1e-30);
    ok = bank > 0 && db >= 50.0;
    printf("%s  a 2 s sweep of the BPF knob sent as CC steps: stepping noise %.1f dB below the bank's own sound\n", ok ? "PASS" : "FAIL", db);
    fail |= !ok;
    // 4: silent bank
    {
        std::vector<float> still, moved;
        Boot(0); Render(48000); Render(96000, &still);
        Boot(0); Render(48000);
        const uint32_t before = macro_bpf_return_bank.coefficient_updates;
        for(int v = 20; v <= 110; ++v){ CC(CC_BPF_LAYER1_FREQUENCY, v); CC(CC_BPF_LAYER2_FREQUENCY, v); CC(CC_BPF_LAYER3_FREQUENCY, v); Render(960, &moved); }
        Render(96000 - 91 * 960, &moved);
        const uint32_t tunes = macro_bpf_return_bank.coefficient_updates - before;
        size_t differ = 0; for(size_t i = 0; i < still.size(); ++i) differ += still[i] != moved[i];
        ok = differ == 0 && tunes == 0;
        printf("%s  BPF MIX 0, knob swept: %zu output samples change, the bank re-tunes %u times\n", ok ? "PASS" : "FAIL", differ, tunes);
        fail |= !ok;
    }
    // 5: the same work in every block the bank is heard
    {
        uint32_t total = 0;
        auto Count = [&total](int blocks, uint32_t& least, uint32_t& most)
        {
            least = 99; most = 0; total = 0;
            for(int block = 0; block < blocks; ++block)
            {
                const uint32_t before = macro_bpf_return_bank.tunes;
                Render(2);
                const uint32_t n = macro_bpf_return_bank.tunes - before;
                most = n > most ? n : most; least = n < least ? n : least; total += n;
            }
        };
        uint32_t s0, s1, k0, k1, a0, a1, z0, z1;
        Boot(127); Render(48000);
        Count(2400, s0, s1);                               // settled
        CC(CC_BPF_LAYER1_FREQUENCY, 60);
        Count(1200, k0, k1);                               // one knob moved
        const uint32_t one_total = total;
        CC(CC_BPF_LAYER_COUNT, 127); Render(38400);
        CC(CC_BPF_LAYER1_FREQUENCY, 30); CC(CC_BPF_LAYER1_FREQUENCY + 1, 90); CC(CC_BPF_LAYER1_FREQUENCY + 2, 70);
        Count(1200, a0, a1);                               // all three moved
        const uint32_t all_total = total;
        Boot(0); Render(48000);
        CC(CC_BPF_LAYER1_FREQUENCY, 60);
        Count(1200, z0, z1);                               // silent
        // A third of the blocks for one knob, nearly all for three (the
        // first block or two pass before the new targets are taken up).
        ok = s1 == 0 && k1 == 1 && a1 == 1 && z1 == 0 &&
             one_total >= 395 && one_total <= 400 && all_total >= 1190 && all_total <= 1200;
        printf("%s  bands tuned in a block: never more than %u; over 1200 blocks, bank heard and settled %u, one knob moved %u, all three moved %u, bank silent %u\n",
               ok ? "PASS" : "FAIL", k1 > a1 ? k1 : a1, s1, one_total, all_total, z1);
        (void)s0; (void)k0; (void)a0; (void)z0;
        fail |= !ok;
    }
    // 6: no corner when the bank's level changes
    {
        const size_t T = 19200 * 5 + 4800;                 // 100 ms after a kick
        auto Session = [&](std::function<void(size_t)> event)
        {
            Boot(64); CC(CC_BPF_LAYER_COUNT, 127); CC(CC_BPF_LAYER1_FREQUENCY + 1, 70); CC(CC_BPF_LAYER1_FREQUENCY + 2, 100);
            std::vector<float> out;
            for(size_t n = 0; n < 48000 * 3; n += 2){ event(n); Render(2, &out); }
            return out;
        };
        // The second difference of (event - no event) over 30 ms, in dBFS.
        auto Corner = [&](const std::vector<float>& a, const std::vector<float>& b, size_t from)
        {
            double worst = 0;
            for(size_t i = from; i < from + 1440; ++i)
                worst = fmax(worst, fabs((a[i] - b[i]) - 2.0 * (a[i - 1] - b[i - 1]) + (a[i - 2] - b[i - 2])));
            return 20 * log10(worst + 1e-12);
        };
        const std::vector<float> none = Session([](size_t){});
        const double mix = Corner(Session([&](size_t n){ if(n == T) CC(CC_BPF_RETURN_MIX, 0); }), none, T);
        const std::vector<float> lfo = Session([&](size_t n){ if(n == T) CC(CC_KICK_BPF_LFO, 127); if(n == T + 9600) CC(CC_KICK_BPF_LFO, 0); });
        const std::vector<float> held = Session([&](size_t n){ if(n == T) CC(CC_KICK_BPF_LFO, 127); });
        const double on = Corner(lfo, none, T), off = Corner(lfo, held, T + 9600);
        ok = mix < -70 && on < -70 && off < -70;
        printf("%s  sharpest corner in the waveform: BPF MIX to 0 %.1f dBFS, pad 13 taking the bank over %.1f dBFS, giving it back %.1f dBFS\n",
               ok ? "PASS" : "FAIL", mix, on, off);
        fail |= !ok;
    }
    return fail;
}

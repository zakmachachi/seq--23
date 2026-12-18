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
//   5. Heard and moving, a band is re-tuned every block (even work, at the
//      24 kHz block rate), never several bands' worth in one burst; settled,
//      it is not re-tuned.
#include <cmath>
#include <cstdio>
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
    // 5: even work while a band moves
    {
        Boot(127); Render(48000);
        uint32_t before = macro_bpf_return_bank.coefficient_updates;
        Render(4800);
        const uint32_t settled = macro_bpf_return_bank.coefficient_updates - before;
        CC(CC_BPF_LAYER1_FREQUENCY, 60);
        uint32_t most = 0, least = 99, total = 0;
        for(int block = 0; block < 1200; ++block)          // 50 ms, block by block
        {
            before = macro_bpf_return_bank.coefficient_updates;
            Render(2);
            const uint32_t n = macro_bpf_return_bank.coefficient_updates - before;
            most = n > most ? n : most; least = n < least ? n : least; total += n;
        }
        ok = settled == 0 && most == 1 && least == 1;
        printf("%s  bank heard: settled it re-tunes %u times in 100 ms; with the knob moved, each of the next 1200 blocks re-tunes %u to %u bands\n",
               ok ? "PASS" : "FAIL", settled, least, most);
        fail |= !ok;
    }
    return fail;
}

// The Tube keeps the kick's low end.
//
// Mackie, Tube and RAT are layered the same way: at full amount the
// distorted kick and the clean kick are each at half level. The Tube's
// return used to have the kick's fundamental notched out of it, so its low
// end came from the half-level clean kick and little else: as the Tube was
// turned up everything rose but the bass (+0.9 dB at full, against the
// Mackie's +4.6 dB and the RAT's +3.9 dB).
//   Level below 110 Hz (four poles) over one kick period, against the clean
//   kick, at full amount: the Tube lifts it by at least 2.5 dB and is within
//   2 dB of the Mackie, for the default kick and for a low, long one.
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
// model 0 Mackie, 1 Tube, 2 RAT. Returns the level below 110 Hz in dB.
static double Low(int model, int amount, int note, int decay)
{
    try{ firmware_main(); }catch(const daisy::HostAudioStarted&){}
    kick_trigger_pending = false; daisy::System::now_ms = 0;
    CC(CC_CHARACTER_MODEL, model == 1 ? 127 : model == 2 ? 64 : 0);
    CC(CC_MACKIE_AMOUNT, model == 0 ? amount : 0); CC(CC_TUBE_AMOUNT, model == 1 ? amount : 0); CC(CC_RAT_AMOUNT, model == 2 ? amount : 0);
    CC(CC_MIX_LINE_GAIN, 64); CC(CC_KICK_COMP_ENABLE, 0); CC(CC_BPF_LAYER_COUNT, 0);
    if(decay >= 0) CC(CC_DECAY_ABSOLUTE, decay);
    double lp[4] = {0, 0, 0, 0}, low = 0; const double a = 1 - exp(-2 * M_PI * 110 / 48000.0);
    for(size_t n = 0; n < 19200 * 6; n += 2)
    {
        if(n % 19200 == 0) Midi(0x90 | MIDI_CHANNEL_KICK, note, 110);
        if(n % 19200 == 4800) Midi(0x80 | MIDI_CHANNEL_KICK, note, 0);
        float z[2] = {0, 0}, l[2], r[2]; const float* in[2] = {z, z}; float* o[2] = {l, r};
        hw.callback(in, o, 2);
        for(int i = 0; i < 2; ++i)
        {
            double x = l[i]; for(double& s : lp){ s += a * (x - s); x = s; }
            if(n >= 19200 * 5) low += x * x;
        }
        daisy::System::now_ms = uint32_t((n + 2) * 1000ull / 48000ull);
    }
    return 10 * log10(low / 19200 + 1e-20);
}
int main()
{
    int fail = 0;
    const struct { int note, decay; const char* name; } kicks[] = {{36, -1, "default kick"}, {31, 110, "low, long kick"}};
    for(const auto& k : kicks)
    {
        const double clean = Low(1, 0, k.note, k.decay);
        const double tube = Low(1, 127, k.note, k.decay) - clean, mackie = Low(0, 127, k.note, k.decay) - clean,
                     rat = Low(2, 127, k.note, k.decay) - clean, half = Low(1, 64, k.note, k.decay) - clean;
        const bool ok = tube >= 2.5 && mackie - tube <= 2.0 && half > 0.5 && half < tube;
        printf("%s  %s, low end against the clean kick: Tube at half %+.1f dB, at full %+.1f dB (Mackie %+.1f dB, RAT %+.1f dB)\n",
               ok ? "PASS" : "FAIL", k.name, half, tube, mackie, rat);
        fail |= !ok;
    }
    return fail;
}

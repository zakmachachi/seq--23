// The audio input pathway can be parked: in a firmware built with
// -DKICK_AUDIO_IN=0, whatever arrives at the two inputs, and whatever the
// EXT IN and EXT KICK CCs say, the output is bit for bit the kick alone.
// run.sh builds this file both ways and compares the two renders of the kick
// alone: the pathway, on or parked, does not change the kick.
//
// Usage: parked <file>   writes the kick-alone render (raw floats) to <file>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
#define main firmware_main
#include "../../daisy-kick/midi_oled_monitor.cpp"
#undef main
#include "../../include/ExtInProtocol.h"
namespace daisy { uint32_t System::now_ms = 0; }
static GPIO_TypeDef gpio_storage{};
static USART_TypeDef uart_storage{};
GPIO_TypeDef* GPIOC = &gpio_storage;
USART_TypeDef* USART3 = &uart_storage;

static void Midi(int a, int b, int c){ ProcessMidiByte(a); ProcessMidiByte(b); ProcessMidiByte(c); }
static void CC(uint8_t key, int v){ Midi(0xb0 | MIDI_CHANNEL_KICK, key, v); }

// 4 s of kicks every 400 ms with Mackie at 100, a tone of the given level at
// both inputs, the EXT IN compressor on or off, EXT KICK asked for or not.
static std::vector<float> Session(double tone, bool ext_in_on, bool ext_kick)
{
    ext_sidechain = ExtSidechainCompressor();
    try{ firmware_main(); }catch(const daisy::HostAudioStarted&){}
    kick_trigger_pending = false; perf_quarter_note_ms = 60000.f / 150.f;
    daisy::System::now_ms = 0;
    CC(CC_KICK_COMP_AMOUNT, 0); CC(CC_KICK_COMP_ENABLE, 0); CC(CC_MIX_LINE_GAIN, 64);
    CC(CC_CHARACTER_MODEL, 0); CC(CC_MACKIE_AMOUNT, 100);
    CC(extin::ENABLE, ext_in_on ? 127 : 0); CC(extin::DEPTH, 127); CC(extin::RATIO, 127); CC(extin::LEVEL, 127);
    CC(extin::SC_HPF, 64);
    CC(CC_MIX_EXT_KICK_MODE, ext_kick ? 127 : 0);
    std::vector<float> out_all;
    float a[2], b[2], l[2], r[2];
    const float* in[2] = {a, b}; float* out[2] = {l, r};
    for(size_t n = 0; n < 48000 * 4; n += 2)
    {
        if(n % 19200 == 0) Midi(0x90 | MIDI_CHANNEL_KICK, 36, 110);
        if(n % 19200 == 9600) Midi(0x80 | MIDI_CHANNEL_KICK, 36, 0);
        for(int i = 0; i < 2; ++i)
            a[i] = b[i] = float(tone * sin(2 * 3.14159265358979 * 997 * double(n + i) / 48000.0));
        hw.callback(in, out, 2);
        out_all.push_back(l[0]); out_all.push_back(l[1]);
        daisy::System::now_ms = uint32_t((n + 2) * 1000ull / 48000ull);
    }
    return out_all;
}
static size_t Differ(const std::vector<float>& x, const std::vector<float>& y)
{
    size_t n = 0; for(size_t i = 0; i < x.size(); ++i) if(x[i] != y[i]) ++n; return n;
}
int main(int argc, char** argv)
{
    const std::vector<float> alone = Session(0.0, false, false);
    double peak = 0; for(float v : alone) peak = fmax(peak, fabs(v));
    if(argc > 1){ FILE* f = fopen(argv[1], "wb"); fwrite(alone.data(), sizeof(float), alone.size(), f); fclose(f); }
    if(KICK_AUDIO_IN){ printf("(pathway on: kick-alone render written, peak %.3f)\n", peak); return 0; }
    int fail = 0;
    const size_t tone = Differ(alone, Session(0.9, false, false));
    const size_t comp = Differ(alone, Session(0.9, true, false));
    const size_t extkick = Differ(alone, Session(0.9, true, true));
    const bool ok = peak > 0.3 && tone == 0 && comp == 0 && extkick == 0;
    printf("%s  parked: with a loud tone at both inputs the output is the kick alone, sample for sample "
           "(samples that differ: tone %zu, EXT IN compressor on %zu, EXT KICK asked for %zu; kick peak %.3f)\n",
           ok ? "PASS" : "FAIL", tone, comp, extkick, peak);
    fail |= !ok;
    return fail;
}

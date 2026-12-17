// GESTALT belongs to the audio input only, and the input joins the kick at
// the bus compressor. In the production audio callback, 2-sample blocks, the
// real wave tables:
//   1. Nothing at the input: the kick leaves the Seed bit for bit the same
//      whatever GESTALT is set to (never touched, the mode's defaults, RADS
//      and PUMP full on with TABLE moving, on and then off), compressor off
//      and on.
//   2. A tone at the input: heard, untouched at the mode's defaults, changed
//      with RADS and PUMP on.
//   3. The input goes through the bus compressor: at unity with it off,
//      turned down with it on, and a kick turns the input down with it.
//   4. GESTALT's own compressor hears the kick: each strike brings the input
//      down and it swells back before the next (the pump). Without a kick
//      it only levels.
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
extern "C" const unsigned char* gestalt_raw_tables(void);

static uint64_t g_samples = 0;
static void Midi(int a, int b, int c){ ProcessMidiByte(a); ProcessMidiByte(b); ProcessMidiByte(c); }
static void CC(uint8_t key, int v){ Midi(0xb0 | MIDI_CHANNEL_KICK, key, v); }

// settings: 0 never touched, 1 the mode's defaults (as SEQ-23 sends them on
// entering EXT RADS), 2 everything on, 3 on and then switched off (leaving),
// 4 PUMP alone: COMP 80 with the fastest release.
// comp: bus compressor amount, 0 = off.
static std::vector<float> Session(int settings, double tone, int comp = 0, bool kicks = true)
{
    gestalt_engine.~Engine(); new(&gestalt_engine) gestalt::Engine();
    try{ firmware_main(); }catch(const daisy::HostAudioStarted&){}
    kick_trigger_pending = false; perf_quarter_note_ms = 60000.f / 150.f;
    g_samples = 0; daisy::System::now_ms = 0;
    gestalt_engine.SetTables(gestalt_raw_tables());
    CC(CC_KICK_COMP_AMOUNT, comp); CC(CC_KICK_COMP_ENABLE, comp ? 127 : 0); CC(CC_MIX_LINE_GAIN, 64);
    if(settings == 1){ CC(11,0);CC(12,0);CC(13,24);CC(14,127);CC(15,127);CC(16,0);CC(17,64);CC(18,0);CC(19,64); }
    if(settings == 4){ CC(11,0);CC(12,0);CC(13,24);CC(14,127);CC(15,127);CC(16,80);CC(17,0);CC(18,0);CC(19,64); }
    else if(settings >= 2){ CC(11,2);CC(12,44);CC(13,70);CC(14,60);CC(15,127);CC(16,110);CC(17,100);CC(18,100);CC(19,90); }
    std::vector<float> bus;
    float input[2], silence[2] = {0, 0}, l[2], r[2];
    const float* in[2] = {input, silence}; float* out[2] = {l, r};
    for(unsigned n = 0; n < 48000 * 6; n += 2)
    {
        if(kicks && n % 19200 == 0) Midi(0x90 | MIDI_CHANNEL_KICK, 36 + (n / 19200) % 5, 110);   // a kick every 400 ms
        if(kicks && n % 19200 == 9600) Midi(0x80 | MIDI_CHANNEL_KICK, 36 + (n / 19200) % 5, 0);
        if(n == 96000 && (settings == 2 || settings == 3)) CC(12, 99);                                    // TABLE moves mid-session
        if(n == 144000 && settings == 3){ CC(11,0);CC(12,0);CC(16,0);CC(18,0);CC(19,64); }
        for(int i = 0; i < 2; ++i) input[i] = float(tone * sin(2 * 3.14159265358979 * 440 * double(g_samples + i) / 48000.0));
        gestalt_engine.Sync();
        hw.callback(in, out, 2);
        bus.push_back(l[0]); bus.push_back(l[1]);
        g_samples += 2; daisy::System::now_ms = uint32_t(g_samples * 1000ull / 48000ull);
    }
    return bus;
}
static size_t Differ(const std::vector<float>& a, const std::vector<float>& b)
{
    size_t n = 0; for(size_t i = 0; i < a.size(); ++i) if(a[i] != b[i]) ++n; return n;
}
static double Rms(const std::vector<float>& a, size_t from, size_t to)
{
    double s = 0; for(size_t i = from; i < to; ++i) s += double(a[i]) * a[i]; return sqrt(s / double(to - from));
}
static double Db(double a, double b){ return 20 * log10(a / b); }
int main()
{
    int fail = 0;
    // 1. nothing at the input
    for(int comp : {0, 100})
    {
        const std::vector<float> clean = Session(0, 0, comp);
        double peak = 0; for(float v : clean) peak = fmax(peak, fabs(v));
        const size_t d1 = Differ(clean, Session(1, 0, comp)), d2 = Differ(clean, Session(2, 0, comp)),
                     d3 = Differ(clean, Session(3, 0, comp));
        const bool ok = peak > 0.2 && d1 == 0 && d2 == 0 && d3 == 0;
        printf("%s  nothing at the input, compressor %s: kick peak %.3f, samples GESTALT changes: mode defaults %zu, RADS+PUMP on %zu, on then off %zu\n",
               ok ? "PASS" : "FAIL", comp ? "on " : "off", peak, d1, d2, d3);
        fail |= !ok;
    }
    // 2. a tone at the input
    {
        const std::vector<float> kick = Session(0, 0), tone = Session(0, 0.2), defaults = Session(1, 0.2), on = Session(2, 0.2);
        const size_t heard = Differ(tone, kick), same = Differ(tone, defaults), changed = Differ(tone, on);
        const bool ok = heard > tone.size() / 2 && same == 0 && changed > tone.size() / 2;
        printf("%s  tone at the input: heard (%zu of %zu samples differ from the kick alone), untouched at the mode's defaults (%zu differ), changed with RADS+PUMP on (%zu differ)\n",
               ok ? "PASS" : "FAIL", heard, tone.size(), same, changed);
        fail |= !ok;
    }
    // 3. the input passes the bus compressor
    {
        const size_t a = 48000 * 4, b = 48000 * 6;
        const double off = Rms(Session(0, 0.5, 0, false), a, b), on = Rms(Session(0, 0.5, 127, false), a, b);
        // with kicks: the tone between two strikes against the tone during one
        const std::vector<float> withKick = Session(0, 0.05, 127, true), kickOnly = Session(0, 0, 127, true);
        std::vector<float> rest(withKick.size());
        for(size_t i = 0; i < rest.size(); ++i) rest[i] = withKick[i] - kickOnly[i];
        const size_t hit = 19200 * 12;                       // a strike at 4.8 s
        const double during = Rms(rest, hit + 960, hit + 3840), before = Rms(rest, hit - 2880, hit - 480);
        const bool ok = fabs(Db(off, 0.5 / sqrt(2.0))) < 0.05 && Db(on, off) < -1.0 && Db(during, before) < -1.0;
        printf("%s  the input goes through the bus compressor: tone alone %.2f dB from unity with it off, %.2f dB with it on; under a kick the tone moves %.2f dB\n",
               ok ? "PASS" : "FAIL", Db(off, 0.5 / sqrt(2.0)), Db(on, off), Db(during, before));
        fail |= !ok;
    }
    // 4. the kick pumps the input through GESTALT's compressor
    {
        const std::vector<float> kickOnly = Session(4, 0), withKick = Session(4, 0.2), alone = Session(4, 0.2, 0, false);
        std::vector<float> rest(withKick.size());
        for(size_t i = 0; i < rest.size(); ++i) rest[i] = withKick[i] - kickOnly[i];
        const size_t hit = 19200 * 12;                       // a strike at 4.8 s
        const double ducked = Rms(rest, hit + 480, hit + 2400), back = Rms(rest, hit + 14400, hit + 18720);
        const double steady = Db(Rms(alone, hit + 480, hit + 2400), Rms(alone, hit + 14400, hit + 18720));
        const bool ok = Db(ducked, back) < -6.0 && fabs(steady) < 0.1 && Differ(kickOnly, Session(0, 0)) == 0;
        printf("%s  PUMP COMP 80 on a steady tone: a kick takes it down %.1f dB and it swells back before the next; without a kick it stays level (%.2f dB); the kick itself is unchanged\n",
               ok ? "PASS" : "FAIL", Db(ducked, back), steady);
        fail |= !ok;
    }
    return fail;
}

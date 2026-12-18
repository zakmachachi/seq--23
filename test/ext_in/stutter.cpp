// EXT IN stutter (pad 5, heldfx::EXT_STUTTER): the quarter-note beat repeat
// on the audio input, in the production audio callback (2-sample blocks),
// driven with the MIDI the SEQ-23 sends. ROUTE is bypass and no kick plays
// unless a check says otherwise, so the output is the stutter's own output.
//   1. Not held: the output is the input, sample for sample.
//   2. Held, MIDI clock running at 150 BPM: from 3 ms after the press the
//      output is the input one beat (19200 samples) earlier, and from one
//      beat after the press it is its own output one beat earlier, for as
//      long as the pad is down. The press is in the middle of a beat.
//   3. Nothing clicks: going in, at the loop point and coming out, the
//      output never moves faster from one sample to the next than the two
//      signals it is fading between could.
//   4. Released: 3 ms later the output is the input again, sample for sample.
//   5. Pressed again half a beat after a release: what repeats is the last
//      beat that was heard.
//   6. Transport stopped, no clock: the loop is one beat of the last tempo.
//   7. The beat is measured from the clock: at 137 BPM with every clock tick
//      up to 1 ms late, the loop is within 0.25 ms of one beat. (The
//      firmware's own tempo figure, from millisecond timestamps, is not.)
//   8. The pad's hold is a lease: if the sequencer stops renewing it, the
//      input comes back by itself.
//   9. The kick is untouched: with nothing at the input the output with the
//      pad held is the output without, sample for sample.
//  10. The loop is ducked by the kick like the live input: with the EXT IN
//      compressor on, the repeated audio is turned down on each kick.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <vector>
#define KICK_AUDIO_IN 1
#define main firmware_main
#include "../../daisy-kick/midi_oled_monitor.cpp"
#undef main
namespace daisy { uint32_t System::now_ms = 0; }
static GPIO_TypeDef gpio_storage{};
static USART_TypeDef uart_storage{};
GPIO_TypeDef* GPIOC = &gpio_storage;
USART_TypeDef* USART3 = &uart_storage;

static void Midi(int a, int b, int c){ ProcessMidiByte(a); ProcessMidiByte(b); ProcessMidiByte(c); }
static void CC(uint8_t key, int v){ Midi(0xb0 | MIDI_CHANNEL_KICK, key, v); }

// A source that never repeats from beat to beat: two tones that are not
// multiples of the beat rate, with a slow swell.
static float Source(size_t n)
{
    const double t = double(n) / 48000.0;
    return float((0.20 + 0.08 * sin(2 * M_PI * 0.37 * t)) * sin(2 * M_PI * 223.7 * t) +
                 0.07 * sin(2 * M_PI * 1361.3 * t));
}
struct Session
{
    double bpm = 150; bool clock = true, kicks = false, compressor = false, silent = false;
    int route = extin::ROUTE_BYPASS; unsigned jitter = 0;   // samples a clock tick may be late
    size_t length = 48000 * 8;
    std::function<void(size_t)> at = [](size_t){};
    std::vector<float> in, out;
    unsigned seed = 12345;
    void Run()
    {
        ext_sidechain = ExtSidechainCompressor();
        try{ firmware_main(); }catch(const daisy::HostAudioStarted&){}
        kick_trigger_pending = false; perf_quarter_note_ms = float(60000.0 / bpm);
        daisy::System::now_ms = 0;
        CC(CC_KICK_COMP_AMOUNT, 0); CC(CC_KICK_COMP_ENABLE, 0); CC(CC_MIX_LINE_GAIN, 64);
        CC(extin::ENABLE, compressor ? 127 : 0); CC(extin::DEPTH, extin::DEFAULT_DEPTH);
        CC(extin::RATIO, extin::DEFAULT_RATIO); CC(extin::ATTACK, extin::DEFAULT_ATTACK);
        CC(extin::RELEASE, extin::DEFAULT_RELEASE); CC(extin::LEVEL, extin::DEFAULT_LEVEL);
        CC(extin::SC_HPF, extin::DEFAULT_SC_HPF);
        CC(extin::ROUTE, route);
        if(clock) ProcessMidiByte(0xfa);
        const double tick = 48000.0 * 60.0 / bpm / 24.0;
        size_t ticks = 0; size_t due = 0;
        const size_t beat = size_t(48000.0 * 60.0 / bpm + 0.5);
        for(size_t n = 0; n < length; n += 2)
        {
            if(clock && n >= due)
            {
                ProcessMidiByte(0xf8); ++ticks;
                seed = seed * 1664525u + 1013904223u;
                due = size_t(double(ticks) * tick) + (jitter ? (seed >> 8) % (jitter + 1) : 0);
            }
            if(kicks && n % beat == 0) Midi(0x90 | MIDI_CHANNEL_KICK, 36, 110);
            if(kicks && n % beat == beat / 2) Midi(0x80 | MIDI_CHANNEL_KICK, 36, 0);
            at(n);
            float a[2] = {silent ? 0.f : Source(n), silent ? 0.f : Source(n + 1)}, z[2] = {0, 0}, l[2], r[2];
            const float* i2[2] = {a, z}; float* o2[2] = {l, r};
            hw.callback(i2, o2, 2);
            in.push_back(a[0]); in.push_back(a[1]); out.push_back(l[0]); out.push_back(l[1]);
            daisy::System::now_ms = uint32_t((n + 2) * 1000ull / 48000ull);
        }
    }
};
static void Hold(bool down){ CC(heldfx::LAYERS, down ? heldfx::EXT_STUTTER : 0); }
static void Renew(){ CC(heldfx::KEEPALIVE, 127); }
static size_t Differ(const std::vector<float>& a, const std::vector<float>& b, size_t from, size_t to, long shift = 0)
{
    size_t n = 0; for(size_t i = from; i < to; ++i) if(a[i] != b[size_t(long(i) + shift)]) ++n; return n;
}
static double MaxStep(const std::vector<float>& x, size_t from, size_t to)
{
    double m = 0; for(size_t i = from + 1; i < to; ++i) m = fmax(m, fabs(double(x[i]) - x[i - 1])); return m;
}
static double Rms(const std::vector<float>& x, size_t from, size_t to)
{
    double s = 0; for(size_t i = from; i < to; ++i) s += double(x[i]) * x[i]; return sqrt(s / double(to - from));
}
int main()
{
    int fail = 0;
    const size_t BEAT = 19200, FADE = ExtStutter::FADE;
    const size_t PRESS = BEAT * 6 + 7000, RELEASE = PRESS + BEAT * 5 + 3000;   // mid-beat
    // 1. not held
    {
        Session s; s.Run();
        // from 100 ms in: the route's own 5 ms fade to the bypass comes first
        const size_t d = Differ(s.out, s.in, 4800, s.out.size());
        const bool ok = d == 0;
        printf("%s  not held: the output is the input (%zu samples differ)\n", ok ? "PASS" : "FAIL", d);
        fail |= !ok;
    }
    // 2, 3, 4. held with the clock running
    {
        Session s; s.length = 48000 * 7;
        s.at = [&](size_t n){ if(n == PRESS) Hold(true); if(n > PRESS && n < RELEASE && n % 4800 == 0) Renew(); if(n == RELEASE) Hold(false); };
        s.Run();
        const size_t first = Differ(s.out, s.in, PRESS + FADE + 2, PRESS + BEAT, -long(BEAT));
        const size_t later = Differ(s.out, s.out, PRESS + BEAT + FADE + 2, RELEASE, -long(BEAT));
        const size_t live = Differ(s.out, s.in, PRESS + FADE + 2, RELEASE);
        const bool ok2 = first == 0 && later == 0 && ext_stutter.delay == BEAT && live > (RELEASE - PRESS) / 2;
        printf("%s  held at 150 BPM, pressed mid-beat: the first pass is the input one beat back (%zu samples differ), every later pass is the pass before (%zu differ); loop %u samples for a beat of %zu\n",
               ok2 ? "PASS" : "FAIL", first, later, unsigned(ext_stutter.delay), BEAT);
        fail |= !ok2;
        const double source = MaxStep(s.in, 0, s.in.size());
        const double going_in = MaxStep(s.out, PRESS - 10, PRESS + FADE + 10);
        const double loop_point = MaxStep(s.out, PRESS + BEAT - 10, PRESS + BEAT * 4 + FADE + 10);
        const double coming_out = MaxStep(s.out, RELEASE - 10, RELEASE + FADE + 10);
        const bool ok3 = going_in < 1.5 * source && loop_point < 1.5 * source && coming_out < 1.5 * source;
        printf("%s  no click: the biggest step between two samples is %.4f going in, %.4f across three loop points, %.4f coming out (the source's own biggest step: %.4f)\n",
               ok3 ? "PASS" : "FAIL", going_in, loop_point, coming_out, source);
        fail |= !ok3;
        const size_t back = Differ(s.out, s.in, RELEASE + FADE + 2, s.out.size());
        const bool ok4 = back == 0;
        printf("%s  released: from 3 ms later the output is the input again (%zu samples differ)\n", ok4 ? "PASS" : "FAIL", back);
        fail |= !ok4;
    }
    // 5. pressed again half a beat after the release
    {
        const size_t AGAIN = RELEASE + BEAT / 2;
        Session s; s.length = AGAIN + BEAT * 3;
        s.at = [&](size_t n){ if(n == PRESS || n == AGAIN) Hold(true); if(n > PRESS && n % 4800 == 0) Renew(); if(n == RELEASE) Hold(false); };
        s.Run();
        const size_t d = Differ(s.out, s.out, AGAIN + FADE + 2, s.out.size(), -long(BEAT));
        const bool ok = d == 0;
        printf("%s  pressed again half a beat after a release: the output is what was heard one beat earlier, loop and input alike (%zu samples differ)\n", ok ? "PASS" : "FAIL", d);
        fail |= !ok;
    }
    // 6. no clock
    {
        Session s; s.clock = false; s.bpm = 128; s.length = 48000 * 5;
        const size_t beat = size_t(48000.0 * 60.0 / 128 + 0.5), press = 96000 + 5000;
        s.at = [&](size_t n){ if(n == press) Hold(true); if(n > press && n % 4800 == 0) Renew(); };
        s.Run();
        const size_t d = Differ(s.out, s.in, press + FADE + 2, press + beat, -long(beat));
        const bool ok = d == 0 && ext_stutter.delay == beat;
        printf("%s  transport stopped, no clock, last tempo 128 BPM: the loop is %u samples (one beat is %zu), %zu samples differ from the input one beat back\n",
               ok ? "PASS" : "FAIL", unsigned(ext_stutter.delay), beat, d);
        fail |= !ok;
    }
    // 7. the beat is measured from the clock
    {
        Session s; s.bpm = 137; s.jitter = 48; s.length = 48000 * 8;
        const double beat = 48000.0 * 60.0 / 137.0;
        s.at = [&](size_t n){ if(n == 48000 * 6) Hold(true); if(n > 48000 * 6 && n % 4800 == 0) Renew(); };
        s.Run();
        const double off = fabs(double(ext_stutter.delay) - beat);
        const double figure = fabs(double(perf_quarter_note_ms) * 48.0 - beat);
        const bool ok = off <= 12.0;
        printf("%s  137 BPM, clock ticks up to 1 ms late: the loop is %u samples for a beat of %.1f (%.2f ms off; the firmware's tempo figure is %.2f ms off)\n",
               ok ? "PASS" : "FAIL", unsigned(ext_stutter.delay), beat, off / 48.0, figure / 48.0);
        fail |= !ok;
    }
    // 8. the hold is a lease
    {
        Session s; s.length = 48000 * 7;
        s.at = [&](size_t n){ if(n == PRESS) Hold(true); };   // never renewed, never released
        s.Run();
        const size_t held = Differ(s.out, s.in, PRESS + FADE + 2, PRESS + 24000);
        const size_t after = Differ(s.out, s.in, PRESS + 48000 + FADE + 2, s.out.size());
        const bool ok = held > 12000 && after == 0;
        printf("%s  the sequencer stops renewing the hold: the input is back within a second (%zu samples differ after it)\n", ok ? "PASS" : "FAIL", after);
        fail |= !ok;
    }
    // 9. the kick is untouched
    {
        Session a, b; a.silent = b.silent = true; a.kicks = b.kicks = true; a.route = b.route = extin::ROUTE_IN_USE;
        b.at = [&](size_t n){ if(n == PRESS) Hold(true); if(n > PRESS && n % 4800 == 0) Renew(); };
        a.Run(); b.Run();
        double peak = 0; for(float v : a.out) peak = fmax(peak, fabs(v));
        const size_t d = Differ(a.out, b.out, 0, a.out.size());
        const bool ok = d == 0 && peak > 0.2;
        printf("%s  the kick is untouched: nothing at the input, output samples that change with the pad held %zu (kick peak %.3f)\n", ok ? "PASS" : "FAIL", d, peak);
        fail |= !ok;
    }
    // 10. the kick ducks the loop
    {
        Session s; s.kicks = true; s.compressor = true; s.route = extin::ROUTE_IN_USE; s.length = 48000 * 7;
        s.at = [&](size_t n){ if(n == PRESS) Hold(true); if(n > PRESS && n % 4800 == 0) Renew(); };
        Session k = s; k.silent = true; k.at = [](size_t){};
        s.Run(); k.Run();
        std::vector<float> ext(s.out.size());
        for(size_t i = 0; i < ext.size(); ++i) ext[i] = s.out[i] - k.out[i];
        const size_t hit = BEAT * 12;                        // a kick well into the hold
        const double ducked = Rms(ext, hit + 480, hit + 1920), back = Rms(ext, hit + BEAT - 2400, hit + BEAT - 240);
        const double db = 20 * log10(ducked / back);
        const bool ok = db < -3.0;
        printf("%s  EXT IN compressor on, pad held: on the kick the loop is at %.1f dB against its level before the next one\n", ok ? "PASS" : "FAIL", db);
        fail |= !ok;
    }
    return fail;
}

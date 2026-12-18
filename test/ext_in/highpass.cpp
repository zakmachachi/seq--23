// EXT IN high-pass (extin::HPF, K5 press on the SEQ-23's EXT IN page): 90 Hz,
// 48 dB per octave, the first thing in the audio input's chain. Run in the
// production audio callback (2-sample blocks) with the MIDI the SEQ-23
// sends. ROUTE is bypass and no kick plays unless a check says otherwise, so
// the output is the input's chain alone.
//   1. Off: the output is the input, sample for sample (from 100 ms in: the
//      route's own 5 ms fade to bypass comes first), and the filter
//      processes no samples at all.
//   2. On: 3 dB down at 90 Hz, at least 47 dB down at 45 Hz (an octave
//      below), within 0.1 dB at 180 Hz and above.
//   3. On: a 1 kHz tone comes out as a double-precision copy of the same
//      filter makes it, to better than 110 dB below the tone.
//   4. Switched on and off in the middle of a signal with bass in it:
//      nothing clicks. The output never moves faster from one sample to the
//      next than the two signals it is fading between could.
//   5. Off again: 10 ms after the switch the output is the input, sample for
//      sample, and the filter has stopped.
//   6. It is first in the chain on the compressor's route too: with ROUTE in
//      use, a 45 Hz tone at the input is at least 47 dB down at the output.
//   7. The kick is untouched: with nothing at the input the output with the
//      high-pass on is the output with it off, sample for sample.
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

struct Session
{
    std::function<float(size_t)> source = [](size_t){ return 0.f; };
    std::function<void(size_t)> at = [](size_t){};
    int route = extin::ROUTE_BYPASS; bool kicks = false, hpf = false;
    size_t length = 48000 * 2;
    std::vector<float> in, out;
    void Run()
    {
        ext_sidechain = ExtSidechainCompressor();
        try{ firmware_main(); }catch(const daisy::HostAudioStarted&){}
        kick_trigger_pending = false; daisy::System::now_ms = 0;
        CC(CC_KICK_COMP_AMOUNT, 0); CC(CC_KICK_COMP_ENABLE, 0); CC(CC_MIX_LINE_GAIN, 64);
        CC(extin::ENABLE, 0); CC(extin::LEVEL, extin::DEFAULT_LEVEL); CC(extin::ROUTE, route);
        CC(extin::HPF, hpf ? 127 : 0);
        for(size_t n = 0; n < length; n += 2)
        {
            if(kicks && n % 19200 == 0) Midi(0x90 | MIDI_CHANNEL_KICK, 36, 110);
            if(kicks && n % 19200 == 9600) Midi(0x80 | MIDI_CHANNEL_KICK, 36, 0);
            at(n);
            float a[2] = {source(n), source(n + 1)}, z[2] = {0, 0}, l[2], r[2];
            const float* i2[2] = {a, z}; float* o2[2] = {l, r};
            hw.callback(i2, o2, 2);
            in.push_back(a[0]); in.push_back(a[1]); out.push_back(l[0]); out.push_back(l[1]);
            daisy::System::now_ms = uint32_t((n + 2) * 1000ull / 48000ull);
        }
    }
};
static std::function<float(size_t)> Tone(double hz, double level = 0.25)
{
    return [=](size_t n){ return float(level * sin(2 * M_PI * hz * double(n) / 48000.0)); };
}
static double Rms(const std::vector<float>& x, size_t from, size_t to)
{
    double s = 0; for(size_t i = from; i < to; ++i) s += double(x[i]) * x[i]; return sqrt(s / double(to - from));
}
static double MaxStep(const std::vector<float>& x, size_t from, size_t to)
{
    double m = 0; for(size_t i = from + 1; i < to; ++i) m = fmax(m, fabs(double(x[i]) - x[i - 1])); return m;
}
// Output level over input level in dB for a tone, the second half of 2 s.
static double Gain(double hz, int route = extin::ROUTE_BYPASS)
{
    Session s; s.source = Tone(hz); s.hpf = true; s.route = route; s.Run();
    return 20 * log10(Rms(s.out, 48000, 96000) / Rms(s.in, 48000, 96000) + 1e-30);
}
// The same filter in double precision.
struct Reference
{
    double ic1[4] = {}, ic2[4] = {};
    double Process(double x)
    {
        const double g = tan(M_PI * 90.0 / 48000.0);
        for(int i = 0; i < 4; ++i)
        {
            const double k = 2 * cos((2 * i + 1) * M_PI / 16.0);
            const double a1 = 1 / (1 + g * (g + k)), a2 = g * a1, a3 = g * a2;
            const double v3 = x - ic2[i], v1 = a1 * ic1[i] + a2 * v3, v2 = ic2[i] + a2 * ic1[i] + a3 * v3;
            ic1[i] = 2 * v1 - ic1[i]; ic2[i] = 2 * v2 - ic2[i];
            x = x - k * v1 - v2;
        }
        return x;
    }
};
int main()
{
    int fail = 0; bool ok;
    // A source with bass in it: 55 Hz well below the corner, plus mids.
    auto Bassy = [](size_t n){ const double t = double(n) / 48000.0;
        return float(0.30 * sin(2 * M_PI * 55.0 * t) + 0.10 * sin(2 * M_PI * 440.0 * t) + 0.04 * sin(2 * M_PI * 3100.0 * t)); };
    // 1
    {
        const unsigned long before = ext_input_highpass.runs;
        Session s; s.source = Bassy; s.Run();
        size_t differ = 0; for(size_t i = 4800; i < s.in.size(); ++i) differ += s.in[i] != s.out[i];
        ok = differ == 0 && ext_input_highpass.runs == before;
        printf("%s  off: %zu of %zu output samples differ from the input; the filter processed %lu samples\n",
               ok ? "PASS" : "FAIL", differ, s.in.size() - 4800, ext_input_highpass.runs - before);
        fail |= !ok;
    }
    // 2
    {
        const double g45 = Gain(45), g90 = Gain(90), g180 = Gain(180), g1k = Gain(1000), g10k = Gain(10000);
        ok = fabs(g90 + 3.01) < 0.1 && g45 <= -47.0 && fabs(g180) < 0.1 && fabs(g1k) < 0.01 && fabs(g10k) < 0.01;
        printf("%s  on: %.2f dB at 90 Hz, %.1f dB at 45 Hz, %.3f dB at 180 Hz, %.4f dB at 1 kHz, %.4f dB at 10 kHz\n",
               ok ? "PASS" : "FAIL", g90, g45, g180, g1k, g10k);
        fail |= !ok;
    }
    // 3
    {
        Session s; s.source = Tone(1000, 0.1); s.hpf = true; s.Run();
        Reference ref; double err = 0, sig = 0;
        for(size_t i = 0; i < s.in.size(); ++i)
        {
            const double want = ref.Process(s.in[i]);
            if(i < 4800) continue;      // the 10 ms fade in, and then some
            err += (s.out[i] - want) * (s.out[i] - want); sig += want * want;
        }
        const double db = 10 * log10(err / sig + 1e-30);
        ok = db < -110.0;
        printf("%s  on, 1 kHz tone: the difference from the same filter in double precision is %.1f dB below the tone\n", ok ? "PASS" : "FAIL", -db);
        fail |= !ok;
    }
    // 4, 5
    {
        const size_t ON = 30001, OFF = 60001;      // odd on purpose: mid-cycle
        Session s; s.source = Bassy;
        s.at = [&](size_t n){ if(n == (ON & ~size_t(1))) CC(extin::HPF, 127); if(n == (OFF & ~size_t(1))) CC(extin::HPF, 0); };
        const unsigned long before = ext_input_highpass.runs;
        s.Run(); const unsigned long runs_end = ext_input_highpass.runs - before;
        // What the filter alone would give from the moment it starts (it starts from rest).
        std::vector<float> filtered(s.in.size(), 0.f);
        { ExtInputHighPass f; f.Reset(48000.f, 90.f); const size_t on = ON & ~size_t(1);
          for(size_t i = on; i < s.in.size(); ++i) filtered[i] = f.Process(s.in[i], true); }
        const size_t on = ON & ~size_t(1), off = OFF & ~size_t(1);
        const double in_step = MaxStep(s.in, 0, s.in.size()), f_step = MaxStep(filtered, on, off + 480);
        const double going_in = MaxStep(s.out, on - 2, on + 500), coming_out = MaxStep(s.out, off - 2, off + 500);
        // The fade moves between two signals up to `gap` apart in 480 samples (steepest 1.5/480 of it per sample).
        double gap = 0; for(size_t i = on; i < off + 480; ++i) gap = fmax(gap, fabs(double(s.in[i]) - filtered[i]));
        const double bound = fmax(in_step, f_step) + gap * 1.5 / 480.0;
        ok = going_in <= bound && coming_out <= bound;
        printf("%s  switched on and off mid-signal: largest sample-to-sample move %.4f going in, %.4f coming out; the input's own is %.4f, the filtered input's %.4f (limit %.4f)\n",
               ok ? "PASS" : "FAIL", going_in, coming_out, in_step, f_step, bound);
        fail |= !ok;
        size_t differ = 0; for(size_t i = off + 480; i < s.in.size(); ++i) differ += s.in[i] != s.out[i];
        size_t filtered_differs = 0; for(size_t i = on + 480; i < off; ++i) filtered_differs += s.out[i] != filtered[i];
        ok = differ == 0 && runs_end == (off - on) + 480 && filtered_differs == 0;
        printf("%s  off again: from 10 ms after the switch %zu output samples differ from the input; the filter ran for %lu samples (on for %zu, then the 10 ms fade); while on, %zu samples differ from the filter's own output\n",
               ok ? "PASS" : "FAIL", differ, runs_end, off - on, filtered_differs);
        fail |= !ok;
    }
    // 6
    {
        const double g = Gain(45, extin::ROUTE_IN_USE), pass = Gain(1000, extin::ROUTE_IN_USE);
        ok = g <= -47.0 && fabs(pass) < 0.05;
        printf("%s  ROUTE in use (the compressor's route): %.1f dB at 45 Hz, %.3f dB at 1 kHz\n", ok ? "PASS" : "FAIL", g, pass);
        fail |= !ok;
    }
    // 7
    {
        Session a, b; a.kicks = b.kicks = true; b.hpf = true; a.Run(); b.Run();
        size_t differ = 0; for(size_t i = 0; i < a.out.size(); ++i) differ += a.out[i] != b.out[i];
        ok = differ == 0 && Rms(a.out, 0, a.out.size()) > 0.01;
        printf("%s  kick alone, high-pass on against off: %zu of %zu output samples differ\n", ok ? "PASS" : "FAIL", differ, a.out.size());
        fail |= !ok;
    }
    return fail;
}

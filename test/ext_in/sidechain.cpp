// EXT IN sidechain compressor, in the production audio callback (2-sample
// blocks), set up with the MIDI CCs SEQ-23 sends (ExtInProtocol.h).
//   1. Off (power-on): the input passes at unity, and the output is bit for
//      bit what it is when the compressor's CCs were never sent.
//   2. The kick is never touched: with nothing at the input the output is
//      bit for bit the same whatever the compressor is set to, and with a
//      tone at the input the kick ahead of the mix is the same sample for
//      sample.
//   3. On: each kick turns the input down by what DEPTH and RATIO say, and
//      it comes back before the next kick. More DEPTH and more RATIO duck
//      further; a longer RELEASE comes back later; a longer ATTACK lets more
//      of the input through at the strike.
//   4. With no kick playing the input is not compressed at all: any level
//      passes at IN LEVEL. LEVEL 0 mutes, 100 is unity, 127 is +10.8 dB.
//   5. The duck follows a kick's hit, not its length: a kick that is still
//      loud when the next one arrives (DECAY at its top, with and without
//      Mackie at its top) ducks the input on the hit and lets it back as far
//      as a short one does before the next kick.
//   6. KICK GAIN is the kick's level, not the input's.
//   7. SC HPF. AUTO sits 3 times above the kick's note. With the compressor
//      at its hardest and a kick that never dies away, the input still comes
//      back before the next hit in AUTO; and with the high-pass at its
//      lowest, where the sub is heard in full, the steady kick stops
//      counting and the input is not held down either.
//   8. The gain does not ripple at the kick's pitch while a long kick rings.
//   9. ROUTE in use (SEQ-23 with channel 7 in EXT IN): no input gate. A
//      source at -50 dBFS, which the gate keeps out when the route is idle,
//      passes at unity, and so does one that drops from loud to quiet.
//  10. ROUTE bypass: the input reaches the output sample for sample, whatever
//      the compressor and IN LEVEL are set to, the compressor is not run,
//      and the kick is the same. Switching the bypass in and out does not
//      click.
//  11. Even work: in 2-sample blocks, as on the Seed, the gain computer runs
//      exactly once in every block, compressor on or off, kick or no kick
//      (it ran in one block out of eight: a 3 kHz burst of work, and bursts
//      at an audible rate reach the board's output as noise). In bypass it
//      does not run at all.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
// This test covers the audio input pathway, so it builds the firmware with
// the pathway on whatever the firmware's own default is.
#define KICK_AUDIO_IN 1
#define main firmware_main
#include "../../daisy-kick/midi_oled_monitor.cpp"
#undef main
namespace daisy { uint32_t System::now_ms = 0; }
static GPIO_TypeDef gpio_storage{};
static USART_TypeDef uart_storage{};
GPIO_TypeDef* GPIOC = &gpio_storage;
USART_TypeDef* USART3 = &uart_storage;

static uint64_t g_samples = 0;
static void Midi(int a, int b, int c){ ProcessMidiByte(a); ProcessMidiByte(b); ProcessMidiByte(c); }
static void CC(uint8_t key, int v){ Midi(0xb0 | MIDI_CHANNEL_KICK, key, v); }

struct Setup { int on = 0, depth = extin::DEFAULT_DEPTH, ratio = extin::DEFAULT_RATIO, attack = extin::DEFAULT_ATTACK,
               release = extin::DEFAULT_RELEASE, level = extin::DEFAULT_LEVEL; bool send = true;
               int hpf = extin::DEFAULT_SC_HPF, note = 36;
               int route = -1;                   // extin::ROUTE, sent only when set
               long bypass_from = -1, bypass_until = -1; // samples: ROUTE switched mid-session
               long quiet_from = -1;             // sample from which the tone is 30 dB down
               int decay = -1, mackie = -1;      // sent only when set (the long-kick check)
               int gain = 64; };                 // KICK GAIN (the last check)
struct Render { std::vector<float> out, kick, gain, in; float hpf_hz = 0; };
static const size_t PERIOD = 19200;            // a kick every 400 ms
static const size_t HIT = PERIOD * 12;         // the strike at 4.8 s

static Render Session(const Setup& s, double tone, bool kicks = true)
{
    ext_sidechain = ExtSidechainCompressor();
    try{ firmware_main(); }catch(const daisy::HostAudioStarted&){}
    kick_trigger_pending = false; perf_quarter_note_ms = 60000.f / 150.f;
    g_samples = 0; daisy::System::now_ms = 0;
    CC(CC_KICK_COMP_AMOUNT, 0); CC(CC_KICK_COMP_ENABLE, 0); CC(CC_MIX_LINE_GAIN, s.gain);
    if(s.decay >= 0) CC(CC_DECAY_ABSOLUTE, s.decay);
    if(s.mackie >= 0){ CC(CC_CHARACTER_MODEL, 0); CC(CC_MACKIE_AMOUNT, s.mackie); }
    if(s.send)
    {
        CC(extin::ENABLE, s.on ? 127 : 0); CC(extin::DEPTH, s.depth); CC(extin::RATIO, s.ratio);
        CC(extin::ATTACK, s.attack); CC(extin::RELEASE, s.release); CC(extin::LEVEL, s.level);
        CC(extin::SC_HPF, s.hpf);
    }
    if(s.route >= 0) CC(extin::ROUTE, s.route);
    Render r;
    float input[2], silence[2] = {0, 0}, l[2], rr[2];
    const float* in[2] = {input, silence}; float* out[2] = {l, rr};
    for(size_t n = 0; n < 48000 * 6; ++n)
    {
        if(kicks && n % PERIOD == 0) Midi(0x90 | MIDI_CHANNEL_KICK, s.note, 110);
        if(kicks && n % PERIOD == PERIOD / 2) Midi(0x80 | MIDI_CHANNEL_KICK, s.note, 0);
        if(long(n) == s.bypass_from) CC(extin::ROUTE, extin::ROUTE_BYPASS);
        if(long(n) == s.bypass_until) CC(extin::ROUTE, extin::ROUTE_IN_USE);
        const double amplitude = s.quiet_from >= 0 && long(n) >= s.quiet_from ? tone * 0.0316227766 : tone;
        input[0] = float(amplitude * sin(2 * 3.14159265358979 * 997 * double(g_samples) / 48000.0));
        // one sample at a time, to read the kick ahead of the mix every sample
        const float* in1[2] = {input, silence};
        hw.callback(in1, out, 1);
        r.out.push_back(l[0]); r.kick.push_back(ext_sidechain_key); r.gain.push_back(ext_sidechain.gain); r.in.push_back(input[0]);
        ++g_samples; daisy::System::now_ms = uint32_t(g_samples * 1000ull / 48000ull);
    }
    r.hpf_hz = ext_sidechain.HpfHz();
    return r;
}
static size_t Differ(const std::vector<float>& a, const std::vector<float>& b)
{
    size_t n = 0; for(size_t i = 0; i < a.size(); ++i) if(a[i] != b[i]) ++n; return n;
}
// Amplitude of the 997 Hz tone in [a, b).
static double Tone(const std::vector<float>& x, size_t a, size_t b)
{
    double re = 0, im = 0;
    for(size_t i = a; i < b; ++i){ const double w = 2 * 3.14159265358979 * 997 * double(i) / 48000.0; re += x[i] * cos(w); im += x[i] * sin(w); }
    return 2 * sqrt(re * re + im * im) / double(b - a);
}
static double Db(double a, double b){ return 20 * log10(fmax(a, 1e-12) / fmax(b, 1e-12)); }
// The tone's level relative to what went in, 5..40 ms after the strike (the
// duck) and 340..395 ms after it (just before the next kick).
static void Duck(const Setup& s, double& duck, double& back, double tone = 0.1)
{
    const Render r = Session(s, tone);
    duck = Db(Tone(r.out, HIT + 240, HIT + 1920), tone);
    back = Db(Tone(r.out, HIT + 16320, HIT + 18960), tone);
}
int main()
{
    int fail = 0;
    Setup off, never, on; never.send = false; on.on = 1;
    // 1. off
    {
        const Render a = Session(off, 0.1), b = Session(never, 0.1), alone = Session(off, 0.1, false);
        const double level = Db(Tone(alone.out, HIT, HIT + PERIOD), 0.1);
        const bool ok = Differ(a.out, b.out) == 0 && fabs(level) < 0.01;
        printf("%s  off: the input passes at unity (%.3f dB) and the output is the same as with the CCs never sent (%zu samples differ)\n",
               ok ? "PASS" : "FAIL", level, Differ(a.out, b.out));
        fail |= !ok;
    }
    // 2. the kick is never touched
    {
        Setup hard = on; hard.depth = 127; hard.ratio = 127; hard.attack = 0; hard.release = 0; hard.level = 127;
        const Render clean = Session(never, 0), a = Session(on, 0), b = Session(hard, 0);
        const Render tone = Session(hard, 0.3);
        double peak = 0; for(float v : clean.out) peak = fmax(peak, fabs(v));
        const bool ok = peak > 0.2 && Differ(clean.out, a.out) == 0 && Differ(clean.out, b.out) == 0 &&
                        Differ(clean.kick, tone.kick) == 0 && Differ(clean.out, tone.out) > clean.out.size() / 2;
        printf("%s  the kick is untouched: nothing at the input, output samples that change with the compressor on %zu, at its hardest %zu; with a tone at the input, kick samples ahead of the mix that change %zu (kick peak %.3f)\n",
               ok ? "PASS" : "FAIL", Differ(clean.out, a.out), Differ(clean.out, b.out), Differ(clean.kick, tone.kick), peak);
        fail |= !ok;
    }
    // 3. the duck
    {
        double d0, b0, d, b;
        Duck(on, d0, b0);
        bool ok = d0 < -5.0 && d0 > -12.0 && b0 > -2.0;
        printf("%s  defaults (threshold %.0f dBFS, %.1f:1, attack %.1f ms, release %.0f ms): a kick turns the input down %.1f dB; before the next kick it is back to %.1f dB\n",
               ok ? "PASS" : "FAIL", extin::ThresholdDb(on.depth), extin::Ratio(on.ratio), extin::AttackMs(on.attack),
               extin::ReleaseMs(on.release), d0, b0);
        fail |= !ok;
        Setup s = on; s.depth = 20; Duck(s, d, b); const double shallow = d;
        s = on; s.depth = 127; Duck(s, d, b); const double deep = d;
        ok = shallow > d0 + 3 && deep < d0 - 3;
        printf("%s  DEPTH 20 / default / 127: %.1f / %.1f / %.1f dB\n", ok ? "PASS" : "FAIL", shallow, d0, deep);
        fail |= !ok;
        s = on; s.ratio = 0; Duck(s, d, b); const double soft = d;
        s = on; s.ratio = 127; Duck(s, d, b); const double limit = d;
        ok = soft > d0 + 3 && limit < d0 - 1.5;
        printf("%s  RATIO 1.5:1 / default / limit: %.1f / %.1f / %.1f dB\n", ok ? "PASS" : "FAIL", soft, d0, limit);
        fail |= !ok;
        s = on; s.depth = 127; s.release = 0; Duck(s, d, b); const double fast = b;
        s = on; s.depth = 127; s.release = 127; Duck(s, d, b); const double slow = b;
        ok = fast > slow + 6;
        printf("%s  RELEASE 20 ms / 1 s (DEPTH 127): before the next kick the input is at %.1f / %.1f dB\n", ok ? "PASS" : "FAIL", fast, slow);
        fail |= !ok;
        // attack: the first 5 ms after the strike
        s = on; s.attack = 0; const Render quick = Session(s, 0.1);
        s = on; s.attack = 127; const Render late = Session(s, 0.1);
        const double q = Db(Tone(quick.out, HIT + 48, HIT + 480), 0.1), l = Db(Tone(late.out, HIT + 48, HIT + 480), 0.1);
        ok = l > q + 3;
        printf("%s  ATTACK 0.5 ms / 50 ms: the input in the first 10 ms of the kick is at %.1f / %.1f dB\n", ok ? "PASS" : "FAIL", q, l);
        fail |= !ok;
    }
    // 4. no kick: no compression, IN LEVEL
    {
        Setup s = on; s.depth = 127; s.ratio = 127;
        const Render loud = Session(s, 0.8, false);
        Setup never_level = never;
        const bool exact = Differ(loud.out, Session(never_level, 0.8, false).out) == 0;
        s.level = 0; const double mute = Tone(Session(s, 0.2, false).out, HIT, HIT + PERIOD);
        s.level = 127; const double up = Db(Tone(Session(s, 0.2, false).out, HIT, HIT + PERIOD), 0.2);
        s.level = 70; const double down = Db(Tone(Session(s, 0.2, false).out, HIT, HIT + PERIOD), 0.2);
        const bool ok = exact && mute == 0.0 && fabs(up - 10.8) < 0.05 && fabs(down + 12.0) < 0.05;
        printf("%s  no kick: a loud input passes bit for bit with the compressor at its hardest; LEVEL 0 is silent, 70 is %.2f dB, 127 is %.2f dB\n",
               ok ? "PASS" : "FAIL", down, up);
        fail |= !ok;
    }
    // 5. a long kick lets the input back
    {
        double d0, b0;
        Duck(on, d0, b0);
        for(int mackie : {0, 127})
        {
            Setup s = on; s.decay = 127; s.mackie = mackie;
            const Render r = Session(s, 0.1);
            const double duck = Db(Tone(r.out, HIT + 240, HIT + 1920), 0.1);
            // the tone sits beside a loud kick tail here, so read the gain the
            // input was given rather than the tone in the mix
            double tail = 0; for(size_t n = HIT + 16320; n < HIT + 18960; ++n) tail = fmax(tail, fabs(r.kick[n]));
            const Render kick_only = Session(s, 0.0);
            std::vector<float> input_part(r.out.size());
            for(size_t n = 0; n < r.out.size(); ++n) input_part[n] = r.out[n] - kick_only.out[n];
            const double back = Db(Tone(input_part, HIT + 16320, HIT + 18960), 0.1);
            const bool ok = tail > 0.2 && duck < -5.0 && back > b0 - 1.5;
            printf("%s  long kick (DECAY 127, Mackie %d; kick still at %.2f before the next one): the input goes down %.1f dB and is back to %.1f dB (short kick: %.1f dB)\n",
                   ok ? "PASS" : "FAIL", mackie, tail, duck, back, b0);
            fail |= !ok;
        }
    }
    // 6. KICK GAIN is the kick's level, not the input's
    {
        Setup low = on, high = on; low.gain = 20; high.gain = 110;
        const Render mid = Session(on, 0.3, false);
        const size_t d = Differ(mid.out, Session(low, 0.3, false).out) + Differ(mid.out, Session(high, 0.3, false).out);
        const Render klow = Session(low, 0), khigh = Session(high, 0);
        double pl = 0, ph = 0;
        for(size_t n = HIT; n < HIT + PERIOD; ++n){ pl = fmax(pl, fabs(klow.out[n])); ph = fmax(ph, fabs(khigh.out[n])); }
        const bool ok = d == 0 && ph > 1.5 * pl;
        printf("%s  KICK GAIN 20 / 110: the input alone is the same sample for sample (%zu differ); the kick peaks at %.3f / %.3f\n",
               ok ? "PASS" : "FAIL", d, pl, ph);
        fail |= !ok;
    }
    // 7. SC HPF
    {
        Setup a = on, b = on; a.note = 36; b.note = 40;
        const float ha = Session(a, 0.0).hpf_hz, hb = Session(b, 0.0).hpf_hz;
        const double fa = 440.0 * pow(2.0, (36 - 69) / 12.0), fb = 440.0 * pow(2.0, (40 - 69) / 12.0);
        Setup knob = on; knob.hpf = 64;
        const float hk = Session(knob, 0.0).hpf_hz;
        bool ok = fabs(ha - 3 * fa) < 0.5 && fabs(hb - 3 * fb) < 0.5 && fabs(hk - extin::ScHpfHz(64)) < 0.5;
        printf("%s  SC HPF: AUTO is at %.1f Hz for note 36 (%.1f Hz) and %.1f Hz for note 40 (%.1f Hz); the knob at 64 puts it at %.0f Hz\n",
               ok ? "PASS" : "FAIL", ha, fa, hb, fb, hk);
        fail |= !ok;
        // the hardest setting, a kick that never dies away, Mackie on and off
        for(int mackie : {0, 127})
            for(int hpf : {0, 1})
            {
                Setup s = on; s.depth = 127; s.ratio = 127; s.decay = 127; s.mackie = mackie; s.hpf = hpf;
                const Render r = Session(s, 0.0);
                double deepest = 0, before = 0, mean = 0, tail = 0;
                for(size_t n = HIT; n < HIT + PERIOD; ++n){ deepest = fmin(deepest, Db(r.gain[n], 1)); mean += r.gain[n]; }
                for(size_t n = HIT + 16320; n < HIT + 18960; ++n){ before = fmin(before, Db(r.gain[n], 1)); tail = fmax(tail, fabs(r.kick[n])); }
                mean = Db(mean / PERIOD, 1);
                // AUTO: the hit ducks hard and the input is back; at 40 Hz the
                // sub is all the detector hears and it is steady: no hold.
                ok = tail > 0.2 && before > -3.0 && (hpf == 0 ? deepest < -8.0 : mean > -3.0);
                printf("%s  hardest setting, DECAY 127, Mackie %d, SC HPF %s (kick still at %.2f before the next one): deepest %.1f dB, %.1f dB just before the next kick, %.1f dB on average\n",
                       ok ? "PASS" : "FAIL", mackie, hpf ? "40 Hz" : "AUTO", tail, deepest, before, mean);
                fail |= !ok;
            }
    }
    // 8. no ripple at the kick's pitch: 200..390 ms after the strike of a long
    //    kick the gain only rises (it is letting go) and never dips again
    {
        double worst = 0;
        for(int mackie : {0, 127})
            for(int hpf : {0, 1, 40})
            {
                Setup s = on; s.depth = 127; s.decay = 127; s.mackie = mackie; s.hpf = hpf;
                const Render r = Session(s, 0.0);
                double top = -200;
                for(size_t n = HIT + 9600; n < HIT + 18720; ++n)
                {
                    const double g = Db(r.gain[n], 1);
                    top = fmax(top, g); worst = fmax(worst, top - g);
                }
            }
        const bool ok = worst < 0.1;
        printf("%s  while a long kick rings the input's gain never dips back by more than %.3f dB (6 cases)\n", ok ? "PASS" : "FAIL", worst);
        fail |= !ok;
    }
    // 9. in use: no input gate
    {
        const double quiet = 0.00316227766;   // -50 dBFS
        Setup idle = off, used = off; used.route = extin::ROUTE_IN_USE;
        const double gated = Tone(Session(idle, quiet, false).out, HIT, HIT + PERIOD);
        const Render u = Session(used, quiet, false);
        const double passed = Db(Tone(u.out, HIT, HIT + PERIOD), Tone(u.in, HIT, HIT + PERIOD));
        size_t differ = 0; for(size_t n = 4800; n < u.out.size(); ++n) if(u.out[n] != u.in[n]) ++differ;
        // loud for 2 s, then 30 dB down (-50 dBFS): read 2 s after the drop
        Setup drop_idle = off, drop_used = used; drop_idle.quiet_from = drop_used.quiet_from = 96000;
        const Render di = Session(drop_idle, 0.1, false), du = Session(drop_used, 0.1, false);
        const double chopped = Db(Tone(di.out, 192000, 211200), Tone(di.in, 192000, 211200));
        const double kept = Db(Tone(du.out, 192000, 211200), Tone(du.in, 192000, 211200));
        const bool ok = gated == 0.0 && fabs(passed) < 0.001 && differ == 0 && chopped < -60 && fabs(kept) < 0.001;
        printf("%s  a source at -50 dBFS: route idle, the gate keeps it out (level %.6f); in use it passes at %.4f dB, sample for sample after 100 ms (%zu differ). After a drop from -20 to -50 dBFS: idle %.1f dB, in use %.4f dB\n",
               ok ? "PASS" : "FAIL", gated, passed, differ, chopped, kept);
        fail |= !ok;
    }
    // 10. bypass
    {
        Setup hard = on; hard.depth = 127; hard.ratio = 127; hard.attack = 0; hard.release = 127; hard.level = 30;
        hard.route = extin::ROUTE_BYPASS;
        size_t differ = 0;
        for(double tone : {0.5, 0.001})
        {
            const Render r = Session(hard, tone, false);
            for(size_t n = 4800; n < r.out.size(); ++n) if(r.out[n] != r.in[n]) ++differ;
        }
        const Render clean = Session(never, 0), with_kick = Session(hard, 0.3);
        float gmin = 1e9f, gmax = -1e9f;
        for(size_t n = 4800; n < with_kick.gain.size(); ++n){ gmin = fminf(gmin, with_kick.gain[n]); gmax = fmaxf(gmax, with_kick.gain[n]); }
        // with the kick: the mix minus the kick alone is the input (to rounding)
        double worst = 0;
        for(size_t n = 4800; n < clean.out.size(); ++n)
            worst = fmax(worst, fabs(double(with_kick.out[n]) - double(clean.out[n]) - double(with_kick.in[n])));
        bool ok = differ == 0 && Differ(clean.kick, with_kick.kick) == 0 && gmin == gmax && worst < 1e-6;
        printf("%s  bypass, compressor at its hardest and IN LEVEL at -28 dB: with no kick the output is the input sample for sample (%zu differ, loud and quiet); with kicks the kick is untouched (%zu samples differ), the compressor does not run (its gain stays where it was, %.4f) and mix minus kick is the input to %.1e\n",
               ok ? "PASS" : "FAIL", differ, Differ(clean.kick, with_kick.kick), gmin, worst);
        fail |= !ok;
        // in and out of the bypass with IN LEVEL at -12 dB: no step beyond the tone's own slope
        Setup sw = off; sw.level = 70; sw.route = extin::ROUTE_IN_USE; sw.bypass_from = 96000; sw.bypass_until = 144000;
        const Render s = Session(sw, 0.3, false);
        double step = 0;
        for(size_t n = 95000; n < 150000; ++n) step = fmax(step, fabs(double(s.out[n]) - double(s.out[n - 1])));
        const double slope = 0.3 * 2 * 3.14159265358979 * 997 / 48000.0;
        const double before = Db(Tone(s.out, 86400, 96000), Tone(s.in, 86400, 96000)),
                     during = Db(Tone(s.out, 110400, 139200), Tone(s.in, 110400, 139200)),
                     after = Db(Tone(s.out, 158400, 168000), Tone(s.in, 158400, 168000));
        ok = step < slope * 1.02 && fabs(before + 12) < 0.05 && fabs(during) < 0.001 && fabs(after + 12) < 0.05;
        printf("%s  switching the bypass in and out (IN LEVEL -12 dB): the input is at %.2f dB, then %.4f dB, then %.2f dB; largest step between two samples %.5f (the tone's own slope: %.5f)\n",
               ok ? "PASS" : "FAIL", before, during, after, step, slope);
        fail |= !ok;
    }
    // 11. even work
    {
        bool ok = true; unsigned worst_low = 9, worst_high = 0, bypass_runs = 0;
        for(int kind = 0; kind < 3; ++kind)        // 0 on, 1 off, 2 bypass
        {
            ext_sidechain = ExtSidechainCompressor();
            try{ firmware_main(); }catch(const daisy::HostAudioStarted&){}
            kick_trigger_pending = false; perf_quarter_note_ms = 400.f; daisy::System::now_ms = 0;
            CC(extin::ENABLE, kind == 0 ? 127 : 0); CC(extin::DEPTH, 127);
            CC(extin::ROUTE, kind == 2 ? extin::ROUTE_BYPASS : extin::ROUTE_IN_USE);
            float a[2], b[2] = {0, 0}, l[2], r[2];
            const float* in[2] = {a, b}; float* out[2] = {l, r};
            for(size_t n = 0; n < 96000; n += 2)
            {
                if(n % PERIOD == 0 && n < 48000) Midi(0x90 | MIDI_CHANNEL_KICK, 36, 110);   // kicks, then none
                a[0] = a[1] = 0.05f;
                const uint32_t before = ext_sidechain.control_runs;
                hw.callback(in, out, 2);
                const unsigned runs = ext_sidechain.control_runs - before;
                if(n < 4800) continue;             // the bypass is fading in
                if(kind == 2) bypass_runs += runs;
                else { if(runs < worst_low) worst_low = runs; if(runs > worst_high) worst_high = runs; }
                daisy::System::now_ms = uint32_t((n + 2) * 1000ull / 48000ull);
            }
        }
        ok = worst_low == 1 && worst_high == 1 && bypass_runs == 0;
        printf("%s  even work: the gain computer runs %u to %u times a block with the compressor on or off (1 s of kicks, 1 s of none); in bypass %u times in 2 s\n",
               ok ? "PASS" : "FAIL", worst_low, worst_high, bypass_runs);
        fail |= !ok;
    }
    return fail;
}

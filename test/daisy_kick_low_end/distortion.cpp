// Aliasing / inharmonic distortion through the production audio callback.
//
// Every configuration is set up with real MIDI CCs, rendered in the
// hardware's 2-sample blocks, and analysed in steady state: a steady tone
// (SHAPE 0 legato bass, a sustained real kick after its drop, or a sine on
// EXT IN routed through the kick's own chain with EXT KICK) has energy only
// at its fundamental and integer harmonics, however nonlinear the chain is.
// Anything else in 20 Hz..20 kHz is aliasing or intermodulation:
//   inharm  = total power outside +/-10 bins of every harmonic, dB re f0
//   worst   = the largest single inharmonic bin, dB re the f0 bin, and where
// Kaiser(beta 20) window, 65536 points (0.73 Hz bins, sidelobes < -180 dB),
// so a clean sine measures at the float32 floor.
//
//   distortion            print the table and check the bounds at the end
//   distortion --report   print only (used for the BEFORE table)
#include <cmath>
#include <cstdio>
#include <cstring>
#include <complex>
#include <vector>
#include <string>
#include <functional>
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
static const size_t kN = 65536;
static int failures = 0;
#define CHECK(cond, ...) do{ if(!(cond)){ ++failures; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } }while(0)

using C = std::complex<double>;
static void Fft(std::vector<C>& v)
{
    const size_t n = v.size();
    for(size_t i=1,j=0;i<n;++i){ size_t bit=n>>1; for(;j&bit;bit>>=1) j^=bit; j^=bit; if(i<j) std::swap(v[i],v[j]); }
    for(size_t len=2;len<=n;len<<=1){ const double ang=-2*kPi/len; const C wl(cos(ang),sin(ang));
        for(size_t i=0;i<n;i+=len){ C w(1); for(size_t j=0;j<len/2;++j){ const C u=v[i+j], t=v[i+j+len/2]*w; v[i+j]=u+t; v[i+j+len/2]=u-t; w*=wl; } } }
}
static double BesselI0(double x){ double s=1,t=1; for(int k=1;k<200;++k){ t*=(x/(2*k))*(x/(2*k)); s+=t; if(t<s*1e-18) break; } return s; }

struct Spectrum { double f0 = 0, fund_db = -999, harm_db = -999, inharm_db = -999, worst_db = -999, worst_hz = 0; };
// f0 is the commanded fundamental; it is refined on the spectrum itself.
static Spectrum Analyse(const float* x, double f0)
{
    static std::vector<double> w;
    if(w.empty()){ w.resize(kN); const double i0 = BesselI0(20.0);
        for(size_t i=0;i<kN;++i){ const double r = 2.0*i/(kN-1) - 1.0; w[i] = BesselI0(20.0*sqrt(std::max(0.0,1-r*r)))/i0; } }
    std::vector<C> v(kN);
    for(size_t i=0;i<kN;++i) v[i] = (double)x[i]*w[i];
    Fft(v);
    std::vector<double> p(kN/2);
    for(size_t k=0;k<kN/2;++k) p[k] = std::norm(v[k]) + 1e-300;
    const double bin = kRate / kN;
    // Refine f0: log-parabolic peak of the fundamental (Kaiser main lobe is
    // close to Gaussian, so this is accurate to ~1e-3 bin).
    long c = lround(f0 / bin), best = c;
    for(long k=c-12;k<=c+12;++k) if(k>1 && p[(size_t)k] > p[(size_t)best]) best = k;
    const double a = log(p[(size_t)best-1]), b = log(p[(size_t)best]), d = log(p[(size_t)best+1]);
    const double refined = (best + .5*(a-d)/(a-2*b+d)) * bin;
    Spectrum s; s.f0 = refined;
    const long G = 10;
    std::vector<char> mark(kN/2, 0);
    double fund = 0, harm = 0;
    for(int h=1; h*refined < kRate/2; ++h)
    {
        const long centre = lround(h*refined/bin);
        for(long k=centre-G;k<=centre+G;++k) if(k>=0 && k<(long)kN/2){ if(!mark[(size_t)k]){ (h==1?fund:harm) += p[(size_t)k]; } mark[(size_t)k]=1; }
    }
    double inharm = 0, worst = 0, worst_hz = 0;
    for(size_t k=0;k<kN/2;++k)
    {
        const double hz = k*bin;
        if(mark[k] || hz < 20.0 || hz > 20000.0) continue;
        inharm += p[k];
        if(p[k] > worst){ worst = p[k]; worst_hz = hz; }
    }
    double wsum = 0; for(double q : w) wsum += q;
    s.fund_db = 10*log10(fund) - 20*log10(wsum/2);  // ~dBFS amplitude of f0
    s.harm_db = 10*log10(harm/fund);
    s.inharm_db = 10*log10(inharm/fund);
    s.worst_db = 10*log10(worst/p[(size_t)best]);
    s.worst_hz = worst_hz;
    return s;
}

// ------------------------------------------------------------- rendering
static double g_tone_hz = 0, g_tone_level = 0; static uint64_t g_samples = 0;
static void Midi(int a, int b, int c){ ProcessMidiByte(a); ProcessMidiByte(b); ProcessMidiByte(c); }
static void CC(uint8_t key, int v){ Midi(0xb0 | MIDI_CHANNEL_KICK, key, std::max(0, std::min(127, v))); }
static void NoteOn(int note){ CC(CC_KICK_TAIL_PITCH, 64); Midi(0x90 | MIDI_CHANNEL_KICK, note, 64); }
static void NoteOff(int note){ Midi(0x80 | MIDI_CHANNEL_KICK, note, 0); }
static void Render(std::vector<float>& bus, size_t samples)
{
    float input[2], left[2], right[2]; const float* in[2] = {input, input}; float* out[2] = {left, right};
    for(size_t done = 0; done < samples; done += 2)
    {
        for(int i=0;i<2;++i) input[i] = (float)(g_tone_level * sin(2*kPi*g_tone_hz*(double)(g_samples+i)/kRate));
        hw.callback(in, out, 2);
        for(int i=0;i<2;++i){ bus.push_back(left[i]); if(left[i] != right[i]) { ++failures; } }
        g_samples += 2;
        daisy::System::now_ms = (uint32_t)(g_samples * 1000ull / 48000ull);
    }
}
static void Boot()
{
    try{ firmware_main(); }catch(const daisy::HostAudioStarted&){}
    kick_trigger_pending = false;
    perf_quarter_note_ms = 60000.f / 185.f;
}
static int CcForHz(float hz){ int best=0; for(int c=0;c<128;++c) if(fabsf(kickdaisy::bpfHz((uint8_t)c)-hz) < fabsf(kickdaisy::bpfHz((uint8_t)best)-hz)) best=c; return best; }

// Neutral state, then the configuration's own CCs.
struct Setup
{
    int model = 0, mackie = 0, tube = 0, rat = 0;   // CC values
    int layers = 0, bpf_gain = 89, bpf_cc[3] = {35, 65, 95};
    int line = 64, comp_on = 0, comp_amt = 0, dub = 0, reverb = 0;
    // BPF MIX (CC75), the return bank after the distortion. Off unless a
    // row names it, so the other rows keep measuring the EQ and the models.
    int bank = 0;
};
static void Apply(const Setup& s, int wave, int shape, int decay, bool extkick)
{
    CC(CC_MIX_EXT_KICK_MODE, extkick ? 127 : 0);
    CC(CC_CHARACTER_MODEL, s.model == 1 ? 127 : s.model == 2 ? 64 : 0);
    CC(CC_MACKIE_AMOUNT, s.mackie); CC(CC_TUBE_AMOUNT, s.tube); CC(CC_RAT_AMOUNT, s.rat);
    CC(CC_BPF_LAYER1_FREQUENCY, s.bpf_cc[0]); CC(CC_BPF_LAYER2_FREQUENCY, s.bpf_cc[1]); CC(CC_BPF_LAYER3_FREQUENCY, s.bpf_cc[2]);
    CC(CC_BPF_LAYER_COUNT, s.layers); CC(CC_MIX_BPF_GAIN, s.bpf_gain);
    CC(CC_BPF_RETURN_MIX, s.bank);
    CC(CC_MIX_LINE_GAIN, s.line);
    CC(CC_KICK_COMP_AMOUNT, s.comp_amt); CC(CC_KICK_COMP_ENABLE, s.comp_on);
    CC(CC_KICK_DUB_ECHO, s.dub); CC(CC_MACRO_FX_REVERB, s.reverb);
    CC(CC_TAIL_DELAY_STATE, 0); CC(CC_REVERSE_STATE, 0);
    CC(CC_HARMONICS, wave); CC(CC_KICK_SHAPE_ABSOLUTE, shape); CC(CC_DECAY_ABSOLUTE, decay);
    CC(CC_KICK_SWEEP_TIME, 64); CC(CC_KICK_TAIL_MOD, 0);
}

enum class Source { Bass, Kick, ExtTone };
struct Probe { Source src; int note; int wave; double tone_hz; double tone_level; };
struct Result { Spectrum s; double peak = 0, rms = 0, over_knee = 0; };

static Result Measure(const Setup& setup, const Probe& probe, double settle_s = 1.0)
{
    Boot();
    g_tone_hz = probe.src == Source::ExtTone ? probe.tone_hz : 0;
    g_tone_level = probe.src == Source::ExtTone ? probe.tone_level : 0;
    const int shape = probe.src == Source::Bass ? 0 : 64;
    // Character amounts arrive from full scale: the pre-fix firmware only
    // engaged amounts below ~43% when approached from above.
    Setup high = setup;
    if(high.mackie) high.mackie = 127;
    if(high.tube) high.tube = 127;
    if(high.rat) high.rat = 127;
    Apply(high, probe.wave, shape, 127, probe.src == Source::ExtTone);
    std::vector<float> bus;
    Render(bus, 4800);
    Apply(setup, probe.wave, shape, 127, probe.src == Source::ExtTone);
    Render(bus, 24000); // model switch fades, slews, input gate
    NoteOn(probe.src == Source::ExtTone ? 36 : probe.note);
    Render(bus, (size_t)(settle_s * kRate) / 2 * 2 + kN);
    NoteOff(probe.src == Source::ExtTone ? 36 : probe.note);
    Result r;
    const size_t start = bus.size() - kN;
    for(size_t i = 24000; i < bus.size(); ++i){ r.peak = std::max(r.peak, (double)fabsf(bus[i])); r.over_knee += fabsf(bus[i]) > .93f; }
    r.over_knee /= (double)(bus.size() - 24000);
    for(size_t i = start; i < bus.size(); ++i) r.rms += (double)bus[i]*bus[i];
    r.rms = sqrt(r.rms / kN);
    const double f0 = probe.src == Source::ExtTone ? probe.tone_hz : (double)kick_frequency;
    r.s = Analyse(bus.data() + start, f0);
    return r;
}

struct Row { std::string name; Result r; };
static std::vector<Row> rows;
static void Print(const std::string& name, const Result& r)
{
    printf("%-34s f0 %7.2f Hz  peak %6.4f  rms %6.4f  >knee %5.1f%%  harm %6.1f dB  inharm %7.1f dB  worst %7.1f dB @ %5.0f Hz\n",
           name.c_str(), r.s.f0, r.peak, r.rms, 100*r.over_knee, r.s.harm_db, r.s.inharm_db, r.s.worst_db, r.s.worst_hz);
    fflush(stdout);
    rows.push_back({name, r});
}

int main(int argc, char** argv)
{
    const bool report = argc > 1 && !strcmp(argv[1], "--report");
    const bool quick = argc > 1 && !strcmp(argv[1], "--quick");
    struct P { const char* name; Probe p; };
    const P probes[] = {
        {"bass41 sine", {Source::Bass, 41, 0, 0, 0}},
        {"kick36 sine", {Source::Kick, 36, 0, 0, 0}},
        {"kick46 square", {Source::Kick, 46, 127, 0, 0}},
        {"ext 1.9k", {Source::ExtTone, 36, 0, 1900.0, .5}},
        {"ext 5.3k", {Source::ExtTone, 36, 0, 5312.5, .5}},
    };
    struct S { std::string name; Setup s; };
    std::vector<S> setups;
    auto add = [&](std::string n, std::function<void(Setup&)> f){ Setup s; f(s); setups.push_back({n, s}); };
    add("clean", [](Setup&){});
    add("clean line -15dB", [](Setup& s){ s.line = 0; });
    add("line +12dB", [](Setup& s){ s.line = 100; });
    add("line +21dB", [](Setup& s){ s.line = 127; });
    for(int amt : {32, 64, 127}) add("mackie " + std::to_string(amt), [amt](Setup& s){ s.model=0; s.mackie=amt; });
    for(int amt : {32, 64, 127}) add("tube " + std::to_string(amt), [amt](Setup& s){ s.model=1; s.tube=amt; });
    for(int amt : {32, 64, 127}) add("rat " + std::to_string(amt), [amt](Setup& s){ s.model=2; s.rat=amt; });
    add("mackie 127 line -15dB", [](Setup& s){ s.model=0; s.mackie=127; s.line=0; });
    add("rat 127 line -15dB", [](Setup& s){ s.model=2; s.rat=127; s.line=0; });
    add("comp 64", [](Setup& s){ s.comp_on=127; s.comp_amt=64; });
    add("comp 127 + line +21dB", [](Setup& s){ s.comp_on=127; s.comp_amt=127; s.line=127; });
    add("comp 127", [](Setup& s){ s.comp_on=127; s.comp_amt=127; });
    add("bpf max (3 on f0, gain 127)", [](Setup& s){ s.layers=127; s.bpf_gain=127; s.bpf_cc[0]=s.bpf_cc[1]=s.bpf_cc[2]=-1; });
    add("bpf max + mackie 127", [](Setup& s){ s.layers=127; s.bpf_gain=127; s.bpf_cc[0]=s.bpf_cc[1]=s.bpf_cc[2]=-1; s.mackie=127; });
    add("bpf 1 layer full on f0", [](Setup& s){ s.layers=42; s.bpf_gain=127; s.bpf_cc[0]=s.bpf_cc[1]=s.bpf_cc[2]=-1; });
    add("bpf max + rat 127", [](Setup& s){ s.layers=127; s.bpf_gain=127; s.bpf_cc[0]=s.bpf_cc[1]=s.bpf_cc[2]=-1; s.model=2; s.rat=127; });
    add("bpf max + tube 127", [](Setup& s){ s.layers=127; s.bpf_gain=127; s.bpf_cc[0]=s.bpf_cc[1]=s.bpf_cc[2]=-1; s.model=1; s.tube=127; });
    add("bpf max + line +21dB", [](Setup& s){ s.layers=127; s.bpf_gain=127; s.bpf_cc[0]=s.bpf_cc[1]=s.bpf_cc[2]=-1; s.line=127; });
    // The return bank at its default level (4x) and at full (8x), three
    // layers on f0 with the EQ at default gain, as the sequencer sends it.
    add("bank 4x", [](Setup& s){ s.layers=127; s.bpf_cc[0]=s.bpf_cc[1]=s.bpf_cc[2]=-1; s.bank=64; });
    add("bank 4x + mackie 127", [](Setup& s){ s.layers=127; s.bpf_cc[0]=s.bpf_cc[1]=s.bpf_cc[2]=-1; s.bank=64; s.mackie=127; });
    add("bank 4x + tube 127", [](Setup& s){ s.layers=127; s.bpf_cc[0]=s.bpf_cc[1]=s.bpf_cc[2]=-1; s.bank=64; s.model=1; s.tube=127; });
    add("bank 4x + rat 127", [](Setup& s){ s.layers=127; s.bpf_cc[0]=s.bpf_cc[1]=s.bpf_cc[2]=-1; s.bank=64; s.model=2; s.rat=127; });
    add("bank 8x + mackie 127", [](Setup& s){ s.layers=127; s.bpf_cc[0]=s.bpf_cc[1]=s.bpf_cc[2]=-1; s.bank=127; s.mackie=127; });
    add("dub echo", [](Setup& s){ s.dub=127; });
    add("dub echo + line +12dB", [](Setup& s){ s.dub=127; s.line=100; });
    printf("distortion: production callback, 2-sample blocks, steady state, 65536-pt Kaiser(20)\n");
    for(const P& pr : probes)
    {
        if(quick && pr.p.src != Source::Bass) continue;
        for(const S& st : setups)
        {
            Setup s = st.s;
            // BPF "on f0": all three bands stacked on the fundamental (or its
            // octave for notes below the BPF range), the measured worst peak.
            if(s.bpf_cc[0] < 0)
            {
                float hz = pr.p.src == Source::ExtTone ? (float)pr.p.tone_hz : MidiNoteToFrequency((uint8_t)pr.p.note);
                hz = std::max(hz, 85.f);
                s.bpf_cc[0] = s.bpf_cc[1] = s.bpf_cc[2] = CcForHz(hz);
            }
            const double settle = s.dub ? 8.0 : 1.0;
            Print(std::string(pr.name) + " | " + st.name, Measure(s, pr.p, settle));
        }
    }
    if(report || quick) return 0;
    // Bounds. Everything aims at <= -80 dB inharmonic re f0; the exceptions
    // are the hardest settings, each with its BEFORE value for reference.
    // Steady sines on EXT IN are the harshest probe there is (a kick's
    // spectrum falls far faster than a 5 kHz sine sitting on the knee).
    struct Bound { const char* probe; const char* setup; double db; const char* why; };
    static const Bound bounds[] = {
        // The RAT has no exception: with its gain range at 20x on the kick
        // (it was 80x) every RAT row meets the default, the worst being
        // -82.3 with three EQ bands on a 5.3 kHz tone (80x: -56 to -76).
        // Tube. Its return used to be a quiet layer (gain 0.20) on top of
        // the full clean kick; it is now mixed like the other two models,
        // 0.625 of it against half the clean kick: 16 dB more return per
        // unit of clean signal. Its products rise by those 16 dB against
        // f0 (kick46 square: -83.5 -> -67.7) and are unchanged against the
        // Tube's own output. With three EQ bands stacked on a steady tone
        // the stage is driven 30 dB harder still, and the reference no
        // longer contains the EQ'd tone. The EQ bells are Q 3.75 (they were
        // Q 5): 5.3 kHz sits on their upper skirt, which now passes 1.2 dB
        // more of the tone into the model (Tube -48.0 -> -44.8, Mackie
        // -77.0 -> -70.7 on that row). The model is unchanged.
        {"ext 5.3k", "tube 127", -55, "Tube full drive, return level with the other models (was -71 as a quiet layer; before 4x + ADAA -63)"},
        {"ext 5.3k", "bpf max + tube 127", -44, "3 BPF bands on the tone into Tube"},
        {"ext 1.9k", "bpf max + tube 127", -53, "3 BPF bands on the tone into Tube"},
        {"kick46 square", "tube 127", -66, "Tube full drive on a square kick (was -83.5 as a quiet layer)"},
        {"bass41 sine", "bpf max + tube 127", -75, "3 BPF bands on a sustained note into Tube"},
        // Mackie. The old -68 was measured against a +33 dB EQ'd clean copy
        // that used to sit beside the distorted tone (35 %). The clean
        // layer is now the tone without EQ, at half level, and the same
        // products read -51.8 against it. A 1.9 kHz sine with three bands
        // stacked on it is not a kick: the kick rows stay below -85.
        {"ext 1.9k", "bpf max + mackie 127", -51, "3 BPF bands on the tone into Mackie (before -26)"},
        {"ext 5.3k", "bpf max + mackie 127", -69, "3 BPF bands on the tone into Mackie (before -61)"},
        // The return bank (BPF MIX). Its two soft clips run at 48 kHz, as
        // they did on 12 September: the worst-case CPU has no room for a
        // third 4x island beside the model's. On the sine kick, which is
        // all the sequencer can now play, every bank row meets the default
        // (-83.7 dB at worst). A steady high tone on EXT IN with three
        // bands stacked on it squares the bank's feed and aliases; so does
        // the square oscillator, which the sequencer no longer reaches.
        // These three come last: the last match sets a row's bound.
        {"kick46 square", "bank", -65, "return bank on the square oscillator (not reachable from the sequencer)"},
        {"ext 1.9k", "bank", -44, "return bank, 3 bands on a steady EXT IN tone, clips at 48 kHz"},
        {"ext 5.3k", "bank", -45, "return bank, 3 bands on a steady EXT IN tone, clips at 48 kHz"},
    };
    for(const Row& row : rows)
    {
        CHECK(row.r.peak <= .96, "%s: peak %.4f above the limiter ceiling", row.name.c_str(), row.r.peak);
        // The dub echo is a regenerative loop (feedback 1.04) that rings at its
        // own delay frequencies by design; it is not a nonlinearity product.
        if(row.name.find("dub echo") != std::string::npos) continue;
        // A bound applies to its setting wherever it appears ("tube 127"
        // also covers a "tube 127 line -15dB" row).
        const std::string setup = row.name.substr(row.name.find(" | ") + 3);
        double bound = -80; const char* why = "default";
        for(const Bound& b : bounds)
            if(!row.name.compare(0, strlen(b.probe), b.probe) && setup.find(b.setup) != std::string::npos)
            { bound = b.db; why = b.why; }
        CHECK(row.r.s.inharm_db <= bound, "%s: inharmonic %.1f dB above bound %.0f dB (%s)", row.name.c_str(), row.r.s.inharm_db, bound, why);
    }
    printf("distortion: %zu configurations, bounds: -80 dB default", rows.size());
    for(const Bound& b : bounds) printf("; %s | %s %.0f", b.probe, b.setup, b.db);
    printf("\n");
    if(failures){ printf("distortion: %d FAILED checks\n", failures); return 1; }
    return 0;
}

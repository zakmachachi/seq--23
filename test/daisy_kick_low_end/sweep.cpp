// The kick's 909 pitch drop and WAVE morph, measured from rendered audio.
//
// Pitch is read from the waveform's own zero crossings (every component of
// the voice is a sine-phase harmonic of one accumulator, so the waveform
// crosses zero exactly at theta = k*pi), located to ~1e-6 samples with
// windowed-sinc interpolation and bisection. Nothing reads the voice's
// instantaneous_hz or phase. Expected values come from the commanded
// controls through the controller's shared model (kickdaisy::), not from the
// voice under test.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <complex>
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

static const double kRate = 48000.0;
static const double kPi = 3.14159265358979323846;
static int failures = 0;
#define CHECK(cond, ...) do{ if(!(cond)){ ++failures; if(failures<=40){ printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } }while(0)

// ---------------------------------------------------------------- analysis
static double BesselI0(double x){ double s=1,t=1; for(int k=1;k<40;++k){ t*=(x/(2*k))*(x/(2*k)); s+=t; } return s; }
// Band-limited reconstruction of the sampled signal at time t (samples).
static double SincAt(const std::vector<float>& x, double t)
{
    const int half = 24; const double beta = 10.0, i0 = BesselI0(beta);
    const long c = (long)floor(t);
    double y = 0;
    for(long k = c - half + 1; k <= c + half; ++k)
    {
        if(k < 0 || k >= (long)x.size()) continue;
        const double d = t - (double)k;
        const double r = d / half;
        if(fabs(r) >= 1) continue;
        const double w = BesselI0(beta * sqrt(1 - r*r)) / i0;
        const double s = fabs(d) < 1e-12 ? 1.0 : sin(kPi*d) / (kPi*d);
        y += x[k] * s * w;
    }
    return y;
}
struct Crossing { double t; int up; };
// Zero crossings in [from, to), refined on the band-limited curve. A crossing
// counts only while the local level is above `floor_level`.
static std::vector<Crossing> Crossings(const std::vector<float>& x, size_t from, size_t to, double floor_level)
{
    std::vector<Crossing> out;
    to = std::min(to, x.size() - 1);
    for(size_t n = from; n < to; ++n)
    {
        const float a = x[n], b = x[n+1];
        if(!((a < 0 && b >= 0) || (a > 0 && b <= 0)) || (a == 0)) continue;
        if(b == 0 && n + 2 < x.size() && ((a < 0) == (x[n+2] < 0))) continue; // touch, not a crossing
        double level = 0;
        for(size_t k = n >= 64 ? n - 64 : 0; k < std::min(x.size(), n + 64); ++k) level = std::max(level, (double)fabsf(x[k]));
        if(level < floor_level) break;
        double lo = n, hi = n + 1, flo = SincAt(x, lo);
        if((flo < 0) != (a < 0)) flo = a; // keep the sample's sign at the bracket end
        for(int it = 0; it < 60; ++it)
        {
            const double mid = .5 * (lo + hi), fm = SincAt(x, mid);
            if((fm < 0) == (flo < 0)) { lo = mid; flo = fm; } else hi = mid;
        }
        out.push_back({.5 * (lo + hi), a < 0 ? 1 : 0});
    }
    return out;
}
static size_t Onset(const std::vector<float>& x, size_t from = 0, float threshold = 1e-5f)
{
    for(size_t n = from; n < x.size(); ++n) if(fabsf(x[n]) > threshold) return n - 1;
    return x.size();
}
// The commanded drop: phase in cycles since the onset (t in samples), the
// integral of f(t) = note * (1 + d * exp(-t / tau)).
struct Ideal
{
    double a, b, tau; // a = note / rate (cycles/sample), b = a * d, tau in samples
    double Phase(double t) const { return a * t + b * tau * (1 - exp(-t / tau)); }
    double Freq(double t) const { return (a + b * exp(-t / tau)) * kRate; }
    double TimeOf(double cycles) const // Newton on the monotonic phase
    {
        double t = cycles / (a + b);
        for(int i = 0; i < 60; ++i)
        {
            const double f = Phase(t) - cycles, d = a + b * exp(-t / tau);
            const double step = f / d; t -= step;
            if(fabs(step) < 1e-12) break;
        }
        return t;
    }
};
static double NoteHz(int note){ return std::min(120.0, std::max(30.0, 440.0 * pow(2.0, (note - 69) / 12.0))); }
static Ideal Commanded(int note, double shape, double sweep)
{
    Ideal m;
    m.a = NoteHz(note) / kRate;
    m.b = m.a * (kickdaisy::shapeStartRatio((float)shape) - 1.0);
    m.tau = kickdaisy::sweepTauMs(kickdaisy::shapeSweepMs((float)sweep)) * 1e-3 * kRate;
    return m;
}
// Least squares for (a, b) at a fixed tau; returns the residual.
static double FitAt(const std::vector<std::pair<double,double>>& pts, double tau, double& a, double& b)
{
    double s11=0,s12=0,s22=0,r1=0,r2=0;
    for(auto& p : pts){ const double g1 = p.first, g2 = tau * (1 - exp(-p.first / tau));
        s11+=g1*g1; s12+=g1*g2; s22+=g2*g2; r1+=g1*p.second; r2+=g2*p.second; }
    const double det = s11*s22 - s12*s12;
    a = (r1*s22 - r2*s12) / det; b = (s11*r2 - s12*r1) / det;
    double e = 0; for(auto& p : pts){ const double r = a*p.first + b*tau*(1-exp(-p.first/tau)) - p.second; e += r*r; }
    return e;
}
static double FitTau(const std::vector<std::pair<double,double>>& pts, double guess, double& a, double& b)
{
    double lo = guess * .3, hi = guess * 3; const double g = .6180339887498949;
    double x1 = hi - g*(hi-lo), x2 = lo + g*(hi-lo), f1 = FitAt(pts,x1,a,b), f2 = FitAt(pts,x2,a,b);
    for(int i = 0; i < 200 && hi - lo > guess * 1e-9; ++i)
    {
        if(f1 < f2){ hi = x2; x2 = x1; f2 = f1; x1 = hi - g*(hi-lo); f1 = FitAt(pts,x1,a,b); }
        else { lo = x1; x1 = x2; f1 = f2; x2 = lo + g*(hi-lo); f2 = FitAt(pts,x2,a,b); }
    }
    const double tau = .5*(lo+hi); FitAt(pts, tau, a, b); return tau;
}
using C = std::complex<double>;
static void Fft(std::vector<C>& v)
{
    const size_t n = v.size();
    for(size_t i=1,j=0;i<n;++i){ size_t bit=n>>1; for(;j&bit;bit>>=1) j^=bit; j^=bit; if(i<j) std::swap(v[i],v[j]); }
    for(size_t len=2;len<=n;len<<=1){ const double ang=-2*kPi/len; const C wl(cos(ang),sin(ang));
        for(size_t i=0;i<n;i+=len){ C w(1); for(size_t j=0;j<len/2;++j){ const C u=v[i+j], t=v[i+j+len/2]*w; v[i+j]=u+t; v[i+j+len/2]=u-t; w*=wl; } } }
}

// ------------------------------------------------------------- rendering
static std::vector<float> RenderVoice(KickVoice& v, int samples)
{
    std::vector<float> out((size_t)samples, 0.f);
    for(int i = 0; i < samples; ++i){ KickVoiceOut o; v.Process(o); out[(size_t)i] = o.punch; }
    return out;
}
static std::vector<float> Hit(int note, float shape, float sweep, float wave, float decay, int samples,
                              uint8_t tune = 64, uint8_t tmod = 0)
{
    macro_decay_target = decay;
    KickVoice v;
    v.Trigger((float)NoteHz(note), shape, sweep, MacroDecaySeconds(decay), tune, tmod, wave);
    return RenderVoice(v, samples);
}

struct SweepResult { double tau_error = 0, worst_cents = 0, rise = 0; int used = 0, in_drop = 0; bool ok = true, fitted = false; };
// Checks one rendered hit against the commanded drop.
static SweepResult CheckSweep(const std::vector<float>& x, size_t onset, int note, double shape, double sweep, const char* what)
{
    SweepResult r;
    const Ideal m = Commanded(note, shape, sweep);
    double peak = 0; for(float s : x) peak = std::max(peak, (double)fabsf(s));
    auto raw = Crossings(x, onset + 1, x.size() - 32, peak * 2e-4);
    // Every component is a sine-phase harmonic, so the waveform is odd about
    // each theta = k pi. Where strong harmonics (a saw plus SHAPE's 2nd/3rd
    // hammer) make it cross three times there, the middle crossing is the
    // exact one: keep it.
    std::vector<Crossing> cr;
    for(size_t i = 0; i < raw.size(); ++i)
    {
        if(i + 2 < raw.size() && cr.size() >= 2)
        {
            const double half = cr.back().t - cr[cr.size() - 2].t;
            if(raw[i+2].t - raw[i].t < .6 * half){ cr.push_back({raw[i+1].t, raw[i].up}); i += 2; continue; }
        }
        cr.push_back(raw[i]);
    }
    // Crossing k (k >= 1) is the k-th half cycle after the onset at theta = pi.
    std::vector<std::pair<double,double>> pts;
    std::vector<double> times;
    for(size_t k = 0; k < cr.size(); ++k)
    {
        const int index = (int)k + 1;
        if(cr[k].up != (index & 1)){ CHECK(false, "%s: crossing %d has the wrong direction", what, index); r.ok = false; return r; }
        times.push_back(cr[k].t - (double)onset);
    }
    // From the first measurable cycle: skip the first cycle and 0.5 ms.
    size_t first = 2; while(first < times.size() && times[first] < 24.0) ++first;
    for(size_t k = first; k < times.size(); ++k) pts.push_back({times[k], .5 * (double)(k + 1)});
    if(pts.size() < 8){ CHECK(false, "%s: only %zu crossings", what, pts.size()); r.ok = false; return r; }
    r.used = (int)pts.size();
    // Pitch over whole periods (crossing k to k+2): a float phase accumulator
    // rounds differently in each half of the cycle (~2e-5, 0.03 cent), which
    // whole periods cancel.
    double prev_f = 1e9;
    for(size_t k = first; k + 2 < times.size(); ++k)
    {
        const double f = 1.0 / (times[k+2] - times[k]) * kRate;
        r.rise = std::max(r.rise, f / prev_f - 1.0);
        prev_f = f;
        const double ideal = 1.0 / (m.TimeOf(.5*(k+3)) - m.TimeOf(.5*(k+1))) * kRate;
        r.worst_cents = std::max(r.worst_cents, fabs(1200.0 * log2(f / ideal)));
    }
    // tau is only observable when the drop spans several measured crossings;
    // a 1.6 ms drop under a 30..120 Hz note is over inside the first cycle,
    // and there the cents check above still pins its total extra phase.
    for(auto& p : pts) r.in_drop += p.first <= 3.0 * m.tau;
    if(m.b > 0 && r.in_drop >= 6)
    {
        double a, b; const double tau = FitTau(pts, m.tau, a, b);
        r.tau_error = tau / m.tau - 1.0;
        r.fitted = true;
    }
    return r;
}

int main()
{
    // --------------------------------------------------- voice-level grid
    const int notes[] = {36, 42, 48, 54, 60};
    const float shapes[] = {.1f, .3f, .5f, .75f, 1.f};
    const float sweeps[] = {0.f, .25f, .5f, .75f, 1.f};
    const float waves[] = {0.f, .25f, .5f, .75f, 1.f};
    const float decays[] = {.2f, .5f, .9f};
    const int length = 28800; // 0.6 s
    int cases = 0, fitted = 0; double worst_tau = 0, worst_cents = 0, worst_rise = 0; int min_used = 1 << 30;
    char worst_cents_at[96] = "", worst_tau_at[96] = "";
    double worst_lock = 0;
    for(int note : notes) for(float shape : shapes) for(float sweep : sweeps)
    for(float wave : waves) for(float decay : decays)
    {
        char what[96]; snprintf(what, sizeof what, "note %d shape %.2f sweep %.2f wave %.2f decay %.1f", note, shape, sweep, wave, decay);
        const auto x = Hit(note, shape, sweep, wave, decay, length);
        const size_t onset = Onset(x);
        CHECK(onset == KICK_VOICE_LATENCY_SAMPLES, "%s: onset at %zu", what, onset);
        if(wave > 0.f)
        {
            // A saw or square with SHAPE's hammer can cross zero more than
            // twice a cycle, so pitch is read from the sine render of the
            // same hit, and WAVE must be locked to it: every one of the
            // sine's zero crossings (theta = k pi) is a zero of the WAVE
            // waveform too (sine-phase harmonics, band-limited edges at
            // their midpoint), however far the drop has gone.
            const auto sine = Hit(note, shape, sweep, 0.f, decay, length);
            double peak = 0; for(float s : sine) peak = std::max(peak, (double)fabsf(s));
            const auto cr = Crossings(sine, onset + 1, sine.size() - 32, peak * 2e-4);
            double worst = 0; int checked = 0;
            for(const auto& c : cr)
            {
                if(c.t < (double)onset + 24) continue;
                double local = 0;
                for(long k = (long)c.t - 64; k < (long)c.t + 64; ++k)
                    if(k >= 0 && k < (long)x.size()) local = std::max(local, (double)fabsf(x[(size_t)k]));
                if(local < peak * 1e-3) break;
                worst = std::max(worst, fabs(SincAt(x, c.t)) / local); ++checked;
            }
            CHECK(checked > 8 && worst <= .01, "%s: WAVE off the sine's zero crossings by %.3f of the local peak (%d checked)", what, worst, checked);
            worst_lock = std::max(worst_lock, worst);
        }
        else
        {
        const SweepResult r = CheckSweep(x, onset, note, shape, sweep, what);
        if(!r.ok) continue;
        CHECK(r.rise <= 2e-6, "%s: pitch rises by %.2e", what, r.rise);
        CHECK(fabs(r.tau_error) <= .02, "%s: fitted tau off by %.3f%%", what, 100 * r.tau_error);
        CHECK(r.worst_cents <= 3.0, "%s: %.3f cents from the exponential", what, r.worst_cents);
        fitted += r.fitted;
        if(fabs(r.tau_error) > worst_tau){ worst_tau = fabs(r.tau_error); snprintf(worst_tau_at, sizeof worst_tau_at, "%s", what); }
        if(r.worst_cents > worst_cents){ worst_cents = r.worst_cents; snprintf(worst_cents_at, sizeof worst_cents_at, "%s", what); }
        worst_rise = std::max(worst_rise, r.rise); min_used = std::min(min_used, r.used);
        }
        // Run to run and hit to hit: a fresh render, and the same voice
        // retriggered both after it ended and in the middle of its decay.
        if(decay == .5f)
        {
            const auto again = Hit(note, shape, sweep, wave, decay, length);
            CHECK(memcmp(x.data(), again.data(), x.size() * sizeof(float)) == 0, "%s: second fresh hit differs", what);
            KickVoice v; macro_decay_target = decay;
            v.Trigger((float)NoteHz(note), shape, sweep, MacroDecaySeconds(decay), 64, 0, wave);
            RenderVoice(v, 3000);
            v.Trigger((float)NoteHz(note), shape, sweep, MacroDecaySeconds(decay), 64, 0, wave);
            const auto mid = RenderVoice(v, length);
            CHECK(memcmp(x.data(), mid.data(), x.size() * sizeof(float)) == 0, "%s: retriggered voice differs", what);
        }
        ++cases;
    }
    printf("sweep grid: %d hits (note x SHAPE x SWEEP x WAVE x DECAY), >= %d crossings each\n", cases, min_used);
    printf("  fitted tau within %.4f%% of commanded on %d hits whose drop spans >= 6 crossings (worst: %s)\n", 100 * worst_tau, fitted, worst_tau_at);
    printf("  WAVE 0.25..1 renders zero at every sine crossing within %.4f of the local peak\n", worst_lock);
    printf("  worst %.4f cents from the commanded exponential after the first cycle (%s); worst period-to-period rise %.1e\n", worst_cents, worst_cents_at, worst_rise);

    // TMOD leaves the first 100 ms alone; SHAPE 0 holds the note.
    {
        const auto a = Hit(41, .5f, .5f, .5f, .5f, 9600, 127, 127), b = Hit(41, .5f, .5f, .5f, .5f, 9600, 127, 0);
        CHECK(memcmp(a.data(), b.data(), (4800 + KICK_VOICE_LATENCY_SAMPLES) * sizeof(float)) == 0, "TMOD moved the first 100 ms");
        bool differs = false; for(int i = 4810; i < 9600; ++i) differs |= a[(size_t)i] != b[(size_t)i];
        CHECK(differs, "TMOD has no effect after 100 ms");
        const auto bass = Hit(41, 0.f, .5f, 1.f, .9f, 24000);
        const auto cr = Crossings(bass, 8, bass.size(), 1e-4);
        double lo = 1e9, hi = 0;
        for(size_t k = 2; k + 1 < cr.size(); ++k){ const double f = .5 / (cr[k+1].t - cr[k].t) * kRate; lo = std::min(lo, f); hi = std::max(hi, f); }
        CHECK(fabs(1200 * log2(hi / NoteHz(41))) < .05 && fabs(1200 * log2(lo / NoteHz(41))) < .05, "SHAPE 0 bass is not a steady note: %.4f..%.4f Hz", lo, hi);
    }

    // ------------------------------------------------------- WAVE morph
    printf("WAVE   peak(100ms)  1-5kHz onset energy  fundamental\n");
    int morph_cases = 0;
    for(int note : {36, 41, 46}) for(float shape : {.1f, .5f, 1.f}) for(float sweep : {0.f, .5f, 1.f})
    {
        const bool table = note == 36 && shape == .5f && sweep == .5f;
        double peak0 = 0, band0 = 0, fund0 = 0;
        for(float wave : waves)
        {
            ++morph_cases;
            const auto x = Hit(note, shape, sweep, wave, .5f, 36000);
            const size_t onset = Onset(x);
            double peak = 0; for(size_t i = onset; i < onset + 4800; ++i) peak = std::max(peak, (double)fabsf(x[i]));
            std::vector<C> spec(8192, 0.0); for(size_t i = 0; i < 4800; ++i) spec[i] = x[onset + i];
            Fft(spec); double band = 0;
            for(size_t k = 1; k < 4096; ++k){ const double hz = k * kRate / 8192; if(hz >= 1000 && hz <= 5000) band += std::norm(spec[k]); }
            // Fundamental after the drop: Hann projection at the note, 300..600 ms.
            C proj = 0; double wsum = 0; const size_t s0 = onset + 14400, n = 14400;
            for(size_t i = 0; i < n; ++i){ const double w = .5 - .5 * cos(2 * kPi * i / (n - 1));
                proj += (double)x[s0 + i] * w * std::polar(1.0, -2 * kPi * NoteHz(note) * (double)(s0 + i) / kRate); wsum += w; }
            const double fund = 2 * std::abs(proj) / wsum;
            if(wave == 0.f){ peak0 = peak; band0 = band; fund0 = fund; }
            if(table) printf("%.2f   %.4f       %+6.2f dB            %+.3f dB\n", wave, peak, 10 * log10(band / band0), 20 * log10(fund / fund0));
            CHECK(peak >= peak0 * (1 - 1e-6), "note %d shape %.1f sweep %.1f WAVE %.2f: onset peak %.4f below the sine's %.4f", note, shape, sweep, wave, peak, peak0);
            CHECK(band >= band0 * (1 - 1e-6), "note %d shape %.1f sweep %.1f WAVE %.2f: 1-5 kHz onset energy %.2f dB below the sine's", note, shape, sweep, wave, 10 * log10(band / band0));
            CHECK(fabs(20 * log10(fund / fund0)) <= .5, "note %d shape %.1f sweep %.1f WAVE %.2f: fundamental moved %.3f dB", note, shape, sweep, wave, 20 * log10(fund / fund0));
        }
    }
    printf("WAVE morph: onset peak, 1-5 kHz onset energy and fundamental checked on %d hits\n", morph_cases);
    // Aliasing of a steady tone (non-integer fs / f0 so aliases fall between harmonics).
    for(int note : {36, 41, 46}) for(float wave : {.5f, 1.f})
    {
        const int n = 65536, settle = 24000;
        const auto x = Hit(note, .5f, .5f, wave, 1.f, settle + n);
        std::vector<C> spec((size_t)n);
        for(int i = 0; i < n; ++i){ const double p = 2 * kPi * i / n;
            const double w = .35875 - .48829*cos(p) + .14128*cos(2*p) - .01168*cos(3*p); spec[(size_t)i] = x[(size_t)(settle + i)] * w; }
        Fft(spec);
        const double f0 = NoteHz(note); double fund = 0, worst = 0, at = 0;
        const int b0 = (int)lround(f0 * n / kRate); for(int k = b0 - 3; k <= b0 + 3; ++k) fund = std::max(fund, std::abs(spec[(size_t)k]));
        for(int k = 14; k < n / 2; ++k){ const double hz = k * kRate / n, h = hz / f0;
            if(fabs(h - lround(h)) * f0 < 6.0) continue;
            if(std::abs(spec[(size_t)k]) > worst){ worst = std::abs(spec[(size_t)k]); at = hz; } }
        const double db = 20 * log10(worst / fund);
        printf("alias: note %d WAVE %.1f worst non-harmonic component %.1f dB at %.0f Hz\n", note, wave, db, at);
        CHECK(db <= -60.0, "note %d WAVE %.1f: alias %.1f dB at %.0f Hz", note, wave, db, at);
    }

    // ------------------------------------------- production callback path
    try{ firmware_main(); }catch(const daisy::HostAudioStarted&){}
    kick_trigger_pending = false;
    auto midi = [](int a, int b, int c){ ProcessMidiByte(a); ProcessMidiByte(b); ProcessMidiByte(c); };
    auto cc = [&](uint8_t key, float v){ midi(0xb0 | MIDI_CHANNEL_KICK, key, (int)lroundf(v * 127)); };
    std::vector<float> bus;
    auto render = [&](size_t samples, int block){
        float input[16] = {}, left[16], right[16]; const float* in[2] = {input, input}; float* out[2] = {left, right};
        for(size_t done = 0; done < samples; done += (size_t)block){ hw.callback(in, out, (size_t)block);
            for(int i = 0; i < block; ++i) bus.push_back(left[i]); }
    };
    auto hit = [&](int note){ midi(0xb0 | MIDI_CHANNEL_KICK, CC_KICK_TAIL_PITCH, 64); midi(0x90 | MIDI_CHANNEL_KICK, note, 64); };
    auto release = [&](int note){ midi(0x80 | MIDI_CHANNEL_KICK, note, 0); };
    cc(CC_MACKIE_AMOUNT, 0); cc(CC_TUBE_AMOUNT, 0); cc(CC_BPF_LAYER_COUNT, 0);
    // The bus ends in a peak limiter at -1 dBFS. A WAVE 1 retrigger peaks
    // 1.25x a fresh hit, which at 0 dB line gain is limited (as it should
    // be) and then cannot equal the fresh hit sample for sample. These are
    // voice/handover checks, so run them 6 dB down, where the bus is linear.
    midi(0xb0 | MIDI_CHANNEL_KICK, CC_MIX_LINE_GAIN, 40);
    cc(CC_KICK_SHAPE_ABSOLUTE, .5f); cc(CC_KICK_SWEEP_TIME, .5f); cc(CC_DECAY_ABSOLUTE, .6f);
    // Long enough between configurations for every tail to have ended.
    const size_t settle = 5 * 48000;
    struct Mark { size_t at; };
    for(float wave : {0.f, 1.f}) for(int tail : {127, 0})
    {
        cc(CC_HARMONICS, wave); cc(CC_TAIL_DELAY_ABSOLUTE, tail / 127.f);
        bus.clear(); render(settle, 16);
        // Fresh hits with 2- and 16-sample blocks.
        std::vector<size_t> fresh;
        for(int block : {2, 16}){ fresh.push_back(bus.size()); hit(43); render(960, block); release(43); render(settle - 960, block); }
        // The output stage's linear-phase 4x FIR rings (~1e-4) for 12
        // samples ahead of the onset, and its band-limited rise starts a few
        // samples early, so a 1e-5 threshold no longer finds the hit's
        // theta = pi start. The start is structural: voice + dry alignment +
        // output stage; the measured rise must sit just ahead of it.
        double fresh_peak = 0; for(size_t i = fresh[0]; i < fresh[0] + 4800; ++i) fresh_peak = std::max(fresh_peak, (double)fabsf(bus[i]));
        const float onset_threshold = (float)(1e-3 * fresh_peak);
        const size_t rise = Onset(bus, fresh[0], onset_threshold) - fresh[0];
        const size_t latency = KICK_VOICE_LATENCY_SAMPLES + (size_t)clean_alignment.delay + OUTPUT_STAGE_LATENCY_SAMPLES;
        CHECK(rise + 4 >= latency && rise <= latency, "bus onset at %zu, expected just ahead of %zu", rise, latency);
        std::vector<float> a(bus.begin() + (long)fresh[0], bus.begin() + (long)fresh[0] + 48000), b(bus.begin() + (long)fresh[1], bus.begin() + (long)fresh[1] + 48000);
        double diff = 0, peak = 0; for(size_t i = 0; i < a.size(); ++i){ diff = std::max(diff, (double)fabsf(a[i] - b[i])); peak = std::max(peak, (double)fabsf(a[i])); }
        CHECK(Onset(bus, fresh[1], onset_threshold) - fresh[1] == rise, "block size moved the onset");
        CHECK(diff <= 1e-6 * peak, "WAVE %.0f TAIL %d: 2- vs 16-sample blocks differ by %.2e", wave, tail, diff);
        // The bus is not the bare voice (output filters add phase), so only
        // monotonic pitch is asserted here; equality with fresh hits below.
        // First 70 ms only: with TAIL at 0 the amp envelope cuts the hit at ~80 ms.
        const std::vector<float> head(a.begin(), a.begin() + (long)(latency + 3360));
        const SweepResult ra = CheckSweep(head, latency, 43, .5, .5, "callback fresh hit");
        if(wave == 0.f) CHECK(ra.ok && ra.rise <= 2e-6, "callback hit: pitch rises by %.2e", ra.rise);
        const auto ref = Crossings(a, latency + 1, a.size(), peak * 2e-4);
        printf("callback WAVE %.0f TAIL %3d: latency %zu samples (rise from %zu), 2 vs 16-sample blocks max diff %.2e, fitted tau %+.4f%%\n",
               wave, tail, latency, rise, diff, 100 * ra.tau_error);
        // Retriggers: 16ths, long decay. After the 2 ms handover the new hit
        // must be the fresh one: same crossings, same samples.
        for(double bpm : {120.0, 150.0, 185.0}) for(int block : {2, 16})
        {
            const size_t step = (size_t)lround(60.0 / bpm / 4 * kRate / 16) * 16;
            bus.clear(); render(settle, block);
            std::vector<size_t> at;
            for(int h = 0; h < 4; ++h){ at.push_back(bus.size()); hit(43); render(960, block); release(43); render(step - 960, block); }
            render(48000, block);
            double worst_dt = 0, worst_wave = 0, onset_peak_ratio = 0;
            for(int h = 1; h < 4; ++h)
            {
                std::vector<float> seg(bus.begin() + (long)at[(size_t)h], bus.begin() + (long)std::min(bus.size(), at[(size_t)h] + step));
                const size_t window = latency + RAW_909_TAIL_RELEASE_SAMPLES;
                double pk = 0, pk_fresh = 0;
                for(size_t i = latency; i < latency + 480 && i < seg.size(); ++i){ pk = std::max(pk, (double)fabsf(seg[i])); pk_fresh = std::max(pk_fresh, (double)fabsf(a[i])); }
                onset_peak_ratio = std::max(onset_peak_ratio, pk / pk_fresh);
                for(size_t i = window + 32; i < seg.size(); ++i) worst_wave = std::max(worst_wave, (double)fabsf(seg[i] - a[i]));
                const auto cr = Crossings(seg, window + 32, seg.size() - 32, peak * 2e-4);
                for(auto& c : cr)
                {
                    double best = 1e9; for(auto& r : ref) best = std::min(best, fabs(r.t - c.t));
                    worst_dt = std::max(worst_dt, best);
                }
                CHECK(cr.size() > 8, "retrigger %.0f BPM: too few crossings", bpm);
            }
            CHECK(worst_dt <= 1e-3, "WAVE %.0f TAIL %d %.0f BPM block %d: retriggered sweep off the fresh one by %.2e samples", wave, tail, bpm, block, worst_dt);
            CHECK(worst_wave <= 1e-4 * peak, "WAVE %.0f TAIL %d %.0f BPM block %d: retrigger differs from fresh by %.2e after the handover", wave, tail, bpm, block, worst_wave);
            if(block == 2)
                printf("  retrigger %.0f BPM: crossings match fresh within %.1e samples, waveform within %.1e after %u samples, onset peak %.3f x fresh\n",
                       bpm, worst_dt, worst_wave, (unsigned)RAW_909_TAIL_RELEASE_SAMPLES, onset_peak_ratio);
        }
    }
    if(failures){ printf("sweep: %d FAILED checks\n", failures); return 1; }
    printf("PASS: 909 sweep (exponential, monotonic, deterministic, block-size independent) and WAVE sine->saw->square morph\n");
    return 0;
}

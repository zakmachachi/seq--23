// Kick pads 4/12 (PUNCH END decay), the in-path BPF, pad 13's BPF LFO and the
// MIDI beat phase, measured through the production MIDI parser and audio
// callback (the same translation unit the firmware builds).
#include <cassert>
#include <cstdio>
#include <vector>
#define main firmware_main
#include "../../daisy-kick/midi_oled_monitor.cpp"
#undef main
namespace daisy { uint32_t System::now_ms=0; }
static GPIO_TypeDef gp{};static USART_TypeDef ua{};
GPIO_TypeDef* GPIOC=&gp;USART_TypeDef* USART3=&ua;

static uint64_t samples_done=0;
static constexpr unsigned BLOCK=16;
static void CC(uint8_t cc,uint8_t v){ProcessMidiByte(0xbe);ProcessMidiByte(cc);ProcessMidiByte(v);}
static void NoteOn(){CC(CC_KICK_TAIL_PITCH,64);ProcessMidiByte(0x9e);ProcessMidiByte(36);ProcessMidiByte(100);}
static void NoteOff(){ProcessMidiByte(0x8e);ProcessMidiByte(36);ProcessMidiByte(0);}
static float Block(){
    float input[BLOCK]={},a[BLOCK],b[BLOCK];const float* in[]={input,input};float* out[]={a,b};
    AudioCallback(in,out,BLOCK);
    float peak=0;
    for(unsigned i=0;i<BLOCK;++i){assert(std::isfinite(a[i])&&a[i]==b[i]);peak=fmaxf(peak,fabsf(a[i]));}
    samples_done+=BLOCK;daisy::System::now_ms=uint32_t(samples_done*1000/48000);
    return peak;
}
static std::vector<float> Render(unsigned samples){
    std::vector<float> y;
    for(unsigned n=0;n<samples;n+=BLOCK){
        float input[BLOCK]={},a[BLOCK],b[BLOCK];const float* in[]={input,input};float* out[]={a,b};
        AudioCallback(in,out,BLOCK);
        for(unsigned i=0;i<BLOCK;++i){assert(std::isfinite(a[i])&&a[i]==b[i]);y.push_back(a[i]);}
        samples_done+=BLOCK;daisy::System::now_ms=uint32_t(samples_done*1000/48000);
    }
    return y;
}
static std::vector<float> Hit(unsigned samples=24000){
    NoteOn();auto y=Render(960);NoteOff();auto t=Render(samples-960);
    y.insert(y.end(),t.begin(),t.end());return y;
}

// Time (ms after onset) at which the half-cycle peak envelope last falls
// through peak-30 dB, interpolated in dB between neighbouring half cycles.
struct Fall{double t30_ms;float peak;float max_step;float attack_step;};
static Fall Analyse(const std::vector<float>& x){
    size_t onset=0;while(onset<x.size() && fabsf(x[onset])<1e-5f)++onset;
    assert(onset<x.size());
    float peak=0;for(size_t i=onset;i<x.size();++i)peak=fmaxf(peak,fabsf(x[i]));
    std::vector<std::pair<size_t,float>> env;
    size_t start=onset;
    for(size_t i=onset+1;i<x.size();++i){
        if((x[i-1]<0.f)!=(x[i]<0.f) || i+1==x.size()){
            size_t best=start;for(size_t k=start;k<i;++k)if(fabsf(x[k])>fabsf(x[best]))best=k;
            env.emplace_back(best,fabsf(x[best]));start=i;
        }
    }
    const float threshold=peak*powf(10.f,-1.5f);
    size_t last=0;for(size_t k=0;k<env.size();++k)if(env[k].second>=threshold)last=k;
    float max_step=0,attack_step=0;
    for(size_t i=onset+1;i<x.size();++i){
        float step=fabsf(x[i]-x[i-1]);
        if(i<onset+480)attack_step=fmaxf(attack_step,step);else max_step=fmaxf(max_step,step);
    }
    if(last+1>=env.size())return {INFINITY,peak,max_step,attack_step}; // still ringing
    const double d0=20*log10(env[last].second/peak),d1=20*log10(fmax(env[last+1].second,1e-9f)/peak);
    const double f=(-30.0-d0)/(d1-d0);
    const double at=env[last].first+f*(double(env[last+1].first)-env[last].first);
    return {(at-onset)/48.0,peak,max_step,attack_step};
}

// DFT energy in [lo, hi] Hz. The hit starts from silence, so the window is
// flat over the strike (a Hann start would hide it) and tapers only its end.
static double BandEnergy(const std::vector<float>& x,double lo,double hi){
    const size_t n=x.size();double total=0;
    for(double hz=lo;hz<=hi;hz+=48000.0/n){
        double re=0,im=0;
        for(size_t i=0;i<n;++i){
            const double tail=(double(i)-.75*n)/(.25*n);
            double w=tail<=0?1.0:.5+.5*cos(M_PI*tail);
            double ph=2*M_PI*hz*i/48000.0;re+=w*x[i]*cos(ph);im-=w*x[i]*sin(ph);
        }
        total+=re*re+im*im;
    }
    return total;
}

int main(){
    try{firmware_main();}catch(const daisy::HostAudioStarted&){}
    // Clean character, no reverb, default everything else.
    CC(CC_MACKIE_AMOUNT,0);CC(CC_TUBE_AMOUNT,0);CC(CC_RAT_AMOUNT,0);CC(CC_MACRO_FX_REVERB,0);
    CC(CC_TAIL_DELAY_ABSOLUTE,127); // AMP ENV HOLD open: DECAY alone sets the length
    Render(12000);

    // ---- 4. Beat phase: the first clock after Start is the beat.
    ProcessMidiByte(0xfa);assert(!perf_quarter_pending);
    ProcessMidiByte(0xf8);assert(perf_quarter_pending && perf_sixteenth_pending); // F8 #1
    perf_quarter_pending=perf_sixteenth_pending=false;
    for(int i=2;i<=24;++i){ProcessMidiByte(0xf8);assert(!perf_quarter_pending);
        assert(perf_sixteenth_pending==(i==7||i==13||i==19));perf_sixteenth_pending=false;}
    ProcessMidiByte(0xf8);assert(perf_quarter_pending); // F8 #25
    perf_quarter_pending=false;
    for(int i=26;i<=30;++i)ProcessMidiByte(0xf8);
    ProcessMidiByte(0xfc);assert(!midi_running);
    ProcessMidiByte(0xfb);assert(midi_running); // Continue keeps the grid
    for(int i=31;i<=48;++i){ProcessMidiByte(0xf8);assert(!perf_quarter_pending);}
    ProcessMidiByte(0xf8);assert(perf_quarter_pending); // F8 #49
    ProcessMidiByte(0xfc);perf_quarter_pending=perf_sixteenth_pending=false;
    Render(4800);
    puts("PASS: beat phase: quarters on F8 #1, #25, #49 after Start; Continue keeps the count");

    // ---- 1. Pads 4/12: the hit reaches -30 dB at PUNCH END for every DECAY.
    CC(CC_KICK_TEMP_DECAY,127);
    const uint8_t decays[]={0,32,64,100,126,127};
    const uint8_t ends[]={0,32,64,96,127};
    double worst=0;
    const uint8_t shapes[]={13,64,127};
    for(uint8_t shape:shapes)for(uint8_t end:ends)for(uint8_t decay:decays){
        CC(CC_KICK_SHAPE_ABSOLUTE,shape);
        CC(CC_DECAY_ABSOLUTE,decay);CC(CC_KICK_TAIL_START,end);Render(4800);
        auto y=Hit(24000);Fall f=Analyse(y);
        const double target=40.0+end*110.0/127.0;
        const double error=(f.t30_ms-target)/target;
        worst=fmax(worst,fabs(error));
        if(decay==0 || decay==127)
            printf("  SHAPE %3u PUNCH END %3u (%5.1f ms) DECAY %3u: -30 dB at %6.1f ms (%+5.1f%%) peak %.3f\n",
                   shape,end,target,decay,f.t30_ms,100*error,f.peak);
        assert(fabs(error)<=.10);
        assert(f.max_step<=f.attack_step); // the fall adds no step larger than the strike
        Render(19200);
    }
    // Latched per hit: releasing the pad does not lengthen a ringing hit,
    // and pressing it does not cut one that started without it.
    CC(CC_KICK_TAIL_START,0);CC(CC_DECAY_ABSOLUTE,100);CC(CC_KICK_SHAPE_ABSOLUTE,64);Render(4800);
    NoteOn();auto latched=Render(960);NoteOff();CC(CC_KICK_TEMP_DECAY,0);
    {auto t=Render(23040);latched.insert(latched.end(),t.begin(),t.end());}
    assert(fabs(Analyse(latched).t30_ms-40.0)<=4.0);
    NoteOn();auto plain=Render(960);NoteOff();CC(CC_KICK_TEMP_DECAY,127);
    {auto t=Render(23040);plain.insert(plain.end(),t.begin(),t.end());}
    assert(Analyse(plain).t30_ms>200.0);
    CC(CC_KICK_TEMP_DECAY,0);CC(CC_DECAY_ABSOLUTE,64);CC(CC_KICK_TAIL_START,64);CC(CC_KICK_SHAPE_ABSOLUTE,64);Render(48000);
    printf("PASS: pads 4/12 PUNCH END decay within %.1f%% over 3 SHAPE x 6 DECAY x 5 PUNCH END; latched per hit\n",100*worst);

    // ---- 2. BPF: a resonant bank after the distortion, its level on BPF MIX.
    const uint8_t cc800=uint8_t(lroundf(127.f*logf(800.f/MACRO_BPF_LOW_HZ)/logf(MACRO_BPF_HIGH_HZ/MACRO_BPF_LOW_HZ)));
    CC(CC_BPF_LAYER1_FREQUENCY,cc800);const double centre=macro_bpf_target_hz[0];
    // Hits start from silence (3 s apart) so only the BPF differs.
    CC(CC_DECAY_ABSOLUTE,40);
    CC(CC_BPF_LAYER_COUNT,0);Render(144000);auto off=Hit(14400);Render(144000);
    // BPF MIX 0 with a layer on: nothing is added, sample for sample.
    CC(CC_BPF_RETURN_MIX,0);CC(CC_BPF_LAYER_COUNT,42);Render(144000);auto muted=Hit(14400);Render(144000);
    float muted_diff=0;for(size_t i=0;i<off.size();++i)muted_diff=fmaxf(muted_diff,fabsf(muted[i]-off[i]));
    assert(muted_diff==0.f && macro_bpf_return_bank.idle);
    CC(CC_BPF_LAYER_COUNT,0);CC(CC_BPF_RETURN_MIX,64);Render(144000);
    // Layer count latches at Note-On: the first hit carries the change.
    CC(CC_BPF_LAYER_COUNT,42);Render(9600);auto first=Hit(14400);Render(144000);
    auto on=Hit(14400);Render(24000);
    const double first_rise=10*log10(BandEnergy(first,centre*.95,centre*1.05)/BandEnergy(off,centre*.95,centre*1.05));
    const double rise=10*log10(BandEnergy(on,centre*.95,centre*1.05)/BandEnergy(off,centre*.95,centre*1.05));
    float peak_off=0,peak_on=0;for(float v:off)peak_off=fmaxf(peak_off,fabsf(v));for(float v:on)peak_on=fmaxf(peak_on,fabsf(v));
    printf("  BPF 1 layer at %.0f Hz, BPF MIX default, no model: band +%.1f dB (first hit after the change +%.1f dB), peak %.3f -> %.3f\n",
           centre,rise,first_rise,peak_off,peak_on);
    assert(rise>=4.0 && first_rise>=4.0);
    // Every centre and layer count stays finite/stable; report peaks at BPF MIX max.
    CC(CC_BPF_RETURN_MIX,127);
    float max_peak[4]={};
    for(uint8_t layers=0;layers<4;++layers)for(uint8_t f=0;f<128;f+=21){
        CC(CC_BPF_LAYER_COUNT,uint8_t(layers*42+(layers==3)));
        CC(CC_BPF_LAYER1_FREQUENCY,f);CC(CC_BPF_LAYER2_FREQUENCY,uint8_t(127-f));CC(CC_BPF_LAYER3_FREQUENCY,uint8_t((f+64)&127));
        Render(4800);auto y=Hit(14400);
        for(float v:y)max_peak[layers]=fmaxf(max_peak[layers],fabsf(v));
        auto after=Render(48000);float tail=0;
        for(size_t i=after.size()-960;i<after.size();++i)tail=fmaxf(tail,fabsf(after[i]));
        assert(tail<1e-3f); // rings out: no self-oscillation
    }
    // The same three centres stacked on one frequency, the hottest case.
    float stacked=0;
    for(uint8_t f=0;f<128;f+=21){
        CC(CC_BPF_LAYER_COUNT,127);
        CC(CC_BPF_LAYER1_FREQUENCY,f);CC(CC_BPF_LAYER2_FREQUENCY,f);CC(CC_BPF_LAYER3_FREQUENCY,f);
        Render(4800);auto y=Hit(14400);for(float v:y)stacked=fmaxf(stacked,fabsf(v));
    }
    printf("  BPF MIX max output peaks: layers 0 %.3f, 1 %.3f, 2 %.3f, 3 %.3f; 3 stacked on one centre %.3f\n",
           max_peak[0],max_peak[1],max_peak[2],max_peak[3],stacked);
    puts("PASS: BPF bank: exact bypass at BPF MIX 0, audible at the default, finite at every centre/layer count");

    // ---- 3. Pad 13 BPF LFO: one triangle per bar on the clock, restore on release.
    // BPF MIX is at 0 here: a held BPF pad plays at the default level anyway.
    CC(CC_BPF_RETURN_MIX,0);CC(CC_BPF_LAYER_COUNT,85);
    CC(CC_BPF_LAYER1_FREQUENCY,20);CC(CC_BPF_LAYER2_FREQUENCY,60);CC(CC_BPF_LAYER3_FREQUENCY,100);
    Render(9600);
    const uint8_t saved_count=macro_bpf_layer_count;float saved_hz[3];
    for(int i=0;i<3;++i)saved_hz[i]=macro_bpf_target_hz[i];
    // 21 ms clocks (119 BPM): 63 blocks of 16 samples per clock.
    unsigned clock=0;
    auto Clocked=[&](unsigned clocks,bool kicks,std::vector<float>* hz,float* peak){
        for(unsigned c=0;c<clocks;++c){
            ProcessMidiByte(0xf8);
            const bool beat=(clock++%24)==0;
            if(beat && kicks)NoteOn();
            for(int b=0;b<63;++b){
                float p=Block();if(peak)*peak=fmaxf(*peak,p);
                if(hz)hz->push_back(kick_bpf_lfo.active?kick_bpf_lfo.hz:0.f);
                if(beat && kicks && b==0)NoteOff();
            }
        }
    };
    ProcessMidiByte(0xfa);clock=0;Clocked(96,true,nullptr,nullptr);
    assert(fabsf(perf_quarter_note_ms-504.f)<1.f);
    Clocked(30,true,nullptr,nullptr); // mid-beat: clock 126 = beat 5 + 6 clocks
    CC(CC_KICK_BPF_LFO,127);
    std::vector<float> hz;float sweep_peak=0;
    Clocked(18,true,&hz,&sweep_peak);
    for(float v:hz)assert(v==0.f); // waits for the next quarter edge
    hz.clear();
    Clocked(96*2,true,&hz,&sweep_peak);
    const unsigned per_clock=63;
    assert(hz[0]==heldfx::KickBpfLfo::LOW_HZ && macro_bpf_layer_count==1);
    size_t top=0;for(size_t i=0;i<96*per_clock;++i)if(hz[i]>hz[top])top=i;
    size_t bottom=96*per_clock/2;for(size_t i=bottom;i<hz.size()-96*per_clock/4;++i)if(hz[i]<hz[bottom])bottom=i;
    const double top_clocks=double(top)/per_clock,bottom_clocks=double(bottom)/per_clock;
    printf("  BPF LFO: low %.0f Hz at start, high %.0f Hz after %.2f clocks, low again after %.2f clocks (bar = 96); peak %.3f\n",
           hz[0],hz[top],top_clocks,bottom_clocks,sweep_peak);
    assert(hz[top]>3100.f && fabs(top_clocks-48)<=1.0 && fabs(bottom_clocks-96)<=1.0);
    // Pad 9 held with 13: 13 wins; lifting 13 returns pad 9's rolled bands.
    CC(heldfx::LAYERS,heldfx::BPF_HELD);CC(heldfx::KEEPALIVE,127);
    Clocked(24,true,nullptr,&sweep_peak);
    assert(macro_bpf_layer_count==1 && held_fx_engine.KickBpfEngaged());
    CC(CC_KICK_BPF_LFO,0);CC(heldfx::KEEPALIVE,127);Clocked(2,true,nullptr,nullptr);
    assert(macro_bpf_layer_count==3 && macro_bpf_layer_count_latched==3);
    for(int i=0;i<3;++i)assert(macro_bpf_target_hz[i]==held_fx_engine.kickBpfHz[i]);
    CC(heldfx::LAYERS,0);Clocked(30,true,nullptr,nullptr);
    assert(!held_fx_engine.KickBpfEngaged());
    assert(macro_bpf_layer_count==saved_count && macro_bpf_layer_count_latched==saved_count);
    for(int i=0;i<3;++i)assert(macro_bpf_target_hz[i]==saved_hz[i]);
    // Pad 13 alone: release restores Menu 2 at once, the bank glides back
    // and BPF MIX returns to the knob (0 here: the bank stops).
    CC(CC_KICK_BPF_LFO,127);Clocked(40,true,nullptr,&sweep_peak);
    assert(macro_bpf_layer_count==1 && !macro_bpf_return_bank.idle &&
           param_bpf_return>PARAM_BPF_RETURN_DEFAULT*.99f && param_bpf_return<=PARAM_BPF_RETURN_DEFAULT);
    float release_step=0,prior=0;
    CC(CC_KICK_BPF_LFO,0);
    {auto y=Render(14400);for(float v:y){release_step=fmaxf(release_step,fabsf(v-prior));prior=v;}}
    assert(macro_bpf_layer_count==saved_count && param_bpf_return==0.f && macro_bpf_return_bank.idle);
    for(int i=0;i<3;++i)assert(macro_bpf_target_hz[i]==saved_hz[i] &&
        fabsf(macro_bpf_return_bank.current_hz[i]-saved_hz[i])<saved_hz[i]*.001f);
    // Stopped transport: starts at once and free-runs at the last tempo.
    ProcessMidiByte(0xfc);Render(4800);
    CC(CC_KICK_BPF_LFO,127);Block();assert(kick_bpf_lfo.active && kick_bpf_lfo.hz==heldfx::KickBpfLfo::LOW_HZ);
    Render(unsigned(4*.504*48000/BLOCK/2)*BLOCK);
    assert(kick_bpf_lfo.hz>3000.f);
    CC(CC_KICK_BPF_LFO,0);Render(4800);assert(!kick_bpf_lfo.active && macro_bpf_layer_count==saved_count);
    printf("PASS: pad 13 BPF LFO: 1 cycle/bar from the low end on the clock, pad 9 precedence, restore on release (max step %.4f)\n",release_step);
}

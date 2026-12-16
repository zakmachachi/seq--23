#include "../dsp/Engine.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

static void Message(synth::Engine& e,uint8_t status,uint8_t a,uint8_t b){
    e.Midi(status);e.Midi(a);e.Midi(b);
}
static float Render(synth::Engine& e,unsigned count){
    float peak=0.f;
    for(unsigned i=0;i<count;++i){float l,r;e.TickOutput(l,r);assert(std::isfinite(l));assert(r==0.f);peak=fmaxf(peak,fabsf(l));}
    return peak;
}
static bool SameBits(float a,float b){return memcmp(&a,&b,sizeof a)==0;}
static bool Settled(float x){return x==0.f||std::fpclassify(x)==FP_NORMAL;}
static float Db(float ratio){return 20.f*log10f(ratio);}

// Steady-state sine gain of the fx chain (HPF only enabled by the caller).
static float SineGain(synth::Open303Fx& fx,float hz){
    double in=0.,out=0.;
    for(unsigned i=0;i<96000;++i){
        const float x=.5f*sinf(2.f*3.14159265f*hz*float(i)/48000.f);
        const float y=fx.Process(x,1000.f);
        if(i>=48000){in+=double(x)*x;out+=double(y)*y;}
    }
    return float(sqrt(out/in));
}

// One Engine run: a fresh Open303 voice, accent/resonance-heavy notes on a
// 120 BPM MIDI clock. `setup` CCs are sent first; `late` CCs at sample `lateAt`.
struct Cc{uint8_t cc,value;};
static std::vector<float> EngineRun(const std::vector<Cc>& setup,const std::vector<Cc>& late,unsigned lateAt,
                                    unsigned ticks,synth::Engine** keep=nullptr){
    synth::Open303Acid::VoicePointer()=nullptr; // rebuild the shared voice: identical start state
    auto* e=new synth::Engine();e->Init();
    Message(*e,0xbb,21,127);Message(*e,0xbb,22,110);Message(*e,0xbb,24,127);Message(*e,0xbb,28,127);
    for(const Cc& c:setup)Message(*e,0xbb,c.cc,c.value);
    e->Midi(0xfa);
    std::vector<float> out;out.reserve(ticks*1000);
    for(unsigned t=0;t<ticks;++t){
        if(out.size()>=lateAt&&out.size()<lateAt+1000)for(const Cc& c:late)Message(*e,0xbb,c.cc,c.value);
        if(t%6==0)Message(*e,0x9b,uint8_t(33+(t*7)%36),t%12==0?127:90);
        if(t%6==4)Message(*e,0x8b,uint8_t(33+((t-4)*7)%36),0);
        e->Midi(0xf8);
        for(unsigned i=0;i<1000;++i){float l,r;e->TickOutput(l,r);out.push_back(l);}
    }
    if(keep)*keep=e;else delete e;
    return out;
}

int main(){
    static synth::Open303Fx fx;
    fx.SetDistortionModel(64); // RAT selected, amount zero is an exact bypass.
    const float bypass=fx.Process(.25f,1000.f);
    assert(bypass==.25f&&fx.rat.configuredRate==0.f&&fx.delayWrite==0);

    // ---- HPF: 24 dB/oct, 20 Hz..1 kHz, exact bypass at zero ----
    assert(fabsf(synth::Open303Fx::HpfCutoffHz(1)-20.6f)<.2f);
    assert(fabsf(synth::Open303Fx::HpfCutoffHz(127)-1000.f)<1.f);
    assert(fabsf(synth::Open303Fx::HpfCutoffHz(75)-200.f)<3.f);
    fx.SetHpfAmount(64);
    {   // A 1.0 step passes the edge, then its DC is removed.
        float first=fx.Process(1.f,1000.f),last=0.f;
        for(unsigned i=0;i<9600;++i)last=fx.Process(1.f,1000.f);
        assert(first>.99f&&first<=1.001f&&fabsf(last)<1e-3f);
    }
    fx.SetHpfAmount(0);for(unsigned i=0;i<synth::Open303Fx::HPF_FADE;++i)fx.Process(0.f,1000.f);
    assert(fx.Process(.25f,1000.f)==.25f&&fx.hpfFade==0&&fx.hpf1.s1==0.f);
    fx.SetHpfAmount(75);fx.hpfCutoff=fx.hpfCutoffTarget=200.f;fx.TuneHpf();
    const float hp50=Db(SineGain(fx,50.f)),hp100=Db(SineGain(fx,100.f)),hp1k=Db(SineGain(fx,1000.f));
    const float hp20=Db(SineGain(fx,20.f));
    printf("HPF @200 Hz: 20 Hz %.1f dB, 50 Hz %.1f dB, 100 Hz %.1f dB, 1 kHz %.2f dB\n",hp20,hp50,hp100,hp1k);
    assert(hp50<=-36.f&&hp100<=-18.f&&fabsf(hp1k)<=1.f);
    {   // Click-free engage/disengage and a fast cutoff sweep; then exact bypass.
        static synth::Open303Fx h;
        float prev=0.f,step=0.f,steady=0.f;
        for(unsigned i=0;i<48000;++i){
            if(i==8000)h.SetHpfAmount(127);
            if(i==20000)h.SetHpfAmount(1);
            if(i==30000)h.SetHpfAmount(127);
            if(i==40000)h.SetHpfAmount(0);
            const float x=.5f*sinf(2.f*3.14159265f*300.f*float(i)/48000.f);
            const float y=h.Process(x,1000.f);
            assert(std::isfinite(y));
            if(i>0)step=fmaxf(step,fabsf(y-prev));
            if(i>0&&i<8000)steady=fmaxf(steady,fabsf(y-prev));
            if(i>40000+synth::Open303Fx::HPF_FADE)assert(SameBits(y,x));
            prev=y;
        }
        printf("HPF transitions: max step %.5f vs dry sine step %.5f\n",step,steady);
        assert(step<=steady*1.1f);
    }
    fx.SetHpfAmount(0);for(unsigned i=0;i<synth::Open303Fx::HPF_FADE;++i)fx.Process(0.f,1000.f);

    fx.delayRate=0;fx.SetDelayAmount(127);
    float echo=0.f;
    for(unsigned i=0;i<6200;++i){
        const float y=fx.Process(i==0?1.f:0.f,1000.f);
        if(i>=5990)echo=fmaxf(echo,fabsf(y));
    }
    assert(echo>.4f);
    const unsigned writeBefore=fx.delayWrite;
    fx.SetDelayAmount(0);
    assert(fx.Process(.25f,1000.f)==.25f&&fx.delayWrite==writeBefore);
    fx.SetRatAmount(127);
    float ratPeak=0.f;
    for(unsigned i=0;i<64;++i){
        float x=.2f*sinf(float(i)*.19f);
        ratPeak=fmaxf(ratPeak,fabsf(fx.Process(x,1000.f)));
    }
    assert(std::isfinite(ratPeak)&&ratPeak>0.f&&ratPeak<1.f);

    // ---- Bar LFO dual band-pass (CC80 depth, CC109 period) ----
    assert(synth::Open303Fx::BarPhase(48.f,1)==.5f&&synth::Open303Fx::BarPhase(96.f,2)==.5f);
    assert(synth::Open303Fx::BarPhase(192.f,4)==.5f&&synth::Open303Fx::BarPhase(384.f,8)==.5f);
    assert(synth::Open303Fx::BarPhase(96.f,1)==0.f&&synth::Open303Fx::BarPhase(767.f,8)>.99f);
    {   // Period quantisation as the Teensy sends it (0,1,2,4,8).
        static synth::Open303Fx q;const uint8_t in[]={0,1,2,3,4,7,8,127},want[]={0,1,2,2,4,4,8,8};
        for(unsigned i=0;i<8;++i){q.SetBpfPeriod(in[i]);assert(q.bpfPeriod==want[i]);}
    }
    {   // Both bands mirror around 4x the note (220 Hz -> 880 Hz): spread
        // +-2.5 octaves on the bar downbeat / half bar, crossing at 1/4 and 3/4.
        static synth::Open303Fx b;b.SetBpfDepth(127);b.SetBpfPeriod(1);
        const float ticks[4]={0.f,24.f,48.f,72.f};
        float up[4],down[4],h4[4];
        for(unsigned p=0;p<4;++p){
            double re=0.,im=0.;
            for(unsigned i=0;i<24000;++i){
                const float x=.3f*(2.f*(float(i%218)/218.f)-1.f); // ~220 Hz saw
                const float y=b.Process(x,1000.f,ticks[p],220.f);
                const double w=2.*3.14159265358979*4.*double(i%218)/218.; // its 4th harmonic
                if(i>=24000-21800){re+=y*cos(w);im+=y*sin(w);}
            }
            up[p]=b.bpfUpHz;down[p]=b.bpfDownHz;h4[p]=float(sqrt(re*re+im*im)/10900.);
        }
        printf("BPF bands (Hz) phase 0: %.0f/%.0f  0.25: %.0f/%.0f  0.5: %.0f/%.0f  0.75: %.0f/%.0f\n",
               up[0],down[0],up[1],down[1],up[2],down[2],up[3],down[3]);
        printf("BPF 4th-harmonic level phase 0: %.1f dB  0.25: %.1f dB  0.5: %.1f dB  0.75: %.1f dB (dry %.1f dB)\n",
               Db(h4[0]),Db(h4[1]),Db(h4[2]),Db(h4[3]),Db(.6f/(3.14159265f*4.f)));
        const float spread=880.f*powf(2.f,2.5f);
        assert(fabsf(up[0]-880.f*880.f/spread)<3.f&&fabsf(down[0]-spread)<15.f);
        assert(fabsf(up[2]-spread)<15.f&&fabsf(down[2]-880.f*880.f/spread)<3.f);
        for(unsigned p=1;p<4;p+=2)assert(fabsf(up[p]-880.f)<3.f&&fabsf(down[p]-880.f)<3.f);
        assert(Db(h4[1]/h4[0])>10.f&&Db(h4[3]/h4[2])>10.f); // audibly moves
    }
    {   // Exact bypass: depth 0 or period 0 never runs the filters; full RAT,
        // delay and HPF chain stays bit-identical to an fx without the stage.
        static synth::Open303Fx a,ref,c;
        for(synth::Open303Fx* f:{&a,&ref,&c}){f->SetDistortionModel(64);f->SetRatAmount(70);f->SetDelayAmount(90);f->SetHpfAmount(40);}
        a.SetBpfPeriod(4);         // depth 0
        c.SetBpfDepth(127);        // period 0 = OFF
        for(unsigned i=0;i<48000;++i){
            const float x=.4f*sinf(float(i)*.031f)+.2f*((i/97)%2?1.f:-1.f);
            const float r=ref.Process(x,1000.f,float(i%768),330.f);
            assert(SameBits(a.Process(x,1000.f,float(i%768),330.f),r));
            assert(SameBits(c.Process(x,1000.f,float(i%768),330.f),r));
        }
        assert(a.bpfUp.s1==0.f&&a.bpfDown.s2==0.f&&c.bpfUp.s1==0.f&&a.bpfFade==0&&c.bpfFade==0);
    }
    {   // Engage/disengage by depth and by period: click-free fades that land
        // on exact bypass (output == input) with the filters reset.
        static synth::Open303Fx b;
        float prev=0.f,step=0.f,dryStep=0.f,wetStep=0.f;
        for(unsigned i=0;i<120000;++i){
            if(i==10000){b.SetBpfDepth(127);b.SetBpfPeriod(1);}
            if(i==50000)b.SetBpfDepth(0);
            if(i==70000)b.SetBpfDepth(127);
            if(i==100000)b.SetBpfPeriod(0);
            const float x=.3f*sinf(2.f*3.14159265f*880.f*float(i)/48000.f);
            const float y=b.Process(x,1000.f,24.f,220.f); // bands crossed on the note's 4th harmonic
            const float d=fabsf(y-prev);prev=y;
            if(i==0)continue;
            step=fmaxf(step,d);
            if(i<10000)dryStep=fmaxf(dryStep,d);
            if(i>40000&&i<50000)wetStep=fmaxf(wetStep,d);
            if((i>50000+synth::Open303Fx::BPF_FADE&&i<70000)||i>100000+synth::Open303Fx::BPF_FADE){
                assert(SameBits(y,x));assert(b.bpfUp.s1==0.f&&b.bpfDown.s1==0.f);
            }
        }
        printf("BPF transitions: max step %.4f, steady dry %.4f, steady wet %.4f\n",step,dryStep,wetStep);
        assert(wetStep>2.f*dryStep&&step<=1.05f*wetStep);
    }
    {   // No NaN or denormal build-up: impulse then 10 s silence, then abuse.
        static synth::Open303Fx d;d.SetBpfDepth(127);d.SetBpfPeriod(2);d.SetHpfAmount(127);
        for(unsigned i=0;i<480000;++i)assert(std::isfinite(d.Process(i==0?1.f:0.f,1000.f,float(i%768)*.01f,110.f)));
        for(const synth::Open303Svf* s:{&d.bpfUp,&d.bpfDown,&d.hpf1,&d.hpf2})assert(Settled(s->s1)&&Settled(s->s2));
        for(unsigned i=0;i<48000;++i)assert(std::isfinite(d.Process((i/7)%2?80.f:-80.f,1000.f,float(i%768),2000.f)));
    }

    // ---- MIDI bar clock: 24 PPQN, first F8 after Start is the downbeat ----
    {
        static synth::Engine e;e.Init();
        Render(e,4800);assert(fabsf(e.BarTicks()-4.8f)<.01f); // free-runs at 120 BPM with no clock
        e.Midi(0xfa);Render(e,700);assert(e.BarTicks()==0.f); // holds the downbeat until the first F8
        e.Midi(0xf8);assert(e.BarTicks()==0.f);
        Render(e,500);assert(fabsf(e.BarTicks()-.5f)<.01f);
        Render(e,2000);assert(e.BarTicks()==1.f);             // capped at the next tick
        for(unsigned t=1;t<=48;++t){e.Midi(0xf8);Render(e,1000);}
        assert(e.barTick==48&&synth::Open303Fx::BarPhase(e.BarTicks(),1)>.5f-1e-4f);
        for(unsigned t=49;t<=96;++t){e.Midi(0xf8);if(t<96)Render(e,1000);}
        assert(e.BarTicks()==96.f&&synth::Open303Fx::BarPhase(e.BarTicks(),1)==0.f&&synth::Open303Fx::BarPhase(e.BarTicks(),2)==.5f);
        e.Midi(0xfc);Render(e,5000);e.Midi(0xf8);Render(e,5000);
        assert(e.BarTicks()==96.f);                            // Stop freezes, clocks while stopped ignored
        e.Midi(0xfb);e.Midi(0xf8);assert(e.BarTicks()==97.f);  // Continue resumes counting
        Render(e,60000);assert(e.BarTicks()>100.f);            // stale clock: free-runs again
        e.Midi(0xfa);e.Midi(0xf8);assert(e.BarTicks()==0.f);   // Start: back to the downbeat
        Message(e,0x9b,57,100);Render(e,200);
        assert(fabsf(e.acid.OscillatorHz()-220.f)<.5f);       // band-pass tracking input
        Message(e,0x8b,57,0);Render(e,9600);
    }
    {   // Engine: depth 0 (period 4) and period 0 (depth 127) are bit-identical to no BPF.
        const unsigned ticks=480;
        const std::vector<float> ref=EngineRun({},{},~0u,ticks);
        const std::vector<float> d0=EngineRun({{80,0},{109,4}},{},~0u,ticks);
        const std::vector<float> p0=EngineRun({{80,127},{109,0}},{},~0u,ticks);
        for(size_t i=0;i<ref.size();++i)assert(SameBits(d0[i],ref[i])&&SameBits(p0[i],ref[i]));
        // Full depth at every period stays inside the DAC range; then turning
        // the depth off returns to the bit-identical dry chain once the fade
        // and the ceiling's release are complete.
        const std::vector<float> dark=EngineRun({{20,0}},{},~0u,ticks); // cutoff fully down
        float worst=0.f,worstFree=0.f;
        for(uint8_t period:{1,2,4,8}){
            synth::Engine* e=nullptr;
            const std::vector<float> on=EngineRun({{80,127},{109,period},{20,0}},{{80,0}},240000,ticks,&e);
            float peak=0.f;for(size_t i=0;i<240000;++i)peak=fmaxf(peak,fabsf(on[i]));
            worst=fmaxf(worst,peak);
            assert(e->ceiling.gain==1.f&&e->fx.bpfFade==0);delete e;
            for(size_t i=240000+48000;i<on.size();++i)assert(SameBits(on[i],dark[i]));
        }
        {   // Same material without the ceiling, to report what it catches.
            synth::Open303Acid::VoicePointer()=nullptr;
            static synth::Engine raw;raw.Init();
            Message(raw,0xbb,21,127);Message(raw,0xbb,22,110);Message(raw,0xbb,24,127);Message(raw,0xbb,28,127);
            Message(raw,0xbb,80,127);Message(raw,0xbb,109,1);Message(raw,0xbb,20,0);raw.Midi(0xfa);
            for(unsigned t=0;t<ticks;++t){
                if(t%6==0)Message(raw,0x9b,uint8_t(33+(t*7)%36),t%12==0?127:90);
                if(t%6==4)Message(raw,0x8b,uint8_t(33+((t-4)*7)%36),0);
                raw.Midi(0xf8);
                for(unsigned i=0;i<1000;++i){
                    raw.ceiling.gain=1.f;raw.ceiling.hold=0;
                    const float y=raw.Tick(); // gain now holds what the ceiling applied
                    worstFree=fmaxf(worstFree,fabsf(y/raw.ceiling.gain));
                }
            }
        }
        float dry=0.f;for(float y:dark)dry=fmaxf(dry,fabsf(y));
        printf("Full-depth BPF peak: %.3f before ceiling, %.4f at DAC (ceiling %.2f); dry chain %.3f\n",
               worstFree,worst,synth::PeakCeiling::LEVEL,dry);
        assert(worst<=synth::PeakCeiling::LEVEL*1.0001f&&worst>dry);
    }

    synth::Open303Acid::VoicePointer()=nullptr;
    static synth::Engine e;e.Init();
    unsigned seen=0;float maximum=0.f;
    // The three sequencer synth channels all reach the same mono Open303
    // immediately. Repeated short notes model tight sixteenth-note gates.
    for(unsigned i=0;i<96;++i){
        const uint8_t channel=uint8_t(11+(i%3));
        const uint8_t note=uint8_t(36+(i%36));
        Message(e,uint8_t(0x90|channel),note,100);
        const float peak=Render(e,96);
        if(peak>0.002f)++seen;
        maximum=fmaxf(maximum,peak);
        Message(e,uint8_t(0x80|channel),note,0);
        Render(e,64);
    }
    assert(seen==96);
    assert(maximum<1.f);
    assert(e.acid.currentNote<0);
    printf("Open303-only path: %u/96 short MIDI notes rendered; peak %.4f; release completed\n",seen,maximum);
}

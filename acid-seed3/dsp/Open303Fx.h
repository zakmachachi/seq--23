#pragma once
#include "../../include/FixedDelayTap.h"
#include "../../include/RatDistortion.h"
#include <math.h>

namespace synth {
// Zero-delay-feedback state-variable filter (same topology as Blocks.h SVF).
// Coefficients are set at control rate; Band() is the unity-peak band-pass
// and High() the high-pass output.
struct Open303Svf {
    float g=.1f,k=1.f,a=1.f,s1=0.f,s2=0.f;
    // tan(x) as a continued fraction; relative error < 2e-6 up to 0.63 rad
    // (9.6 kHz at 48 kHz), so no libm tanf is linked.
    static float Tan(float x){const float x2=x*x;return x*(105.f-10.f*x2)/(105.f-45.f*x2+x2*x2);}
    void Tune(float hz,float k_){
        constexpr float pi=3.14159265358979323846f;
        g=Tan(pi*hz/48000.f);k=k_;a=1.f/(1.f+g*(g+k));
    }
    void Reset(){s1=s2=0.f;}
    void Flush(){if(fabsf(s1)<1e-20f)s1=0.f;if(fabsf(s2)<1e-20f)s2=0.f;}
    float Band(float x){
        const float v1=a*(s1+g*(x-s2)),v2=s2+g*v1;
        s1=2.f*v1-s1;s2=2.f*v2-s2;return k*v1;
    }
    float High(float x){
        const float v1=a*(s1+g*(x-s2)),v2=s2+g*v1;
        s1=2.f*v1-s1;s2=2.f*v2-s2;return x-k*v1-v2;
    }
};

// Output peak ceiling for the band-pass stage's resonant boost (the
// pre-Open303 chain caught it with its look-ahead output limiter). Instant
// attack, so |output| <= LEVEL on every sample; 20 ms hold, then a ~100 ms
// release that lands exactly on unity gain, where it is bit-transparent.
struct PeakCeiling {
    static constexpr float LEVEL=.9f;
    float gain=1.f;
    unsigned hold=0;
    float Process(float x){
        if(hold)--hold;
        else if(gain<1.f){gain+=(1.f-gain)*2.08e-4f+1e-6f;if(gain>1.f)gain=1.f;}
        const float a=fabsf(x);
        if(a*gain>LEVEL){gain=LEVEL/a;hold=960;}
        return x*gain;
    }
};

// Optional, explicitly bypassable post-voice stages only: bar-synced dual
// band-pass, shared RAT model, tempo-synced delay, erosion, then a
// 24 dB/oct high-pass.
struct Open303Fx {
    static constexpr unsigned DELAY_SIZE=65536;
    float delay[DELAY_SIZE]={};
    unsigned delayWrite=0,delayValid=0;
    FixedDelayTap delayTap;
    RatDistortion rat;
    float ratAmount=0.f,delayAmount=0.f,hpfAmount=0.f;
    uint8_t distortionModel=0,delayRate=64;
    uint8_t controlCounter=0;

    // Linear on/off fades land exactly on 0 (bypass: stage not executed) and 1.
    static constexpr int BPF_FADE=960; // 20 ms
    static constexpr int HPF_FADE=480; // 10 ms

    // Bar-LFO dual band-pass (pre-Open303 SynthFx acid mode). CC80 depth,
    // CC109 period in bars (0 = off). Two SVF bands move in opposite
    // directions around the note's 4th harmonic, following a bar triangle.
    Open303Svf bpfUp,bpfDown;
    float bpfDepthTarget=0.f,bpfDepth=0.f; // smoothed CC80/127
    float bpfMotion=0.f,bpfWet=0.f,bpfCentre=440.f,bpfQ=.75f;
    float bpfUpHz=440.f,bpfDownHz=440.f,bpfPhase=0.f;
    int bpfFade=0;
    uint8_t bpfPeriod=0;

    // Erosion (CC85), as the pre-Open303 chain had it: a short delay line
    // read at a moving distance of up to 63 samples. The distance follows a
    // sine at four times the played note; turning the amount up replaces
    // that sine with noise and brings in more of the eroded signal.
    float erosion[128]={};
    float erosionTarget=0.f,erosionAmount=0.f,erosionPhase=0.f;
    unsigned erosionWrite=0;
    uint32_t erosionRng=0x48a71f29;

    // 24 dB/oct Butterworth high-pass: two cascaded 2-pole sections.
    Open303Svf hpf1,hpf2;
    float hpfCutoff=20.f,hpfCutoffTarget=20.f;
    int hpfFade=0;
    bool hpfOn=false;

    void SetDistortionModel(uint8_t value){
        const uint8_t model=value==64?2:value>=96?1:0;
        if(model!=2||distortionModel!=2)rat.Reset();
        distortionModel=model;
    }
    void SetRatAmount(uint8_t value){
        const float next=value/127.f;
        if(value==0)rat.Reset();
        ratAmount=next;
    }
    void SetDelayAmount(uint8_t value){
        if(value==0){
            // Discard stored repeats while bypassed. Re-enabling starts a
            // fresh buffer and cannot reveal stale audio from before bypass.
            delayValid=0;delayTap.Reset();
        }
        delayAmount=value/127.f;
    }
    static float HpfCutoffHz(uint8_t value){return 20.f*powf(50.f,value/127.f);} // 20.6 Hz..1 kHz
    void TuneHpf(){
        // Butterworth 4th order: section Qs 0.5412 and 1.3066 (k = 1/Q).
        hpf1.Tune(hpfCutoff,1.847759f);hpf2.Tune(hpfCutoff,.765367f);
    }
    void SetHpfAmount(uint8_t value){
        hpfAmount=value/127.f;
        hpfOn=value>0;
        if(!value)return;
        hpfCutoffTarget=HpfCutoffHz(value);
        if(hpfFade==0){
            // Engaging from bypass: start clean at the requested cutoff.
            hpf1.Reset();hpf2.Reset();hpfCutoff=hpfCutoffTarget;TuneHpf();
        }
    }
    void SetErosionAmount(uint8_t value){erosionTarget=value/127.f;}
    bool ErosionRunning()const{return erosionTarget>0.f||erosionAmount>0.f;}
    float ProcessErosion(float y,float trackingHz){
        if(!ErosionRunning())return y; // exact bypass, stage not executed
        erosionAmount+=.0007f*(erosionTarget-erosionAmount);
        if(erosionTarget<=0.f&&erosionAmount<1e-4f){
            // Faded out (the mix below is under 3e-8 here): back to bypass.
            erosionAmount=erosionPhase=0.f;erosionWrite=0;
            for(float& v:erosion)v=0.f;
            return y;
        }
        const float x=erosionAmount;
        erosionRng^=erosionRng<<13;erosionRng^=erosionRng>>17;erosionRng^=erosionRng<<5;
        const float noise=float(erosionRng>>8)*(2.f/16777215.f)-1.f;
        const float tracked=trackingHz*4.f;
        erosionPhase+=(tracked<90.f?90.f:tracked>9000.f?9000.f:tracked)*(1.f/48000.f);
        if(erosionPhase>=1.f)erosionPhase-=1.f;
        // Sine of the phase as two parabolas (within 0.06 of sinf: it only
        // steers the read distance, and costs a tenth of the libm call).
        const float half=erosionPhase<.5f?erosionPhase:erosionPhase-.5f;
        const float arch=16.f*half*(.5f-half);
        const float modulation=(1.f-x)*(erosionPhase<.5f?arch:-arch)+x*noise;
        const float d=1.f+62.f*x*x*(.5f+.5f*modulation);
        erosion[erosionWrite]=y;
        const int whole=int(d);const float frac=d-float(whole);
        const unsigned i=(erosionWrite+128u-unsigned(whole))&127u,j=(i+127u)&127u;
        const float crushed=erosion[i]+(erosion[j]-erosion[i])*frac;
        erosionWrite=(erosionWrite+1u)&127u;
        return y+(crushed-y)*(x*x*(3.f-2.f*x));
    }
    void SetBpfDepth(uint8_t value){bpfDepthTarget=value/127.f;}
    void SetBpfPeriod(uint8_t value){bpfPeriod=value>=8?8:value>=4?4:value>=2?2:value?1:0;}
    bool BpfEngaged()const{return bpfPeriod&&bpfDepthTarget>0.f;}
    bool BpfRunning()const{return bpfFade>0||BpfEngaged();}
    // Bar triangle phase from the MIDI clock position (ticks within 8 bars).
    static float BarPhase(float barTicks,unsigned bars){
        const float length=96.f*float(bars>=8?8:bars>=4?4:bars>=2?2:1);
        while(barTicks>=length)barTicks-=length;
        if(barTicks<0.f)barTicks=0.f;
        return barTicks/length;
    }

    void TuneBpf(){
        const float x=bpfDepth,q=.75f+4.75f*x*x;
        bpfQ=q>4.f?4.f:q; // Blocks.h SVF clamps Q to 0.5..4
        const float ratio=expf(.6931472f*bpfMotion); // 2^motion
        const float up=bpfCentre*ratio,down=bpfCentre/ratio;
        bpfUpHz=up<30.f?30.f:up>9500.f?9500.f:up;
        bpfDownHz=down<30.f?30.f:down>9500.f?9500.f:down;
        bpfUp.Tune(bpfUpHz,1.f/bpfQ);bpfDown.Tune(bpfDownHz,1.f/bpfQ);
    }
    void Control(float barTicks,float trackingHz){
        // Old per-sample one-pole rates (.0007 depth, .001 motion/wet/centre)
        // applied once per 16 samples: 1-(1-r)^16.
        constexpr float depthRate=.011141f,slowRate=.015880f;
        bpfDepth+=depthRate*(bpfDepthTarget-bpfDepth);
        if(bpfDepthTarget<=0.f&&bpfDepth<1e-6f)bpfDepth=0.f;
        const float x=bpfDepth;
        bpfPhase=bpfPeriod?BarPhase(barTicks,bpfPeriod):0.f;
        const float motion=bpfPeriod?(1.f-4.f*fabsf(bpfPhase-.5f))*2.5f*x*x:0.f;
        float centreTarget=trackingHz*4.f;
        centreTarget=centreTarget<220.f?220.f:centreTarget>4200.f?4200.f:centreTarget;
        if(!BpfRunning()){
            // Bypassed: keep the controls current so re-engaging starts where
            // the old continuously running stage would have been.
            bpfMotion=motion;bpfCentre=centreTarget;bpfWet=0.f;
        }else{
            bpfMotion+=slowRate*(motion-bpfMotion);
            bpfWet+=slowRate*((bpfPeriod?x:0.f)-bpfWet);
            bpfCentre+=slowRate*(centreTarget-bpfCentre);
            TuneBpf();bpfUp.Flush();bpfDown.Flush();
        }
        if(hpfOn||hpfFade>0){
            hpfCutoff+=.022f*(hpfCutoffTarget-hpfCutoff); // ~15 ms glide
            TuneHpf();hpf1.Flush();hpf2.Flush();
        }
    }

    float ProcessBpf(float input){
        if(BpfEngaged()){if(bpfFade==0)TuneBpf();if(bpfFade<BPF_FADE)++bpfFade;}
        else if(bpfFade>0)--bpfFade;
        else return input;
        const float band=.5f*(bpfUp.Band(input)+bpfDown.Band(input));
        // At full depth the resonant mid peak adds 4.62x the dry signal,
        // approximately +15 dB at the moving filter centres.
        const float peakBoost=4.6234f*bpfDepth;
        const float gate=float(bpfFade)*(1.f/BPF_FADE);
        const float y=input+gate*bpfWet*peakBoost*band;
        if(bpfFade==0){bpfUp.Reset();bpfDown.Reset();}
        return y;
    }
    float ProcessHpf(float input){
        if(hpfOn){if(hpfFade<HPF_FADE)++hpfFade;}
        else if(hpfFade>0)--hpfFade;
        else return input;
        const float wet=hpf2.High(hpf1.High(input));
        if(hpfFade==HPF_FADE)return wet;
        const float y=input+(wet-input)*(float(hpfFade)*(1.f/HPF_FADE));
        if(hpfFade==0){hpf1.Reset();hpf2.Reset();}
        return y;
    }

    // afterDrive joins behind the band-pass and the RAT: the Hoover and the
    // Screech, which each have the RAT to themselves (see MachineRat.h).
    float Process(float input,float midiClockPeriodSamples,float barTicks=0.f,float trackingHz=110.f,
                  float afterDrive=0.f){
        if((controlCounter++&15u)==0)Control(barTicks,trackingHz);
        float y=ProcessBpf(input);
        if(distortionModel==2&&ratAmount>0.f)
            y=rat.Process(y,ratAmount,48000.f);
        if(afterDrive!=0.f)y+=afterDrive;

        if(delayAmount>0.f){
            static const float quarterNotes[7]={.25f,.5f,1.f,1.5f,2.f,3.f,4.f};
            unsigned rate=(unsigned(delayRate)*6u+63u)/127u;
            if(rate>6u)rate=6u;
            float wanted=midiClockPeriodSamples*24.f*quarterNotes[rate];
            wanted=fmaxf(960.f,fminf(65000.f,wanted));
            float echo=delayTap.Process(delay,DELAY_SIZE,delayWrite,delayValid,wanted);
            const float feedback=.12f+.48f*delayAmount;
            delay[delayWrite]=fmaxf(-4.f,fminf(4.f,y+echo*feedback));
            delayWrite=(delayWrite+1)&(DELAY_SIZE-1);
            if(delayValid<DELAY_SIZE)++delayValid;
            y+=echo*(.55f*delayAmount);
        }

        y=ProcessErosion(y,trackingHz);
        // Last in the chain so nothing after it regenerates bass.
        y=ProcessHpf(y);
        return isfinite(y)?y:0.f;
    }
};
}

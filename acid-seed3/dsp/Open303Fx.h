#pragma once
#include "../../include/FixedDelayTap.h"
#include "../../include/RatDistortion.h"
#include <math.h>

namespace synth {
// Optional, explicitly bypassable post-Open303 stages only: shared RAT model,
// tempo-synced delay, then a gentle sub/low-frequency high-pass.
struct Open303Fx {
    static constexpr unsigned DELAY_SIZE=65536;
    float delay[DELAY_SIZE]={};
    unsigned delayWrite=0,delayValid=0;
    FixedDelayTap delayTap;
    RatDistortion rat;
    float ratAmount=0.f,delayAmount=0.f,hpfAmount=0.f;
    float hpfLow=0.f,hpfA=0.f;
    uint8_t distortionModel=0,delayRate=64;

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
    void SetHpfAmount(uint8_t value){
        if(value==0){hpfLow=0.f;hpfA=0.f;}
        else {
            constexpr float pi=3.14159265358979323846f;
            const float amount=value/127.f;
            const float cutoff=25.f*powf(6.f,amount);
            hpfA=1.f-expf(-2.f*pi*cutoff/48000.f);
        }
        hpfAmount=value/127.f;
    }

    float Process(float input,float midiClockPeriodSamples){
        float y=input;
        if(distortionModel==2&&ratAmount>0.f)
            y=rat.Process(y,ratAmount,48000.f);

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

        if(hpfAmount>0.f){
            hpfLow+=hpfA*(y-hpfLow);
            y-=hpfLow;
        }
        return isfinite(y)?y:0.f;
    }
};
}

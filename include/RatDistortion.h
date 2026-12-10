#pragma once
#include <math.h>

// Shared embedded RAT-style op-amp / antiparallel-diode distortion core.
// Input/output are normalized audio. `amount` controls the Distortion pot's
// gain range; the RAT's post-diode Filter is held at a useful mid setting.
struct RatDistortion {
    float inputLp=0.f,toneLp=0.f,previousInput=0.f;
    float preA=.001f,toneA=.12f;
    float configuredRate=0.f;
    void Reset(){inputLp=toneLp=previousInput=0.f;}
    void SetSampleRate(float sampleRate){
        if(!(sampleRate>1000.f))sampleRate=48000.f;
        if(fabsf(configuredRate-sampleRate)<.5f)return;
        configuredRate=sampleRate;
        constexpr float pi=3.14159265358979323846f;
        const float osRate=sampleRate*4.f;
        preA=1.f-expf(-2.f*pi*14.f/osRate);  // input coupling capacitor
        toneA=1.f-expf(-2.f*pi*4200.f/osRate); // RAT post-clip tone network
    }
    float Process(float input,float amount,float sampleRate=48000.f){
        SetSampleRate(sampleRate);
        if(!isfinite(input))input=0.f;
        amount=fminf(1.f,fmaxf(0.f,amount));
        const float drive=1.f+79.f*amount*amount;
        float output=0.f;
        // Four linearly interpolated substeps reduce aliasing from the diode
        // knee without allocating buffers or changing either machine's rate.
        for(unsigned i=1;i<=4;++i){
            const float x=previousInput+(input-previousInput)*(float(i)*.25f);
            inputLp+=preA*(x-inputLp);
            const float hp=x-inputLp;
            const float opamp=hp*drive;
            // Antiparallel silicon diodes in the LM308 feedback loop: a soft,
            // nearly symmetrical knee around the forward drop, not a hard clip.
            const float clipped=.58f*tanhf(opamp/.58f);
            toneLp+=toneA*(clipped-toneLp);
            output=toneLp;
        }
        previousInput=input;
        return amount<=0.f?input:output;
    }
};

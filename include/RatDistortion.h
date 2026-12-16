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
    // For a host that runs its own 4x polyphase interpolator and decimator
    // (the Daisy kick): the Distortion pot's op-amp gain for `amount`, and
    // one sample at 4x the rate given to SetSampleRate() through the same
    // coupling high-pass, gain, diode knee and tone low-pass as Process(),
    // without Process()'s interpolated substeps. The knee is antiderivative
    // anti-aliased (RatKneeAdaa below). Process() is unchanged.
    static float Drive(float amount){
        amount=fminf(1.f,fmaxf(0.f,amount));
        return 1.f+79.f*amount*amount;
    }
    template<class Knee>
    float ProcessOversampled(float x,float drive,Knee& knee){
        inputLp+=preA*(x-inputLp);
        const float hp=x-inputLp;
        const float clipped=.58f*knee.Process(hp*drive/.58f);
        toneLp+=toneA*(clipped-toneLp);
        return toneLp;
    }
};

// First-order antiderivative anti-aliasing of tanh: the mean of tanh over
// the segment between consecutive inputs, (F(u1)-F(u0))/(u1-u0) with
// F(u) = log cosh u = |u| + log1p(exp(-2|u|)) - ln 2. Splitting off |u|
// keeps it exact in float (|u1|-|u0| and u1-u0 are exact for nearby same-
// sign values), so it adds no noise; near-equal inputs fall back to tanh at
// the midpoint (the two agree to ~-100 dB there). Delays half a sample at
// the rate it runs at. Separate from RatDistortion so that struct's layout
// is unchanged for the Acid Seed.
// The log term is only evaluated when the antiderivative branch is taken
// (g0 is recomputed from u0 if the previous sample skipped it), so silence
// and low levels cost one tanh per sample instead of three transcendentals.
struct RatKneeAdaa {
    float u0=0.f,g0=.69314718f;
    bool g0Valid=false;
    void Reset(){u0=0.f;g0=.69314718f;g0Valid=true;}
    static float LogTerm(float a){ // log1p(exp(-2a)), a >= 0
        return a>40.f?0.f:(a>9.f?expf(-2.f*a):log1pf(expf(-2.f*a)));
    }
    float Process(float u){
        const float d=u-u0;
        float y;
        if(fabsf(d)>.02f){
            const float a=fabsf(u),g=LogTerm(a);
            if(!g0Valid)g0=LogTerm(fabsf(u0));
            y=((a-fabsf(u0))+(g-g0))/d;
            g0=g;g0Valid=true;
        }else{
            y=tanhf(.5f*(u+u0));
            g0Valid=false;
        }
        u0=u;
        return y;
    }
};

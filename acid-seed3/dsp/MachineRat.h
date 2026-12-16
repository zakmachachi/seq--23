#pragma once
#include <math.h>
namespace synth {
// The RAT, levelled for the Hoover and the Screech.
//
// The RAT's diodes clip at 0.58 and its Distortion pot starts at a gain of
// one. The acid's effects chain feeds it the voice as it is; the other two
// machines, raised to the acid's level, arrived at 1.5 to 2.5: clipped flat
// to a third of their peak, their dynamics gone and the tone filter in,
// from the first step of the knob. Here a machine goes in at `trim` times
// its own level, which puts its peaks near 0.3, and comes back up by the
// same amount, so:
//
//   - the first quarter of the knob fades from the clean voice into the
//     RAT (its 4.2 kHz tone filter is not switched in at once);
//   - low amounts are an overdrive on the peaks, not a square wave;
//   - the make-up gain falls as the diodes take over (x1 down to `floor`,
//     most of it by a third of the knob), so the knob adds distortion and
//     little loudness: a clipped voice holds its level between hits, and
//     without this it comes out 9 to 15 dB louder.
//
// The circuit is RatDistortion's (include/RatDistortion.h): 14 Hz coupling
// high-pass, op-amp gain 1 + 79 a^2, diode knee at 0.58, 4.2 kHz tone
// low-pass, four interpolated substeps. The knee here is a rational
// approximation of tanh (within 2.4 %) instead of four tanhf calls per
// sample: with a RAT on each machine and everything playing, libm's cost
// the audio callback its deadline.
struct MachineRat {
    float inputLp=0.f,toneLp=0.f,previousInput=0.f;
    float madeFor=-1.f,makeup=1.f,drive=1.f;
    bool on=false;
    // 1 - exp(-2 pi f / 192000) for 14 Hz and 4.2 kHz.
    static constexpr float PRE_A=4.5804e-4f,TONE_A=.128416f;
    static float Knee(float u){ // tanh(u), |error| < 0.024
        u=u<-3.f?-3.f:u>3.f?3.f:u;
        const float u2=u*u;
        return u*(27.f+u2)/(27.f+9.f*u2);
    }
    void Reset(){inputLp=toneLp=previousInput=0.f;}
    float Process(float x,float amount,float trim,float floor){
        if(amount<=0.f){
            if(on){Reset();on=false;}
            return x; // exact bypass
        }
        on=true;
        if(amount>1.f)amount=1.f;
        if(amount!=madeFor){
            madeFor=amount;
            drive=(1.f+79.f*amount*amount)/.58f;
            makeup=.58f*(floor+(1.f-floor)*expf(-25.f*amount*amount))/trim;
        }
        const float input=x*trim,step=(input-previousInput)*.25f;
        float v=previousInput;
        for(unsigned i=0;i<4;++i){
            v+=step;
            inputLp+=PRE_A*(v-inputLp);
            toneLp+=TONE_A*(Knee((v-inputLp)*drive)-toneLp);
        }
        previousInput=input;
        const float wet=toneLp*makeup;
        float mix=amount*4.f;
        if(mix>=1.f)return wet;
        mix=mix*mix*(3.f-2.f*mix);
        return x+(wet-x)*mix;
    }
};
}

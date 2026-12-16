#pragma once
#include "Blocks.h"
#include "MachineRat.h"
#include "../../include/SoftSynthProtocol.h"
namespace synth {
struct Hoover {
    static constexpr float MOVEMENT_SPEED=1.4f; // 40% faster; MIDI bar lengths unchanged.
    float target[6]={},p[6]={},phase=0,pwmPhase=0,frequency=110,noteHz=110;
    float delay[4096]={},chorusPhase[3]={0,.333333f,.666667f},tap[6]={},tapIncrement[6]={},width=.25f,step=0;
    float bandMix=-1,level=.75f,motion=0,ampValue=0,drive=1;
    float widthTarget=.25f,stepTarget=0,mixSmooth=0,levelSmooth=.75f,velocity=1,velocitySmooth=1;
    float pitchBottom=-12,pitchSpan=18;
    unsigned write=0,control=0,period=4;int note=-1;bool slide=false;
    TLEnvelope amp,pitch;SVF core,decimator,body,band[2];DC dc[2];
    // Optional RAT on the voice itself, ahead of the chorus. After the
    // chorus it clips the sum of the six moving copies flat, and the
    // swell and beating between them, which is the Hoover, is gone.
    MachineRat rat;float ratAmount=0.f;
    static constexpr float RAT_TRIM=.45f; // the voice peaks at 0.6 to 0.9 here
    static constexpr float RAT_FLOOR=.40f;
    Hoover(){
        for(unsigned i=0;i<6;++i)p[i]=target[i]=softsynth::HOOVER_DEFAULTS[i]/127.f;
        decimator.Tune(15000,.707f,SR*2);body.Tune(700,.707f,SR*2);
        amp.junoCurve=pitch.junoCurve=true;
        // Initialise delay positions; never sweep up from a zero-length delay.
        for(unsigned i=0;i<6;++i)tap[i]=48.f*BaseDelay(i);
    }
    static float BaseDelay(unsigned i){static const float bases[6]={7.3f,11.1f,16.7f,8.9f,13.3f,18.1f};return bases[i];}
    void CC(uint8_t cc,uint8_t v){
        if(cc>=70&&cc<=75){target[cc-70]=v/127.f;if(cc==73)bandMix=-1;}
        if(cc==76)period=v<32?0:v<96?4:8;
        if(cc==77)bandMix=v/127.f*.75f;
        if(cc==78)level=v/127.f;
        if(cc==29)slide=v>=64;
    }
    void On(uint8_t n,uint8_t v){note=n;velocity=.6f+.4f*sqrtf(v/127.f);noteHz=440.f*exp2f((int(n)-69)/12.f);if(!slide){amp.On();pitch.value=0;pitch.On();frequency=noteHz;}slide=false;}
    void Off(uint8_t n){if(note==n){amp.Off();pitch.Off();note=-1;}}
    void Panic(){amp.Off();pitch.Off();note=-1;slide=false;}
    float Read(float samples)const{
        float pos=Wrap((float(write)-samples)/4096.f)*4096.f;
        int i=int(pos);float f=pos-i;
        float a=delay[(i-1)&4095],b=delay[i&4095],c=delay[(i+1)&4095],d=delay[(i+2)&4095];
        return b+.5f*f*(c-a+f*(2*a-5*b+4*c-d+f*(3*(b-c)+d-a)));
    }
    void Tick(const Clock& clock,uint32_t now,float& left,float& right){
        if(control++%32==0){
            for(unsigned i=0;i<6;++i)p[i]+=.0645f*(target[i]-p[i]);
            float h=p[0],s=p[1],c=p[2],b=p[3],m=p[4],z=p[5]*p[5];
            // Rodox/What-The contour: fast but nonzero attack and release,
            // raised intermediate times, and all three levels held high. The
            // old low L2/L3 values made every note collapse into a click.
            amp.t[0]=.004f+.006f*h*h;amp.t[1]=.14f+.35f*h*h;amp.t[2]=.25f+.75f*h*h;amp.t[3]=.028f+.082f*h*h;
            amp.l[0]=1;amp.l[1]=.90f+.08f*h;amp.l[2]=.76f+.20f*h;
            // Keep the characteristic scoop/overshoot, but stop treating the
            // Hoover like a laser kick. Movement supports the body instead of
            // dominating the onset.
            pitchBottom=-5.f-3.f*h;pitchSpan=-pitchBottom+2.f+2.f*h;
            pitch.t[0]=.18f-.07f*h;pitch.t[1]=.18f+.08f*h;pitch.t[2]=.35f+.25f*h;pitch.t[3]=amp.t[3];
            for(unsigned i=0;i<4;++i){amp.t[i]/=MOVEMENT_SPEED;pitch.t[i]/=MOVEMENT_SPEED;}
            pitch.l[0]=1;pitch.l[1]=(1.2f-pitchBottom)/pitchSpan;pitch.l[2]=-pitchBottom/pitchSpan;
            pwmPhase=Wrap(pwmPhase+32.f/SR*MOVEMENT_SPEED*(.8f+7.2f*s*s));
            // d=0 is a full ramp plus 50% pulse; d approaches .5 for narrow teeth.
            widthTarget=Clamp(.24f+(.015f+.215f*s)*Tri(pwmPhase),.01f,.47f);
            frequency+=(noteHz-frequency)*.03482f; // Original glide time / 1.4.
            stepTarget=Clamp(frequency*exp2f((pitchBottom+pitchSpan*pitch.value)/12.f),20.f,7000.f)/(SR*8.f);
            drive=1+6*z;core.Tune(3800+6200*z,.707f,SR*2);
            static const float rateRatio[3]={.81f,1.f,1.27f};
            for(unsigned i=0;i<3;++i)chorusPhase[i]=Wrap(chorusPhase[i]+32.f/SR*MOVEMENT_SPEED*(.35f+1.7f*c*c)*rateRatio[i]);
            for(unsigned i=0;i<6;++i){
                float desired=48.f*(BaseDelay(i)+(.25f+3.25f*c)*sinf(2*PI*(chorusPhase[i%3]+(i>=3?.43f:0.f))));
                // Continuous fractional-delay motion, not 32-sample position jumps.
                tapIncrement[i]=Clamp((desired-tap[i])/32.f,-.055f,.055f);
            }
            float dest=period?Tri(clock.Phase(period,now))*2.5f*m*m:0;
            motion+=.0645f*(dest-motion);
            float centre=220.f*powf(4200.f/220.f,b);
            band[0].Tune(centre*exp2f(motion),.7f+3.1f*b*b);
            band[1].Tune(centre*exp2f(-motion),.7f+3.1f*b*b);
        }
        width+=.03f*(widthTarget-width);step+=.03f*(stepTarget-step);
        velocitySmooth+=.004f*(velocity-velocitySmooth);
        ampValue=amp.Tick()*velocitySmooth;pitch.Tick();float out=0;
        for(unsigned os=0;os<2;++os){
            phase=Wrap(phase+step);float ph=Wrap(phase*4),dt=step*4;
            // Alpha saw-03 geometry: unchanged ramp slope, gated TWICE per period.
            // Pulse rising edge coincides with the second ramp window.
            float d=width,edge=.5f+d;
            float pulse=2.f*((ph>=edge?1.f:0.f)-(.5f-d))+Blep(Wrap(ph-edge),dt)-Blep(ph,dt);
            float raw=(ph>=d && ph<.5f)||(ph>=edge)?ph:0.f;
            float saw=2.f*(raw-(.5f-.5f*d-d*d))
                +d*Blep(Wrap(ph-d),dt)-.5f*Blep(Wrap(ph-.5f),dt)
                +edge*Blep(Wrap(ph-edge),dt)-Blep(ph,dt);
            // One-octave divider mode supports the reference's sustained body.
            float subPhase=Wrap(phase*2),subDt=step*2;
            float sub=(subPhase<.5f?1.f:-1.f)+Blep(subPhase,subDt)-Blep(Wrap(subPhase-.5f),subDt);
            float x=.48f*saw+.30f*pulse+(.28f-.06f*p[5]*p[5])*sub;
            float low=body.Process(x);x+=.35f*p[5]*p[5]*(x-low);
            x=core.Process(Sat(x*drive))/sqrtf(drive);
            x=(1-p[5]*p[5])*x+p[5]*p[5]*Sat(x*(1+3*p[5]))*.65f;
            out=decimator.Process(x)*ampValue;
        }
        out=rat.Process(out,ratAmount,RAT_TRIM,RAT_FLOOR);
        delay[write]=out;
        float wet[2]={};float extra=p[2]*p[2],norm=1+2*extra;
        for(unsigned i=0;i<6;++i){tap[i]+=tapIncrement[i];wet[i/3]+=Read(fmaxf(4.f,tap[i]))*(i%3==0?1.f:extra)/norm;}
        write=(write+1)&4095;
        float blend=.68f*sqrtf(p[2]),mix=bandMix<0?.58f*Smooth(p[3]):bandMix;
        mixSmooth+=.002f*(mix-mixSmooth);levelSmooth+=.002f*(level-levelSmooth);
        float* result[2]={&left,&right};
        for(unsigned i=0;i<2;++i){float x=out*(1-blend)+wet[i]*blend;x=(x+mixSmooth*band[i].Process(x,true))/(1+.5f*mixSmooth);*result[i]=dc[i].Process(x)*levelSmooth*.65f;}
    }
};
}

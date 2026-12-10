#include "../dsp/Engine.h"
#include <cassert>
#include <cmath>
#include <cstdio>

static void Message(synth::Engine& e,uint8_t status,uint8_t a,uint8_t b){
    e.Midi(status);e.Midi(a);e.Midi(b);
}
static float Render(synth::Engine& e,unsigned count){
    float peak=0.f;
    for(unsigned i=0;i<count;++i){float l,r;e.TickOutput(l,r);assert(std::isfinite(l));assert(r==0.f);peak=fmaxf(peak,fabsf(l));}
    return peak;
}
int main(){
    synth::Open303Fx fx;
    fx.SetDistortionModel(64); // RAT selected, amount zero is an exact bypass.
    const float bypass=fx.Process(.25f,1000.f);
    assert(bypass==.25f&&fx.rat.configuredRate==0.f&&fx.delayWrite==0);
    fx.SetHpfAmount(64);const float filtered=fx.Process(1.f,1000.f);
    assert(filtered<1.f&&filtered>.8f);
    fx.SetHpfAmount(0);assert(fx.Process(.25f,1000.f)==.25f);

    fx.SetHpfAmount(0);fx.delayRate=0;fx.SetDelayAmount(127);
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

    synth::Engine e;e.Init();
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

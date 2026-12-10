#pragma once
#include "Open303Acid.h"
#include "Open303Fx.h"
#include "../../include/SoftSynthProtocol.h"

namespace synth {
// Minimal Acid firmware path: MIDI parser -> one Open303 voice -> DAC.
// The three established synth channels share the monophonic instrument.
struct Engine {
    Open303Acid acid;
    Open303Fx fx;
    uint8_t status=0, data=0, count=0;
    uint32_t samples=0;
    uint32_t lastClockSample=0;
    float midiClockPeriodSamples=1000.f; // 120 BPM fallback, 24 PPQN
    bool haveMidiClock=false;

    void Init(){ Open303Acid::InitVoice(); acid.Activate(); }
    void Panic(){ acid.Panic(); }
    void Discontinuity(){ status=count=0; Panic(); }

    void Midi(uint8_t b){
        if(b==0xf8){
            if(haveMidiClock){
                const uint32_t delta=samples-lastClockSample;
                if(delta>=300&&delta<=8000)
                    midiClockPeriodSamples=.75f*midiClockPeriodSamples+.25f*float(delta);
            }
            lastClockSample=samples;haveMidiClock=true;return;
        }
        if(b==0xfa||b==0xfb){haveMidiClock=false;return;}
        if(b==0xfc||b==0xff){Panic();haveMidiClock=false;return;}
        if(b>=0xf8) return;
        if(b&0x80){ status=b<0xf0?b:0; count=0; return; }
        if(!status) return;
        const uint8_t type=status&0xf0;
        if(type==0xc0||type==0xd0) return;
        if(count++==0){ data=b; return; }
        count=0;
        const uint8_t channel=status&0x0f;
        if(softsynth::VoiceIndex(channel)<0) return;
        if(type==0x90 && b){
            acid.NoteOn(data,b);
        }else if(type==0x80 || type==0x90){
            acid.NoteOff(data);
        }else if(type==0xb0){
            // Keep the established Acid CC map; effect and machine-selection
            // messages are ignored; the optional post-voice stages are explicit.
            if(data>=20&&data<=30) acid.SetCC(data,b);
            else if(data==81) fx.SetRatAmount(b);
            else if(data==82) fx.SetHpfAmount(b);
            else if(data==83) fx.SetDelayAmount(b);
            else if(data==softsynth::DIST_MODEL) fx.SetDistortionModel(b);
            else if(data==softsynth::ACID_DELAY_RATE) fx.delayRate=b;
            else if(data==120||data==123) Panic();
        }else if(type==0xe0 && channel==softsynth::CHANNEL){
            acid.SetPitchBend(uint16_t(data)|(uint16_t(b)<<7));
        }
    }

    float Tick(){
        ++samples;
        // Leave headroom for Open303's internal nonlinear ladder without a
        // post-voice limiter or compressor flattening its transients.
        constexpr float OUTPUT_HEADROOM=0.16f;
        float y=acid.Tick();
        const uint32_t clockAge=samples-lastClockSample;
        const bool clockFresh=haveMidiClock&&clockAge<uint32_t(midiClockPeriodSamples*48.f);
        const float clockPeriod=clockFresh?midiClockPeriodSamples:1000.f;
        y=fx.Process(y,clockPeriod)*OUTPUT_HEADROOM;
        return isfinite(y)?y:0.f;
    }
    void TickOutput(float& left,float& right){ left=Tick();right=0.f; }
};
}

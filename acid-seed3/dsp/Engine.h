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
    PeakCeiling ceiling;
    uint8_t status=0, data=0, count=0;
    uint32_t samples=0;
    uint32_t lastClockSample=0;
    float midiClockPeriodSamples=1000.f; // 120 BPM fallback, 24 PPQN
    bool haveMidiClock=false;
    // Bar position for the band-pass LFO: 24 PPQN, 96 ticks per 4/4 bar,
    // wrapped at 8 bars. Per the MIDI spec the first F8 after Start is tick 0
    // (the downbeat). Between clocks the position is interpolated by sample
    // count, capped at the next tick; without a fresh clock it free-runs at
    // the last estimated tempo (120 BPM until a clock is seen). Stop freezes
    // it, Continue resumes counting from the frozen position.
    static constexpr uint32_t BAR_TICK_WRAP=768;
    uint32_t barTick=0,lastBarEventSample=0;
    float barFraction=0.f,barTickIncrement=1.f/1000.f;
    bool barStartPending=false,barStopped=false,barClockSeen=false;

    void Init(){ Open303Acid::InitVoice(); acid.Activate(); }
    void Panic(){ acid.Panic(); }
    void Discontinuity(){ status=count=0; Panic(); }

    void Midi(uint8_t b){
        if(b==0xf8){
            if(haveMidiClock){
                const uint32_t delta=samples-lastClockSample;
                if(delta>=300&&delta<=8000){
                    midiClockPeriodSamples=.75f*midiClockPeriodSamples+.25f*float(delta);
                    barTickIncrement=1.f/midiClockPeriodSamples;
                }
            }
            lastClockSample=samples;haveMidiClock=true;
            if(!barStopped){
                if(barStartPending)barTick=0;
                else if(++barTick>=BAR_TICK_WRAP)barTick=0;
                barStartPending=false;barFraction=0.f;
                lastBarEventSample=samples;barClockSeen=true;
            }
            return;
        }
        if(b==0xfa){
            barTick=0;barFraction=0.f;barStartPending=true;barStopped=false;
            lastBarEventSample=samples;barClockSeen=true;
        }
        if(b==0xfb){barStopped=false;lastBarEventSample=samples;barClockSeen=true;}
        if(b==0xfa||b==0xfb){haveMidiClock=false;return;}
        if(b==0xfc)barStopped=true;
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
            else if(data==softsynth::FX_BASE) fx.SetBpfDepth(b);
            else if(data==softsynth::ACID_BPF_PERIOD) fx.SetBpfPeriod(b);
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
        const uint32_t staleSamples=uint32_t(midiClockPeriodSamples*48.f);
        const uint32_t clockAge=samples-lastClockSample;
        const bool clockFresh=haveMidiClock&&clockAge<staleSamples;
        const float clockPeriod=clockFresh?midiClockPeriodSamples:1000.f;
        AdvanceBar(staleSamples);
        y=fx.Process(y,clockPeriod,BarTicks(),acid.OscillatorHz())*OUTPUT_HEADROOM;
        // The band-pass boosts resonant peaks up to ~4.6x; keep the DAC below
        // full scale. Untouched (and exact) once the stage and its release end.
        if(fx.BpfRunning()||ceiling.gain<1.f)y=ceiling.Process(y);
        return isfinite(y)?y:0.f;
    }
    void AdvanceBar(uint32_t staleSamples){
        if(barStopped)return;
        const bool locked=barClockSeen&&samples-lastBarEventSample<staleSamples;
        if(barStartPending&&locked)return; // hold the downbeat until the first F8
        barFraction+=barTickIncrement;
        if(barFraction<1.f)return;
        if(locked){barFraction=1.f;return;} // wait for the next F8
        barFraction-=1.f;
        if(++barTick>=BAR_TICK_WRAP)barTick=0;
    }
    float BarTicks()const{return float(barTick)+barFraction;}
    void TickOutput(float& left,float& right){ left=Tick();right=0.f; }
};
}

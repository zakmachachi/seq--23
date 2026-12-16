#pragma once
#include "Open303Acid.h"
#include "Open303Fx.h"
#include "Hoover.h"
#include "Screech.h"
#include "Skitter.h"
#include "../../include/SoftSynthProtocol.h"

namespace synth {
// Acid firmware path: MIDI parser -> voices -> shared effects -> DAC.
//
// Three machines, one voice each: the Open303 acid, the Hoover and the
// Screech. Each of the three synth channels plays the machine its last
// CC119 chose (0 Acid, 64 Screech, 127 Hoover; Acid until told otherwise),
// so rows on different channels can sound different machines at once, and
// rows that choose the same machine share its one voice. The machines are
// summed into the shared effects. A machine nobody plays is not run, and
// with only the acid in use the output is the acid path alone, unchanged.
struct Engine {
    Open303Acid acid;
    Hoover hoover;
    Screech screech;
    Open303Fx fx;
    PeakCeiling ceiling;
    Clock clock;                     // MIDI bar phase for the Hoover's motion
    Skitter skitter;                 // CC87: clock-locked gating of the voices
    uint8_t machine[softsynth::CHANNEL_COUNT]={}; // 0 Acid, 1 Hoover, 2 Screech
    uint8_t lastMachine=0;           // whose pitch the band-pass follows
    // The Hoover's chorus line is 4096 samples: once its envelope has been
    // closed for two line lengths everything in it is silent.
    static constexpr uint32_t HOOVER_TAIL=8192;
    uint32_t hooverQuiet=HOOVER_TAIL;
    // The effects were levelled for the Open303, whose output is scaled by
    // OUTPUT_HEADROOM (0.16) after them, so the other two machines are
    // raised going in. The Hoover comes out at the level it was designed
    // for (x1 overall), which sits with an accented, resonant acid line;
    // the Screech is 4 dB under its old level, which was 6 dB above both.
    static constexpr float HOOVER_GAIN=6.25f;
    static constexpr float SCREECH_GAIN=4.f;
    // Each of the two has the RAT to itself, levelled for it (MachineRat.h),
    // and joins the acid behind the acid's band-pass and RAT.
    MachineRat screechRat;
    static constexpr float SCREECH_RAT_TRIM=.6f; // the Screech peaks at 0.4 to 0.54
    static constexpr float SCREECH_RAT_FLOOR=.25f;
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
    void Panic(){ acid.Panic(); hoover.Panic(); screech.Panic(); }
    bool HooverRunning()const{return hooverQuiet<HOOVER_TAIL;}
    bool ScreechRunning()const{return screech.shot[0].active||screech.shot[1].active;}
    void SetMachine(uint8_t index,uint8_t value){
        const uint8_t next=value==64?2:value>=64?1:0;
        if(next==machine[index])return;
        // Release whatever this channel was holding on its old machine.
        if(machine[index]==2)screech.Panic();
        else if(machine[index]==1)hoover.Panic();
        else acid.Panic();
        machine[index]=next;
    }
    void Discontinuity(){ status=count=0; Panic(); }

    void Midi(uint8_t b){
        if(b>=0xf8)clock.Realtime(b,samples);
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
        const int8_t index=softsynth::VoiceIndex(channel);
        if(index<0) return;
        const uint8_t which=machine[index];
        if(type==0x90 && b){
            lastMachine=which;
            if(which==2)screech.On(data,b);
            else if(which==1){hoover.On(data,b);hooverQuiet=0;}
            else acid.NoteOn(data,b);
        }else if(type==0x80 || type==0x90){
            if(which==2)screech.Off(data);
            else if(which==1)hoover.Off(data);
            else acid.NoteOff(data);
        }else if(type==0xb0){
            // The established CC maps: 20..30 Acid, 70..78 Hoover, 90..97
            // Screech. CC29 (slide into the next note) goes to the machine
            // this channel plays. Other messages are ignored; the optional
            // post-voice stages are explicit.
            if(data==softsynth::ENGINE) SetMachine(uint8_t(index),b);
            else if(data==softsynth::SLIDE&&which==1) hoover.CC(data,b);
            else if(data==softsynth::SLIDE&&which==2) {}
            else if(data>=20&&data<=30) acid.SetCC(data,b);
            else if(data>=70&&data<=78) hoover.CC(data,b);
            else if(data>=90&&data<=97) screech.CC(data,b);
            else if(data==softsynth::FX_BASE) fx.SetBpfDepth(b);
            else if(data==softsynth::ACID_BPF_PERIOD) fx.SetBpfPeriod(b);
            else if(data==81) fx.SetRatAmount(b);
            else if(data==82) fx.SetHpfAmount(b);
            else if(data==83) fx.SetDelayAmount(b);
            else if(data==85) fx.SetErosionAmount(b);
            else if(data==softsynth::SKITTER) skitter.Set(b);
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
        float trackingHz=acid.OscillatorHz();
        float othersOut=0.f;
        bool others=false;
        const float machineRat=fx.distortionModel==2?fx.ratAmount:0.f;
        if(HooverRunning()){
            float l=0.f,r=0.f;
            // The Hoover takes the RAT inside its voice, ahead of its chorus.
            hoover.ratAmount=machineRat;
            hoover.Tick(clock,samples,l,r);
            othersOut=.5f*(l+r)*HOOVER_GAIN;
            if(hoover.amp.stage==5)++hooverQuiet;else hooverQuiet=0;
            if(lastMachine==1)trackingHz=hoover.frequency;
            others=true;
        }
        if(ScreechRunning()){
            othersOut+=screechRat.Process(screech.Tick(),machineRat,SCREECH_RAT_TRIM,SCREECH_RAT_FLOOR)*SCREECH_GAIN;
            if(lastMachine==2)trackingHz=screech.frequency;
            others=true;
        }
        // Skitter (CC87): clock-locked gating of the voices, ahead of the
        // shared effects, so the delay rings on through the gaps. Not run
        // while it is off and faded out.
        if(skitter.mode||skitter.wet>0.f){
            const float gate=skitter.Process(1.f,clock,samples-1);
            y*=gate;othersOut*=gate;
        }
        const uint32_t staleSamples=uint32_t(midiClockPeriodSamples*48.f);
        const uint32_t clockAge=samples-lastClockSample;
        const bool clockFresh=haveMidiClock&&clockAge<staleSamples;
        const float clockPeriod=clockFresh?midiClockPeriodSamples:1000.f;
        AdvanceBar(staleSamples);
        y=fx.Process(y,clockPeriod,BarTicks(),trackingHz,othersOut)*OUTPUT_HEADROOM;
        // The band-pass boosts resonant peaks up to ~4.6x, and the Hoover
        // and Screech add to the acid; keep the DAC below full scale.
        // Untouched (and exact) once those and the ceiling's release end.
        if(fx.BpfRunning()||others||ceiling.gain<1.f)y=ceiling.Process(y);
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

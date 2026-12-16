#pragma once
#include "../vendor/open303/rosic_Open303.h"
#ifdef PI
#undef PI
#endif
#include <math.h>
#include <new>
#include <string.h>

namespace synth {
#if defined(__arm__) || defined(__thumb__)
#define OPEN303_SDRAM_BSS __attribute__((section(".sdram_bss"),used))
#else
#define OPEN303_SDRAM_BSS
#endif
// Small native-C++ adapter: Open303 owns the oscillator, envelopes and
// nonlinear ladder; the existing Seed Engine continues to own MIDI routing,
// per-lane state, and effects.
struct Open303Acid {
    int currentNote=-1;
    float frequency=110.f,target=110.f;
    float cutoff=720.f,resonance=.55f,envMod=.72f,decay=.24f,slideTime=45.f/127.f;
    float accent=.75f,wave=0.f,master=.75f;
    float cutoffState=720.f,resonanceState=.55f,envModState=.72f;
    float waveState=0.f,masterState=.75f;
    uint16_t bend=8192;
    uint8_t controlDivider=0;
    bool gate=false,slideNext=false,active=false;

    // Engine routes one monophonic lane at a time. Keep lane controls local,
    // but share Open303's large FFT/filter state instead of allocating three
    // full voices in SRAM.
    alignas(rosic::Open303) static unsigned char voiceStorage[sizeof(rosic::Open303)]
        OPEN303_SDRAM_BSS;
    static rosic::Open303*& VoicePointer(){static rosic::Open303* voice=nullptr;return voice;}
    static void InitVoice(){
        auto*& ptr=VoicePointer();
        if(ptr)return;
        memset(voiceStorage,0,sizeof(voiceStorage));
        ptr=new(voiceStorage) rosic::Open303();
        auto& voice=*ptr;
        voice.setSampleRate(48000.0);
        // Open303::triggerNote replaces this value per note. A 1 ms default
        // release made short MIDI gates sound like tiny decaying clicks.
        voice.setAmpRelease(55.0);
        voice.setAmpDecay(4000.0);
        voice.setAccentDecay(200.0);
    }
    static rosic::Open303& Voice(){InitVoice();return *VoicePointer();}

    Open303Acid(){
        SetCC(20,62);SetCC(21,76);SetCC(22,92);SetCC(23,48);
        SetCC(24,88);SetCC(25,0);SetCC(26,24);SetCC(27,45);SetCC(28,96);
    }
    void Activate(){active=true;ApplySettings();}
    void Deactivate(){active=false;}
    void Reset(){if(active&&(gate||currentNote>=0))Voice().allNotesOff();currentNote=-1;gate=false;slideNext=false;}
    void Panic(){Reset();}
    void SetCC(uint8_t cc,uint8_t v){
        const float x=v/127.f;
        switch(cc){
        case 20: cutoff=200.f*powf(45.f,x);break; // 200 Hz..9 kHz
        case 21: resonance=.02f+.70f*x;break;
        case 22: envMod=.60f*x;break;
        case 23: decay=.07f*powf(1.5f/.07f,x);break;
        case 24: accent=x;break;
        case 25: wave=x;break;
        case 27: slideTime=x;break; // 8..280 ms
        case 28: master=.15f+.85f*x;break;
        case 29: slideNext=v>=64;break;
        default:break;
        }
    }
    void ApplySettings(){
        auto& voice=Voice();
        voice.setCutoff(cutoff);voice.setResonance(resonance*100.f);
        voice.setEnvMod(envMod*100.f);voice.setWaveform(wave);
        // Keep the nonlinear ladder at its neutral input level. The previous
        // forced +6..22 dB drive was the main source of hard digital grit.
        voice.filter.setDrive(0.0);
        voice.setAccent(accent*100.f);voice.setDecay(decay*1000.f);
        voice.setAccentDecay(decay*1000.f);voice.setAmpDecay(4000.0);
        voice.setVolume(-18.f+18.f*master);
        voice.setSlideTime(8.f*powf(35.f,slideTime));
        voice.setPitchBend((float(int(bend)-8192)/8192.f)*2.f);
    }
    void NoteOn(uint8_t note,uint8_t velocity){
        auto& voice=Voice();
        if(!slideNext&&currentNote>=0)voice.noteOn(currentNote,0,0.0);
        slideNext=false;
        voice.noteOn(note,velocity>=96?100:velocity,0.0);
        currentNote=note;gate=true;
        const float semitones=(float(int(bend)-8192)/8192.f)*2.f;
        target=440.f*powf(2.f,(int(note)-69+semitones)/12.f);
        frequency=target;
    }
    void NoteOff(uint8_t note){
        if(gate)Voice().noteOn(note,0,0.0);
        if(currentNote==note){currentNote=-1;gate=false;}
    }
    void SetPitchBend(uint16_t value){
        bend=value>16383?16383:value;
        const float semitones=(float(int(bend)-8192)/8192.f)*2.f;
        if(currentNote>=0){
            frequency=440.f*powf(2.f,(int(currentNote)-69+semitones)/12.f);
            target=frequency;
        }
    }
    // Instantaneous oscillator frequency (slide and pitch bend included), read
    // back from the oscillator's phase increment at the 2x oversampled rate.
    static float OscillatorHz(){
        return float(Voice().oscillator.getIncrement()*(2.0*48000.0/2048.0));
    }
    float Tick(){
        constexpr float slew=.0026f;
        cutoffState+=slew*(cutoff-cutoffState);
        resonanceState+=slew*(resonance-resonanceState);
        envModState+=slew*(envMod-envModState);
        waveState+=slew*(wave-waveState);
        masterState+=slew*(master-masterState);
        if((controlDivider++&7u)==0){
            auto& voice=Voice();
            voice.setCutoff(cutoffState);
            voice.setResonance(resonanceState*100.f);
            voice.setEnvMod(envModState*100.f);
            voice.setWaveform(waveState);
            voice.filter.setDrive(0.0);
            voice.setAccent(accent*100.f);
            voice.setDecay(decay*1000.f);
            voice.setAccentDecay(decay*1000.f);
            voice.setAmpDecay(4000.0);
            voice.setVolume(-18.f+18.f*masterState);
            voice.setSlideTime(8.f*powf(35.f,slideTime));
            voice.setPitchBend((float(int(bend)-8192)/8192.f)*2.f);
        }
        const double y=Voice().getSample();
        return isfinite(y)?float(y):0.f;
    }
};
alignas(rosic::Open303) unsigned char Open303Acid::voiceStorage[sizeof(rosic::Open303)];
#undef OPEN303_SDRAM_BSS
}

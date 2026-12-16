#pragma once
#include <math.h>

namespace heldfx {
// Pad 13 (CC70): one triangle cycle per bar, on a log-frequency axis from
// LOW_HZ up to HIGH_HZ and back. The sweep starts at the low end on the first
// kick or MIDI quarter edge after the press (at once, free-running at the last
// tempo estimate, while the transport is stopped). Every later quarter edge
// re-anchors the phase, so it follows the MIDI clock rather than the estimate.
struct KickBpfLfo {
    static constexpr float LOW_HZ=120.f, HIGH_HZ=3200.f;
    bool active=false;
    float quarters=0.f; // phase since the start, in quarter notes (0..4)
    float offset=0.f;   // where the start fell inside its beat, in quarters
    float hz=LOW_HZ;    // centre for the current block
    void Reset(){active=false;quarters=offset=0.f;hz=LOW_HZ;}
    static float Frequency(float quarters){
        const float phase=quarters*.25f;
        const float triangle=phase<.5f?2.f*phase:2.f-2.f*phase;
        return LOW_HZ*powf(HIGH_HZ/LOW_HZ,triangle<0.f?0.f:triangle>1.f?1.f:triangle);
    }
    // beatOffset: position of "now" inside the current beat, 0..1 quarters.
    // Returns true while the sweep runs; hz holds this block's centre.
    bool Advance(bool wanted,bool running,bool kick,bool quarterEdge,
                 float beatOffset,float quarterSeconds,unsigned frames,float sampleRate){
        if(!wanted){active=false;return false;}
        if(!active){
            if(running && !kick && !quarterEdge)return false;
            active=true;quarters=0.f;
            offset=(running && !quarterEdge)?beatOffset:0.f;
        }else if(running && quarterEdge){
            quarters=floorf(quarters+offset+.5f)-offset;
            if(quarters<0.f)quarters+=4.f;
        }
        hz=Frequency(quarters);
        quarters+=float(frames)/(fmaxf(quarterSeconds,.05f)*sampleRate);
        if(quarters>=4.f)quarters-=4.f;
        return true;
    }
};
}

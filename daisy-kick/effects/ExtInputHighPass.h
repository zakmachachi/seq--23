#pragma once
// EXT IN high-pass (extin::HPF): 90 Hz, 48 dB per octave, the first thing the
// audio input meets, ahead of the stutter, the PUMP and the compressor.
//
// Off, it is not in the path and none of it runs: Process() returns the
// sample it was given. On, it is an 8th-order Butterworth high-pass: flat
// above its corner, 3 dB down at it, 48 dB down an octave below.
//
// Switching fades between the input and the filtered input over 10 ms. The
// filter starts from rest, where its output is its input, so the fade in
// starts from no difference at all; the fade out ends on the input itself
// and the filter stops there.
//
// Four two-pole stages in the trapezoidal state-variable form. A direct-form
// biquad this far below the sample rate (90 Hz at 48 kHz) loses its low bits
// in single precision; this form does not.
#include <math.h>

struct ExtInputHighPass
{
    static constexpr int STAGES = 4;
    static constexpr unsigned FADE = 480;   // 10 ms at 48 kHz
    struct Stage
    {
        float ic1 = 0.f, ic2 = 0.f;
        float a1 = 0.f, a2 = 0.f, a3 = 0.f, k = 0.f;
        float Process(float x)
        {
            const float v3 = x - ic2;
            const float v1 = a1 * ic1 + a2 * v3;
            const float v2 = ic2 + a2 * ic1 + a3 * v3;
            ic1 = 2.f * v1 - ic1;
            ic2 = 2.f * v2 - ic2;
            return x - k * v1 - v2;
        }
    };
    Stage stage[STAGES];
    unsigned fade = 0;      // 0: out of the path. FADE: the filter alone.
    unsigned long runs = 0; // samples the filter has processed (for the tests)

    void Reset(float sample_rate = 48000.f, float hz = 90.f)
    {
        // 1/Q of the four pole pairs of an 8th-order Butterworth:
        // 2 cos((2i + 1) pi / 16), the most damped pair first.
        static constexpr float K[STAGES] = {1.9615706f, 1.6629392f, 1.1111405f, 0.3901806f};
        const float g = tanf(3.14159265f * hz / sample_rate);
        for(int i = 0; i < STAGES; ++i)
        {
            Stage& s = stage[i];
            s.k = K[i];
            s.a1 = 1.f / (1.f + g * (g + s.k));
            s.a2 = g * s.a1;
            s.a3 = g * s.a2;
            s.ic1 = s.ic2 = 0.f;
        }
        fade = 0;
    }
    float Process(float x, bool on)
    {
        if(fade == 0)
        {
            if(!on) return x;
            for(Stage& s : stage) s.ic1 = s.ic2 = 0.f;
        }
        float y = x;
        for(Stage& s : stage) y = s.Process(y);
        ++runs;
        if(on){ if(fade < FADE) ++fade; }
        else --fade;
        if(fade == FADE) return y;
        const float t = float(fade) * (1.f / float(FADE));
        return x + (y - x) * (t * t * (3.f - 2.f * t));
    }
};

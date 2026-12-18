#pragma once
#include <math.h>
#include <stdint.h>

// EXT IN beat repeat (pad 5, held): a one-quarter-note delay on the audio
// input that is frozen while the pad is down.
//
// The ring always holds the last beat of what this stage put out. Idle, that
// is the input, which passes untouched (the same sample out as in). Held,
// the output is the ring one quarter note back, and that output is what
// goes on being written: the last beat heard goes round until the pad
// lifts. Because the read is exactly one beat behind, the loop is in step
// with the bar wherever in the beat the pad goes down, and pressing again
// soon after a release repeats what was just heard, loop and input alike.
//
// The only joins are the 3 ms fades in and out. The fade in is itself
// recorded, so on every pass the loop runs on into the input that followed
// the press and fades from there back to its start: no click at the loop
// point, and nothing to line up.
//
// The beat is measured here, in samples, between the quarter-note edges of
// the MIDI clock (the mean of up to eight beats). The firmware's own tempo
// figure is built from millisecond timestamps and wanders by about 1 %,
// which is 4 ms a beat: a loop cut to it would drift off the kick. It is
// used only until two edges have been seen.
//
// Work per sample is the same held or not, bar one read: one ring write
// always (bursts of work at an audible rate reach the Seed's output).
struct ExtStutter
{
    static constexpr uint32_t N = 60000;        // ring, samples
    static constexpr uint32_t FADE = 144;       // 3 ms at 48 kHz
    static constexpr uint32_t MIN_BEAT = 5760;  // 0.12 s, the clock's range
    static constexpr uint32_t MAX_BEAT = 57600; // 1.2 s
    static constexpr uint32_t NO_EDGE = 0xFFFFFFFFu;
    static constexpr uint32_t BEATS = 8;

    float*   ring = nullptr;
    uint32_t write = 0, fresh = 0, delay = 0;
    float    mix = 0.0f;
    bool     looping = false;
    uint32_t since_edge = NO_EDGE, interval[BEATS] = {}, sum = 0;
    uint8_t  count = 0, slot = 0;

    void Reset(float* storage)
    {
        ring = storage;
        write = fresh = delay = 0;
        mix = 0.0f;
        looping = false;
        since_edge = NO_EDGE;
        sum = 0;
        count = slot = 0;
    }

    // A quarter-note edge of the MIDI clock arrived (call before the block's
    // samples). A beat that is not a plausible length, or is more than 4 %
    // off the mean, starts the measurement again: a new tempo, or a restart.
    void Edge()
    {
        const bool plausible = since_edge != NO_EDGE && since_edge >= MIN_BEAT &&
                               since_edge <= MAX_BEAT;
        if(plausible && count)
        {
            const float mean = float(sum) / float(count);
            if(fabsf(float(since_edge) - mean) > 0.04f * mean) count = 0;
        }
        if(!plausible || !count){ count = slot = 0; sum = 0; }
        if(plausible)
        {
            if(count == BEATS) sum -= interval[slot]; else ++count;
            interval[slot] = since_edge;
            sum += since_edge;
            slot = uint8_t((slot + 1u) % BEATS);
        }
        since_edge = 0;
    }

    // One quarter note in samples: measured if it can be, else from the
    // firmware's tempo figure.
    uint32_t Beat(float estimate_ms) const
    {
        float samples = count ? float(sum) / float(count) : estimate_ms * 48.0f;
        if(!(samples >= float(MIN_BEAT))) samples = float(MIN_BEAT);
        if(samples > float(MAX_BEAT)) samples = float(MAX_BEAT);
        return uint32_t(samples + 0.5f);
    }

    float Process(float x, bool held, float estimate_ms)
    {
        float out = x;
        if(looping)
        {
            const float loop = ring[write >= delay ? write - delay : write + N - delay];
            mix += held ? 1.0f / float(FADE) : -1.0f / float(FADE);
            if(mix >= 1.0f){ mix = 1.0f; out = loop; }
            else if(mix <= 0.0f){ mix = 0.0f; looping = false; }
            else out = x + (loop - x) * (mix * mix * (3.0f - 2.0f * mix));
        }
        else if(held)
        {
            // Starts once a whole beat is in the ring (always, bar the first
            // second after power-on).
            const uint32_t beat = Beat(estimate_ms);
            if(fresh >= beat){ delay = beat; looping = true; }
        }
        ring[write] = out;
        if(++write == N) write = 0;
        if(fresh < N) ++fresh;
        if(since_edge < NO_EDGE - 1u) ++since_edge;
        return out;
    }
};

#pragma once
#include <stdint.h>

// Hands each audio block to the output converter at a fixed moment, however
// long the block took to compute.
//
// The converter's DMA reads the output buffer on its own clock. libDaisy
// calls the audio callback when one half of the buffer is free, and copies
// the callback's samples into that half only after the callback returns. So
// the moment the samples land moves with the callback's length, and the DMA
// starts taking that half's words at a fixed moment of its own (measured on
// the bench at three quarters of the block's time slot; it follows from the
// order the two halves of the audio interface are started in, and need not
// be the same in every build). A block that finishes after the DMA has taken
// a word of its half is played with that word left over from two blocks
// before, 4 samples old: one channel's first sample of every block, when a
// distortion made every block longer. Half the samples 4 late is a notch at
// 6 kHz and images above it. The kick, all bass, hardly changes; whatever
// comes in at the audio input goes dull.
//
// Here every block is handed over one call late, at the very start of the
// next call (Begin), before any of that call's work. What libDaisy copies
// in afterwards is the same block again (Swap gives it the held samples), so
// its late copy changes nothing. One block (2 samples, 42 us) of latency.
//
// End() covers a converter that takes a half's first word at the same
// instant the callback for it starts: that word is put in place at the end
// of the call before, where it is not being read in any arrangement.
struct OutputHandover
{
    static constexpr unsigned MAX = 8;   // samples per block
    float held[MAX] = {};                // the block computed in the last call

    // tx: the converter's buffer, 4 * size words, left and right alternating.
    // half: the first word of the half this call owns (0 or 2 * size).
    template <typename Convert>
    void Begin(int32_t* tx, unsigned half, unsigned size, Convert convert) const
    {
        for(unsigned i = 0; i < size; ++i)
            tx[half + 2u * i] = tx[half + 2u * i + 1u] = convert(held[i]);
    }
    // The sample just computed goes in; the one to give libDaisy comes out.
    float Swap(unsigned i, float fresh)
    {
        const float give = held[i];
        held[i] = fresh;
        return give;
    }
    template <typename Convert>
    void End(int32_t* tx, unsigned half, unsigned size, Convert convert) const
    {
        tx[(half + 2u * size) % (4u * size)] = convert(held[0]);
    }
};

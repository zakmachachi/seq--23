// The output handover (daisy-kick/output_handover.h) against a model of the
// converter's DMA.
//
// The model: blocks of 2 samples, a buffer of two halves of 4 words (L R L
// R). The callback for a half starts when the block's time slot starts (or
// when the callback before it ends, if that ran over). The DMA takes word k
// of that half at D + k/4 slots after the slot's start, D being how far into
// the slot it starts on the half: 0, 1/4, 1/2 or 3/4. libDaisy copies what
// the callback returned into the half when the callback ends.
//   1. As the firmware was (the callback returns the block it just made):
//      a block is played whole only if it ends before D. At D = 1/4 a block
//      that takes 23 % of its slot is whole and one that takes 34 % (a
//      distortion on) has its first left sample 4 samples old, every block.
//   2. With the handover: every word played is the block made one call
//      earlier, for every D and every length of block up to the whole slot.
//   3. One block that runs over its slot (110 %, a kick's first block):
//      nothing wrong is played, bar one word when D = 0.
#include <cstdio>
#include <cmath>
#include <vector>
#include <algorithm>
#include "../../daisy-kick/output_handover.h"

struct Event { double t; int order; int kind; int n; int k; };   // kind 0 fetch, 1 begin, 2 end
// Returns how many played words are not from block (n - delay), over blocks 8..N-2.
static int Play(bool handover, double D, double duration, int over_block, int& delay_out)
{
    const int N = 64; int32_t tx[8] = {0};
    std::vector<double> start(N), end(N);
    double free_at = 0;
    for(int n = 0; n < N; ++n){ start[n] = std::max(double(n), free_at); end[n] = start[n] + (n == over_block ? 1.10 : duration); free_at = end[n]; }
    std::vector<Event> ev;
    for(int n = 0; n < N; ++n)
    {
        for(int k = 0; k < 4; ++k) ev.push_back({n + D + 0.25 * k, 0, 0, n, k});
        ev.push_back({start[n] + 0.01, 1, 1, n, 0});
        ev.push_back({end[n], 1, 2, n, 0});
    }
    std::stable_sort(ev.begin(), ev.end(), [](const Event& a, const Event& b){ return a.t < b.t || (a.t == b.t && a.order < b.order); });
    OutputHandover h; float give[2] = {0, 0};
    auto id = [](float x){ return int32_t(x); };
    // A block's two samples are numbered so that word = 2 * sample (+1 for R).
    std::vector<int> played(N * 4, -1);
    for(const Event& e : ev)
    {
        const unsigned half = (e.n % 2) * 4;
        if(e.kind == 0) played[e.n * 4 + e.k] = tx[half + e.k];
        else if(e.kind == 1){ if(handover) h.Begin(tx, half, 2, id); }
        else
        {
            for(int i = 0; i < 2; ++i)
            {
                const float fresh = float(e.n * 2 + i);         // sample number
                give[i] = handover ? h.Swap(i, fresh) : fresh;
            }
            if(handover) h.End(tx, half, 2, id);
            for(int i = 0; i < 2; ++i) tx[half + 2 * i] = tx[half + 2 * i + 1] = int32_t(give[i]);   // libDaisy's copy
        }
    }
    // played values are sample numbers; word k of slot n should be sample (n - delay) * 2 + k / 2
    int best = 1 << 30, best_delay = 0;
    for(int delay = 0; delay <= 3; ++delay)
    {
        int wrong = 0;
        for(int n = 8; n < N - 2; ++n) for(int k = 0; k < 4; ++k) wrong += played[n * 4 + k] != (n - delay) * 2 + k / 2;
        if(wrong < best){ best = wrong; best_delay = delay; }
    }
    delay_out = best_delay;
    return best;
}
int main()
{
    int fail = 0, delay = 0;
    // 1. as it was
    {
        const int fine = Play(false, 0.25, 0.23, -1, delay), dull = Play(false, 0.25, 0.34, -1, delay);
        const int late75 = Play(false, 0.75, 0.34, -1, delay);
        const bool ok = fine == 0 && dull == 54 && late75 == 0;
        printf("%s  as it was, DMA starting on the half a quarter into the slot: a block taking 23 %% of the slot plays whole (%d wrong words in 54 blocks), one taking 34 %% plays with %d wrong words in 54 blocks (one a block, 4 samples old); at three quarters, %d\n",
               ok ? "PASS" : "FAIL", fine, dull, late75);
        fail |= !ok;
    }
    // 2. with the handover
    {
        int worst = 0, cases = 0; bool one_delay = true;
        for(double D : {0.0, 0.25, 0.5, 0.75}) for(double T : {0.05, 0.23, 0.34, 0.6, 0.9, 0.98})
        { const int w = Play(true, D, T, -1, delay); worst = std::max(worst, w); one_delay &= delay == 1; ++cases; }
        const bool ok = worst == 0 && one_delay;
        printf("%s  with the handover: %d wrong words at worst over %d cases (DMA start 0, 1/4, 1/2, 3/4 of the slot; blocks taking 5 %% to 98 %% of it); every block is played one call late: %s\n",
               ok ? "PASS" : "FAIL", worst, cases, one_delay ? "yes" : "no");
        fail |= !ok;
    }
    // 3. one block runs over
    {
        int w[4]; int i = 0; bool ok = true;
        for(double D : {0.0, 0.25, 0.5, 0.75}){ w[i] = Play(true, D, 0.34, 20, delay); ok &= w[i] <= (D == 0.0 ? 1 : 0); ++i; }
        const int before = Play(false, 0.25, 0.23, 20, delay);
        printf("%s  one block at 110 %% of its slot, with the handover: wrong words %d, %d, %d, %d for a DMA start of 0, 1/4, 1/2, 3/4 (as it was, at 1/4: %d)\n",
               ok ? "PASS" : "FAIL", w[0], w[1], w[2], w[3], before);
        fail |= !ok;
    }
    return fail;
}

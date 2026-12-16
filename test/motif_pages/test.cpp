// Host tests for include/MotifPages.h: page geometry, the motif zone and its
// alteration rates, mutate scope, page growth, the 1-2-3-4-1 page cycle and
// playback order. Pure C++; no Arduino.
#include "MotifPages.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <random>

using namespace motifpages;

static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { ++failures; \
  std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)

static constexpr uint16_t CELLS = PAGE_LIMIT * STEPS_PER_PAGE;

struct Rng {
  std::mt19937 gen;
  uint32_t calls = 0;
  explicit Rng(uint32_t seed) : gen(seed) {}
  uint32_t operator()(uint32_t n){ ++calls; return n ? (uint32_t)(gen() % n) : 0u; }
};

// A channel as the generators see it: a note and a slide per step.
struct Channel {
  uint8_t note[CELLS];
  bool slide[CELLS];
  bool step[CELLS];
};

static void fillRandom(Channel& c, Rng& r){
  for (uint16_t i = 0; i < CELLS; ++i){
    c.note[i] = (uint8_t)(36 + r(24));
    c.slide[i] = r(4) == 0;
    c.step[i] = r(2) == 0;
  }
}

static void testGeometry(){
  const uint16_t expectStart[5] = {0, 12, 24, 36, 48};
  for (uint8_t n = 1; n <= 4; ++n){
    CHECK(enabledSteps(n) == n * 16u);
    CHECK(zoneLength(n) == n * 4u);
    CHECK(zoneStart(n) == expectStart[n]);
    // The zone is exactly the last numPages x 4 steps of the last page.
    for (uint16_t i = 0; i < CELLS; ++i){
      const bool expect = i >= (uint16_t)(n * 16 - n * 4) && i < (uint16_t)(n * 16);
      CHECK(inZone(n, i) == expect);
      if (expect) CHECK(i / 16 == n - 1);
      CHECK(alterPercent(n, i) == (expect ? ALTER_PERCENT_IN_ZONE : ALTER_PERCENT_OUTSIDE_ZONE));
    }
  }
  CHECK(zoneStart(4) == 48 && enabledSteps(4) == 64); // 4 pages: all of page 4
  std::printf("geometry: zones 1p[12,16) 2p[24,32) 3p[36,48) 4p[48,64)\n");
}

static void testPageCycle(){
  uint8_t n = 1;
  const uint8_t expect[9] = {2, 3, 4, 1, 2, 3, 4, 1, 2};
  for (uint8_t i = 0; i < 9; ++i){ n = nextPageCount(n); CHECK(n == expect[i]); }
  CHECK(nextPageCount(0) == 2);   // corrupt count treated as 1
  CHECK(nextPageCount(9) == 1);   // corrupt count treated as 4
  // Edit page stepping and clamping on shrink.
  CHECK(nextEditPage(0, 1) == 0);
  CHECK(nextEditPage(0, 3) == 1 && nextEditPage(2, 3) == 0);
  CHECK(clampEditPage(3, 2) == 1 && clampEditPage(1, 2) == 1 && clampEditPage(3, 1) == 0);
  std::printf("page cycle: 1->2->3->4->1 ok\n");
}

static void testPlaybackOrder(){
  for (uint8_t n = 1; n <= 4; ++n){
    uint8_t bar = 0;
    char line[64]; int len = 0;
    for (uint8_t i = 0; i < 24; ++i){
      const uint8_t pg = playPage(bar, n);
      CHECK(pg == i % n);
      len += std::snprintf(line + len, sizeof line - len, "%u", (unsigned)(pg + 1));
      bar = nextBar(bar);
    }
    std::printf("playback %u page(s), 24 bars: %s\n", (unsigned)n, line);
  }
  // The old counter wrapped at MAX_PAGES (4): 3 pages played 1,2,3,1,1,2,3,1.
  uint8_t old = 0; bool oldWrong = false;
  for (uint8_t i = 0; i < 24; ++i){ if (old % 3 != i % 3) oldWrong = true; old = (uint8_t)((old + 1) % 4); }
  CHECK(oldWrong);
  // All channels share the bar counter yet stay in order together.
  uint8_t bar = 0;
  for (uint16_t i = 0; i < 240; ++i){
    for (uint8_t n = 1; n <= 4; ++n) CHECK(playPage(bar, n) == i % n);
    bar = nextBar(bar);
  }
}

static void testGrowth(){
  Rng r(7);
  for (uint8_t from = 1; from <= 4; ++from)
    for (uint8_t to = 1; to <= 4; ++to){
      Channel c; fillRandom(c, r);
      Channel before = c;
      growPages(from, to, [&](uint8_t src, uint8_t dst){
        copyPage(c.note, src, dst); copyPage(c.slide, src, dst); copyPage(c.step, src, dst);
      });
      for (uint16_t i = 0; i < CELLS; ++i){
        const uint8_t pg = (uint8_t)(i / 16);
        if (pg >= from && pg < to){
          CHECK(c.note[i] == before.note[i % 16]);
          CHECK(c.slide[i] == before.slide[i % 16]);
          CHECK(c.step[i] == before.step[i % 16]);
        } else {
          CHECK(c.note[i] == before.note[i]);
          CHECK(c.slide[i] == before.slide[i]);
          CHECK(c.step[i] == before.step[i]);
        }
      }
    }
  std::printf("growth: new pages are exact copies of page 1, others untouched\n");
}

static void testOnePageUntouched(){
  Rng r(11);
  Channel c; fillRandom(c, r);
  Channel before = c;
  const uint32_t callsBefore = r.calls;
  int copies = 0, alters = 0;
  derivePages(1, r, [&](uint16_t, uint16_t){ ++copies; },
                    [&](uint16_t, Alteration){ ++alters; });
  CHECK(copies == 0 && alters == 0 && r.calls == callsBefore);
  CHECK(std::memcmp(&c, &before, sizeof c) == 0);
  std::printf("one page: motif engine makes no calls and draws no random numbers\n");
}

static void testRates(){
  const uint32_t SEEDS = 4000;
  for (uint8_t n = 2; n <= 4; ++n){
    uint64_t inN = 0, inChanged = 0, outN = 0, outChanged = 0, alterations = 0, noteAlts = 0;
    bool pageOneSafe = true, disabledSafe = true, rangeSafe = true;
    for (uint32_t seed = 1; seed <= SEEDS; ++seed){
      Rng r(seed * 2654435761u + n);
      Channel c; fillRandom(c, r);
      Channel before = c;
      derivePages(n, r,
        [&](uint16_t dst, uint16_t src){
          if (dst < 16 || dst >= enabledSteps(n) || src >= 16) rangeSafe = false;
          c.note[dst] = c.note[src]; c.slide[dst] = c.slide[src];
        },
        [&](uint16_t idx, Alteration kind){
          if (idx < 16 || idx >= enabledSteps(n)) rangeSafe = false;
          ++alterations;
          if (kind == ALTER_NOTE){ ++noteAlts; c.note[idx] = (uint8_t)(c.note[idx] + 1 + r(11)); }
          else c.slide[idx] = !c.slide[idx];
        });
      for (uint16_t i = 0; i < 16; ++i)
        if (c.note[i] != before.note[i] || c.slide[i] != before.slide[i] || c.step[i] != before.step[i])
          pageOneSafe = false;
      for (uint16_t i = enabledSteps(n); i < CELLS; ++i)
        if (c.note[i] != before.note[i] || c.slide[i] != before.slide[i] || c.step[i] != before.step[i])
          disabledSafe = false;
      for (uint16_t i = 16; i < enabledSteps(n); ++i){
        const bool changed = c.note[i] != c.note[i % 16] || c.slide[i] != c.slide[i % 16];
        if (inZone(n, i)){ ++inN; inChanged += changed; }
        else { ++outN; outChanged += changed; }
      }
    }
    CHECK(pageOneSafe); CHECK(disabledSafe); CHECK(rangeSafe);
    const double pIn = ALTER_PERCENT_IN_ZONE / 100.0, pOut = ALTER_PERCENT_OUTSIDE_ZONE / 100.0;
    const double rIn = (double)inChanged / inN, rOut = outN ? (double)outChanged / outN : 0.0;
    const double tolIn = 5.0 * std::sqrt(pIn * (1 - pIn) / inN);
    CHECK(std::fabs(rIn - pIn) <= tolIn);
    if (outN){
      const double tolOut = 5.0 * std::sqrt(pOut * (1 - pOut) / outN);
      CHECK(std::fabs(rOut - pOut) <= tolOut);
    }
    const double pNote = ALTER_NOTE_SHARE_PERCENT / 100.0;
    const double rNote = (double)noteAlts / alterations;
    CHECK(std::fabs(rNote - pNote) <= 5.0 * std::sqrt(pNote * (1 - pNote) / alterations));
    std::printf("rates %u pages: zone %.4f (target %.2f, n=%llu)  outside %.4f (target %.2f, n=%llu)  note share %.4f\n",
                (unsigned)n, rIn, pIn, (unsigned long long)inN, rOut, pOut,
                (unsigned long long)outN, rNote);
  }
  // 4 pages: pages 2 and 3 are outside the zone, page 4 is all zone.
}

// The pre-change single-page mutate, kept verbatim to prove one page behaves
// exactly as before (same picks from the same random stream).
template <class Rng, class Active, class Apply>
static void legacyMutate(Rng& rng, Active isActive, Apply apply){
  uint8_t actives[16]; uint8_t nA = 0;
  for (uint8_t s = 0; s < 16; ++s) if (isActive(s)) actives[nA++] = s;
  if (nA == 0) return;
  uint8_t count = 1 + nA / 4; if (count > nA) count = nA;
  for (uint8_t m = 0; m < count; ++m){
    uint8_t pickIdx = (uint8_t)rng(nA);
    uint8_t pickStep = actives[pickIdx];
    actives[pickIdx] = actives[--nA];
    apply(pickStep);
  }
}

static void testMutate(){
  // One page: identical to the old edit-page mutate.
  for (uint32_t seed = 1; seed <= 500; ++seed){
    Rng a(seed), b(seed), pat(seed ^ 0x5a5a5a5au);
    bool active[16]; for (auto& x : active) x = pat(3) != 0;
    uint8_t picksA[16], picksB[16]; uint8_t nAa = 0, nBb = 0;
    mutateEnabled(1, a, [&](uint16_t i){ return active[i]; }, [&](uint16_t i){ picksA[nAa++] = (uint8_t)i; });
    legacyMutate(b, [&](uint8_t i){ return active[i]; }, [&](uint8_t i){ picksB[nBb++] = i; });
    CHECK(nAa == nBb && std::memcmp(picksA, picksB, nAa) == 0);
  }
  // Any enabled page, uniform; disabled pages byte-identical; no repeats.
  for (uint8_t n = 1; n <= 4; ++n){
    uint64_t perPage[4] = {}, total = 0;
    bool disabledSafe = true, noRepeat = true, countOk = true;
    for (uint32_t seed = 1; seed <= 3000; ++seed){
      Rng r(seed * 97u + n);
      Channel c; fillRandom(c, r);
      for (auto& s : c.step) s = true; // every step sounds
      Channel before = c;
      bool hit[CELLS] = {};
      const uint8_t count = mutateEnabled(n, r, [&](uint16_t i){ return c.step[i]; },
        [&](uint16_t i){
          if (hit[i]) noRepeat = false;
          hit[i] = true;
          c.note[i] = (uint8_t)(c.note[i] + 1);
          ++perPage[i / 16]; ++total;
        });
      if (count != mutationCount((uint8_t)(n * 16))) countOk = false;
      for (uint16_t i = enabledSteps(n); i < CELLS; ++i)
        if (c.note[i] != before.note[i] || c.slide[i] != before.slide[i] || c.step[i] != before.step[i])
          disabledSafe = false;
    }
    CHECK(disabledSafe); CHECK(noRepeat); CHECK(countOk);
    for (uint8_t pg = 0; pg < 4; ++pg){
      if (pg >= n){ CHECK(perPage[pg] == 0); continue; }
      const double p = 1.0 / n, share = (double)perPage[pg] / total;
      CHECK(std::fabs(share - p) <= 5.0 * std::sqrt(p * (1 - p) / total) + 0.01);
    }
    std::printf("mutate %u page(s): %u per press, page shares %.3f %.3f %.3f %.3f\n",
                (unsigned)n, (unsigned)mutationCount((uint8_t)(n * 16)),
                (double)perPage[0] / total, (double)perPage[1] / total,
                (double)perPage[2] / total, (double)perPage[3] / total);
  }
  CHECK(mutationCount(0) == 0 && mutationCount(1) == 1 && mutationCount(16) == 5 && mutationCount(64) == 17);
}

int main(){
  testGeometry();
  testPageCycle();
  testPlaybackOrder();
  testGrowth();
  testOnePageUntouched();
  testRates();
  testMutate();
  if (failures){ std::printf("motif_pages: %d FAILURE(S)\n", failures); return 1; }
  std::printf("motif_pages: all tests passed\n");
  return 0;
}

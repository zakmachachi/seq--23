#ifndef MOTIF_PAGES_H
#define MOTIF_PAGES_H

// Pages and the page motif, kept free of Arduino so the rules can be tested
// on the host (test/motif_pages). The sequencer passes its own RNG and
// callbacks; nothing here knows what a "note" is.
//
// A channel has 1..4 pages of 16 steps. Page 1 is the reference: generators
// write it exactly as they always have, then pages 2..N are derived from it.
// Every derived step starts as a copy of the same step on page 1 and is then
// altered with a small chance, or a large one inside the variation zone: the
// last quarter of the enabled length, i.e. the last numPages x 4 steps of the
// last enabled page (2 pages: last 8 steps of page 2, 3: last 12 of page 3,
// 4: all of page 4). A single page has no zone and is generated freely.
// Disabled pages are never read or written.

#include <stdint.h>

namespace motifpages {

// --- Tuning -----------------------------------------------------------------
// Chance (percent) a derived step differs from page 1 outside the zone.
static constexpr uint8_t ALTER_PERCENT_OUTSIDE_ZONE = 6;
// Chance (percent) a derived step differs from page 1 inside the zone.
static constexpr uint8_t ALTER_PERCENT_IN_ZONE = 60;
// Share (percent) of alterations that pick a different in-scale note; the
// rest change a detail the generator also randomises (slide, for example).
static constexpr uint8_t ALTER_NOTE_SHARE_PERCENT = 75;

// --- Geometry ---------------------------------------------------------------
static constexpr uint8_t STEPS_PER_PAGE = 16;
static constexpr uint8_t PAGE_LIMIT = 4;
static constexpr uint8_t BEAT_STEPS = 4;
// Shared bar counter wraps at lcm(1,2,3,4) so bar % numPages is right for
// every page count at once.
static constexpr uint8_t PAGE_CYCLE_BARS = 12;

inline uint8_t clampPages(uint8_t n){
  return n < 1 ? 1 : (n > PAGE_LIMIT ? PAGE_LIMIT : n);
}
// Function + Page: 1 -> 2 -> 3 -> 4 -> 1.
inline uint8_t nextPageCount(uint8_t n){
  n = clampPages(n);
  return n >= PAGE_LIMIT ? 1 : (uint8_t)(n + 1);
}
// Plain Page tap: step the edit page through the enabled pages.
inline uint8_t nextEditPage(uint8_t editPage, uint8_t numPages){
  numPages = clampPages(numPages);
  return (uint8_t)((editPage + 1u) % numPages);
}
inline uint8_t clampEditPage(uint8_t editPage, uint8_t numPages){
  numPages = clampPages(numPages);
  return editPage < numPages ? editPage : (uint8_t)(numPages - 1);
}
inline uint16_t enabledSteps(uint8_t numPages){
  return (uint16_t)clampPages(numPages) * STEPS_PER_PAGE;
}
inline uint16_t zoneLength(uint8_t numPages){
  return (uint16_t)clampPages(numPages) * BEAT_STEPS;
}
inline uint16_t zoneStart(uint8_t numPages){
  return (uint16_t)(enabledSteps(numPages) - zoneLength(numPages));
}
inline bool inZone(uint8_t numPages, uint16_t idx){
  return idx >= zoneStart(numPages) && idx < enabledSteps(numPages);
}
inline uint8_t alterPercent(uint8_t numPages, uint16_t idx){
  return inZone(numPages, idx) ? ALTER_PERCENT_IN_ZONE : ALTER_PERCENT_OUTSIDE_ZONE;
}

// Playback: one shared bar counter, each channel plays its own pages in order.
inline uint8_t nextBar(uint8_t bar){
  return (uint8_t)((bar + 1u) % PAGE_CYCLE_BARS);
}
inline uint8_t playPage(uint8_t bar, uint8_t numPages){
  return (uint8_t)(bar % clampPages(numPages));
}

// Copy one page of a per-step array (cells is the channel's 64-cell row).
template <class T>
inline void copyPage(T* cells, uint8_t srcPage, uint8_t dstPage){
  if (srcPage >= PAGE_LIMIT || dstPage >= PAGE_LIMIT || srcPage == dstPage) return;
  const uint16_t sb = (uint16_t)srcPage * STEPS_PER_PAGE;
  const uint16_t db = (uint16_t)dstPage * STEPS_PER_PAGE;
  for (uint8_t s = 0; s < STEPS_PER_PAGE; ++s) cells[db + s] = cells[sb + s];
}

// Growing from oldPages to newPages seeds each new page from page 1, so the
// pattern sounds the same until something is generated or mutated.
// copyPageFn(srcPage, dstPage) copies every per-step array.
template <class CopyPageFn>
inline void growPages(uint8_t oldPages, uint8_t newPages, CopyPageFn&& copyPageFn){
  oldPages = clampPages(oldPages);
  newPages = clampPages(newPages);
  for (uint8_t pg = oldPages; pg < newPages; ++pg) copyPageFn((uint8_t)0, pg);
}

enum Alteration : uint8_t { ALTER_NONE = 0, ALTER_NOTE, ALTER_DETAIL };

// rng(n) returns a uniform value in [0, n).
template <class Rng>
inline Alteration planStep(uint8_t numPages, uint16_t idx, Rng& rng){
  if ((uint32_t)rng(100u) >= alterPercent(numPages, idx)) return ALTER_NONE;
  return (uint32_t)rng(100u) < ALTER_NOTE_SHARE_PERCENT ? ALTER_NOTE : ALTER_DETAIL;
}

// Derive pages 2..numPages from page 1, which must already hold the freshly
// generated reference. copy(dstIdx, srcIdx) copies the generator's per-step
// content; alter(idx, kind) then changes it. Only indices 16..enabled-1 are
// ever passed. One page: nothing is called and no random number is used.
template <class Rng, class CopyFn, class AlterFn>
inline void derivePages(uint8_t numPages, Rng& rng, CopyFn&& copy, AlterFn&& alter){
  numPages = clampPages(numPages);
  const uint16_t end = enabledSteps(numPages);
  for (uint16_t idx = STEPS_PER_PAGE; idx < end; ++idx){
    copy(idx, (uint16_t)(idx % STEPS_PER_PAGE));
    const Alteration a = planStep(numPages, idx, rng);
    if (a != ALTER_NONE) alter(idx, a);
  }
}

// Mutate: uniform over every enabled step, no zone weighting.
inline uint8_t mutationCount(uint8_t activeSteps){
  if (activeSteps == 0) return 0;
  uint8_t count = (uint8_t)(1u + activeSteps / 4u);
  return count > activeSteps ? activeSteps : count;
}

// isActive(idx) says whether a step sounds and may be mutated; apply(idx)
// mutates it. Each step is picked at most once per call. Returns the count.
template <class Rng, class ActiveFn, class ApplyFn>
inline uint8_t mutateEnabled(uint8_t numPages, Rng& rng, ActiveFn&& isActive, ApplyFn&& apply){
  uint8_t actives[PAGE_LIMIT * STEPS_PER_PAGE];
  uint8_t nA = 0;
  const uint16_t end = enabledSteps(numPages);
  for (uint16_t idx = 0; idx < end; ++idx)
    if (isActive(idx)) actives[nA++] = (uint8_t)idx;
  const uint8_t count = mutationCount(nA);
  for (uint8_t m = 0; m < count; ++m){
    const uint8_t pick = (uint8_t)rng((uint32_t)nA);
    const uint8_t idx = actives[pick];
    actives[pick] = actives[--nA];
    apply((uint16_t)idx);
  }
  return count;
}

} // namespace motifpages

#endif

#pragma once
#include <stdint.h>

// Per-instrument microtiming (KICK TIME / ACID TIME), kept free of Arduino
// headers so the host test in test/microtiming can drive it directly.
//
// The sequencer's master clock is the 24 PPQN tick stream (internal timer or
// external MIDI clock). A Lane replays that tick stream, tick by tick and in
// order, shifted by a signed offset:
//   offset > 0 (late):  tick n is replayed at (observed time of tick n) + offset.
//   offset < 0 (early): tick n is replayed at (predicted time of tick n) + offset,
//                       the prediction coming from the newest observed tick and
//                       the tracked tick period.
// Everything an instrument does on a tick (note-offs, ratchets, roll hits) and
// on a step boundary (the step's trigger) runs when its lane replays that tick,
// so every message of a hit moves together and nothing is emitted twice: each
// master tick is replayed exactly once, and each step serial is claimed once.
// The lane never runs more than MAX_LEAD ticks ahead of, or MAX_LAG ticks
// behind, the master clock; that bound is the clamp for step lengths shorter
// than the requested offset (at most 5/6 of a sixteenth either way).
namespace microtiming {

constexpr int32_t MAX_OFFSET_US = 20000;   // +/-20 ms
constexpr uint8_t UI_CENTRE = 64;          // stored 0..127, 64 = 0 ms
constexpr uint8_t TICKS_PER_STEP = 6;      // one sixteenth at 24 PPQN
constexpr uint32_t MAX_LEAD = 5, MAX_LAG = 5;
constexpr uint8_t RING = 16;               // observed ticks kept for late lanes
constexpr uint8_t MAX_BURST = 12;          // lane ticks replayed per poll at most

// 0 -> -20.0 ms, 64 -> 0, 127 -> +20.0 ms.
inline int32_t OffsetUs(uint8_t ui){
  if(ui>127)ui=127;
  const int32_t d=int32_t(ui)-UI_CENTRE;
  return d>=0 ? d*MAX_OFFSET_US/63 : d*MAX_OFFSET_US/64;
}
// Rounded to tenths of a millisecond, for "+12.5ms" style display.
inline int32_t OffsetTenths(uint8_t ui){
  const int32_t us=OffsetUs(ui);
  return us>=0 ? (us+50)/100 : -((-us+50)/100);
}
// Up to v25 the kick value 0..127 meant 0..20 ms of ADVANCE (early).
inline uint8_t UiFromLegacyAdvance(uint8_t v){
  if(v>127)v=127;
  return uint8_t(UI_CENTRE-(uint32_t(v)*128u+127u)/254u);
}
// Writes e.g. "-20.0ms", "+0.3ms", "0.0ms" (buffer >= 8 bytes).
inline void Format(uint8_t ui,char* out){
  int32_t t=OffsetTenths(ui);
  char* p=out;
  if(t>0)*p++='+';
  if(t<0){*p++='-';t=-t;}
  if(t>=100)*p++=char('0'+t/100);
  *p++=char('0'+(t/10)%10);
  *p++='.';*p++=char('0'+t%10);
  *p++='m';*p++='s';*p=0;
}

// Pad 10 roll: from a beat, one bar of 1/4, 1/8, 1/16, 1/32 (1+2+4+8 = 15
// hits), repeating while held. Phase counts ticks from the start beat.
constexpr uint8_t ROLL_TICKS = 96;
inline bool RollHit(uint8_t phase){
  phase%=ROLL_TICKS;
  if(phase<24)return phase==0;
  if(phase<48)return (phase-24)%12==0;
  if(phase<72)return (phase-48)%6==0;
  return (phase-72)%3==0;
}
struct Roll {
  uint8_t state=0, phase=0; // 0 idle, 1 waiting for the next beat, 2 rolling
  void Reset(){state=phase=0;}
  bool Busy() const {return state!=0;}
  // Once per lane tick, before the step boundary is handled.
  void Hold(bool held){if(!held)state=phase=0;else if(!state)state=1;}
  // At a lane step boundary; quarter = the step starts a beat.
  void Boundary(bool quarter){if(state==1&&quarter){state=2;phase=0;}}
  // After Boundary(): does a roll hit fall on this tick?
  bool Advance(){
    if(state!=2)return false;
    const bool hit=RollHit(phase);
    phase=uint8_t((phase+1)%ROLL_TICKS);
    return hit;
  }
};

// Master tick timing model. Index = the sequencer's absolute tick counter.
struct Clock {
  uint32_t stamp[RING]={};
  uint32_t stepSerialAt[RING]={};
  bool stepAt[RING]={};
  uint32_t tick=0;          // newest observed master tick
  uint32_t boundaryTick=0;  // newest master step start
  uint32_t serial=0;        // step serial of boundaryTick
  uint32_t anchorUs=0;      // (smoothed) time of `tick`
  int32_t periodQ8=0;       // tick period, microseconds * 256
  bool running=false;

  int32_t PeriodUs() const {return periodQ8>>8;}
  // Transport start or continue. startsStep: tick `index` begins a step that
  // the lanes still have to play (start), or one already played (continue).
  void Start(uint32_t now,uint32_t index,uint32_t nominalPeriodUs,uint32_t stepSerial){
    for(uint8_t i=0;i<RING;++i){stepAt[i]=false;stamp[i]=now;stepSerialAt[i]=0;}
    tick=boundaryTick=index;serial=stepSerial;
    stamp[index%RING]=now;stepAt[index%RING]=true;stepSerialAt[index%RING]=stepSerial;
    anchorUs=now;
    if(nominalPeriodUs<1000u)nominalPeriodUs=1000u;
    if(nominalPeriodUs>2000000u)nominalPeriodUs=2000000u;
    periodQ8=int32_t(nominalPeriodUs<<8);
    running=true;
  }
  void Stop(){running=false;}
  // One observed master tick. Internal clock stamps are exact timer-ISR
  // times, so the last interval is the period. External stamps carry RX
  // polling and source jitter: an alpha-beta tracker (alpha 1/4, beta 1/16)
  // smooths both the anchor and the period.
  void Tick(uint32_t index,uint32_t now,bool stepStart,bool external){
    if(!running)return;
    const uint32_t previous=stamp[tick%RING];
    const bool consecutive=index==tick+1u;
    tick=index;
    const uint8_t slot=uint8_t(index%RING);
    stamp[slot]=now;stepAt[slot]=stepStart;
    if(stepStart){boundaryTick=index;++serial;}
    stepSerialAt[slot]=serial;
    const int32_t raw=int32_t(now-previous);
    const int32_t period=PeriodUs();
    const bool plausible=consecutive && raw>0 && raw*4>period && raw<period*4;
    if(!external || !plausible){
      if(plausible)periodQ8=raw<<8;
      anchorUs=now;return;
    }
    const uint32_t predicted=anchorUs+uint32_t(period);
    const int32_t err=int32_t(now-predicted);
    if(err>period/2 || err< -period/2){anchorUs=now;periodQ8=raw<<8;return;}
    anchorUs=predicted+uint32_t(err/4);
    periodQ8+=err*16;
    if(periodQ8<(1000<<8))periodQ8=1000<<8;
  }
  // Observed time of a past tick, predicted time of a future one.
  uint32_t Time(uint32_t index) const {
    const int32_t ahead=int32_t(index-tick);
    if(ahead<=0){
      if(uint32_t(-ahead)<RING)return stamp[index%RING];
      return stamp[tick%RING]+uint32_t(int32_t((int64_t(ahead)*periodQ8)>>8));
    }
    return anchorUs+uint32_t((int64_t(ahead)*periodQ8)>>8);
  }
  // Does tick `index` start a step, and which step serial is it?
  bool Boundary(uint32_t index,uint32_t& stepSerial) const {
    const int32_t ahead=int32_t(index-tick);
    if(ahead<=0){
      if(uint32_t(-ahead)>=RING || !stepAt[index%RING])return false;
      stepSerial=stepSerialAt[index%RING];return true;
    }
    const uint32_t since=index-boundaryTick;
    if(since%TICKS_PER_STEP)return false;
    stepSerial=serial+since/TICKS_PER_STEP;return true;
  }
};

// One instrument group's shifted replay of the master ticks.
struct Lane {
  bool active=false, stepClaimed=false;
  uint32_t next=0;            // next master tick index to replay
  uint32_t claimedSerial=0;   // newest step serial this lane has played
  void Arm(uint32_t nextTick,bool stepPlayed,uint32_t stepSerial){
    active=true;next=nextTick;stepClaimed=stepPlayed;claimedSerial=stepSerial;
  }
  void Disarm(){active=false;}
  bool Synced(const Clock& c) const {return next==c.tick+1u;}
  bool Due(const Clock& c,uint32_t now,int32_t offsetUs) const {
    if(!active || !c.running)return false;
    const int32_t ahead=int32_t(next-c.tick);
    if(ahead>int32_t(MAX_LEAD))return false;             // early clamp
    if(-ahead>=int32_t(MAX_LAG))return true;             // late clamp
    if(offsetUs>=0 && ahead>0)return false;              // late/zero: never predict
    // Never predict past a clock that has stopped arriving (external clock
    // lost without a Stop): a live clock's newest tick is under a period old.
    if(ahead>0 && int32_t(now-c.stamp[c.tick%RING])>2*c.PeriodUs())return false;
    return int32_t(now-(c.Time(next)+uint32_t(offsetUs)))>=0;
  }
  // A step serial is played at most once per lane.
  bool ClaimStep(uint32_t stepSerial){
    if(stepClaimed && int32_t(stepSerial-claimedSerial)<=0)return false;
    stepClaimed=true;claimedSerial=stepSerial;return true;
  }
  // Replays every due tick through fn(tickIndex); returns how many.
  template<class Fn> uint8_t Service(const Clock& c,uint32_t now,int32_t offsetUs,Fn&& fn){
    uint8_t count=0;
    while(count<MAX_BURST && Due(c,now,offsetUs)){const uint32_t n=next++;fn(n);++count;}
    return count;
  }
};

} // namespace microtiming

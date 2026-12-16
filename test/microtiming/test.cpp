// Host test for include/MicroTiming.h: a model of the SEQ-23 engine (250 us
// engine poll, 24 PPQN master ticks from the internal timer ISR or from
// external MIDI clock observed at the poll) driving one kick lane exactly the
// way SimpleSequencer::serviceMicroLanes()/microLaneTick() do.
#include "MicroTiming.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <random>
#include <set>
#include <vector>
using namespace microtiming;

static constexpr uint64_t POLL = 250;          // engine timer period (us)
static constexpr uint32_t BASE = 0xFFF00000u;  // micros() wraps during every run

struct Fire { uint64_t t; uint32_t serial; uint32_t tick; bool roll; };

struct Sim {
  // configuration
  bool external=false;
  int jitter=0;                     // +/- us on external source ticks
  int32_t offset=0;                 // requested KICK TIME
  bool rollHeld=false, muteHeld=false;
  std::function<bool(uint32_t)> pattern=[](uint32_t){return true;};
  std::mt19937 rng{7};
  // engine state
  Clock clock; Lane lane; Roll roll;
  bool running=false;
  uint32_t absTick=0, masterSerial=0, posCur=0, posPrev=0, lanePos=0;
  uint8_t stepCounter=0; bool stepReq=false;
  std::vector<Fire> fires;
  std::map<uint32_t,uint64_t> tickTime;          // observed time of each master tick
  std::map<uint32_t,uint32_t> stepTick;          // serial -> its boundary tick
  std::vector<uint64_t> rxQueue;                 // external bytes not yet polled
  uint64_t now=0;
  uint32_t nominal=0;

  static uint32_t T(uint64_t t){return uint32_t(t)+BASE;}
  bool laneWanted() const {return offset!=0 || rollHeld || roll.Busy();}
  void fire(uint32_t serial,uint32_t tick,uint64_t t,bool isRoll){fires.push_back({t,serial,tick,isRoll});}

  // internalClockTick(): one master tick.
  void tick(uint64_t t,bool ext){
    if(!running)return;
    ++absTick;tickTime[absTick]=t;
    bool boundary=false;
    if(++stepCounter>=TICKS_PER_STEP){stepCounter=0;stepReq=true;boundary=true;}
    clock.Tick(absTick,T(t),boundary,ext);
    if(boundary)stepTick[clock.serial]=absTick;
  }
  void start(uint64_t t){
    running=true;absTick=0;stepCounter=0;stepReq=false;masterSerial=0;posCur=posPrev=lanePos=0;
    clock.Start(T(t),0,nominal,0);tickTime[0]=t;stepTick[0]=0;roll.Reset();
    if(laneWanted())lane.Arm(0,false,0);else lane.Disarm();
    if(!lane.active && pattern(0))fire(0,0,t,false);
  }
  void stop(){running=false;clock.Stop();lane.Disarm();roll.Reset();}
  void laneTick(uint32_t n,uint64_t t){
    roll.Hold(rollHeld);
    bool patternKick=false;uint32_t serial=0;
    if(clock.Boundary(n,serial) && lane.ClaimStep(serial)){
      assert(clock.serial==masterSerial);
      const uint32_t master=clock.serial;
      const uint32_t pos=serial==master?posCur:int32_t(serial-master)>0?posCur+1:posPrev;
      assert(pos==serial);
      lanePos=pos;
      if(pattern(serial) && !(rollHeld&&muteHeld)){fire(serial,n,t,false);patternKick=true;}
      roll.Boundary(pos%4==0);
    }
    if(roll.Advance() && !patternKick)fire(lanePos,n,t,true);
  }
  void serviceLane(uint64_t t){
    if(!running || !clock.running)return;
    const bool want=laneWanted();
    if(!lane.active){
      if(!want)return;
      lane.Arm(clock.tick+1,true,clock.serial);lanePos=posCur;
    }
    const int32_t off=want?offset:0;
    uint8_t burst=lane.Service(clock,T(t),off,[&](uint32_t n){laneTick(n,t);});
    assert(burst<=MAX_BURST);
    if(!want && lane.Synced(clock))lane.Disarm();
  }
  // runEngine(): RX, step advance, lanes.
  void poll(uint64_t t){
    if(external){
      unsigned budget=8;
      while(budget-- && !rxQueue.empty() && rxQueue.front()<=t){rxQueue.erase(rxQueue.begin());tick(t,true);}
    }
    if(stepReq){
      stepReq=false;
      if(running){
        ++masterSerial;posPrev=posCur;posCur=masterSerial;
        if(!lane.active && pattern(masterSerial))fire(masterSerial,absTick,t,false);
      }
    }
    serviceLane(t);
  }
};

struct Action { uint64_t t; std::function<void(Sim&)> fn; };

// Runs from t=0 to `until`. periodAt(k) is the source period before tick k.
static void run(Sim& s,uint64_t startAt,uint64_t until,std::function<uint32_t(uint32_t)> periodAt,
                std::vector<Action> actions={},uint64_t pollPhase=97){
  s.nominal=periodAt(1);
  std::sort(actions.begin(),actions.end(),[](const Action&a,const Action&b){return a.t<b.t;});
  size_t nextAction=0;
  // Source tick times.
  std::vector<uint64_t> ticks;
  uint64_t t=startAt;
  std::uniform_int_distribution<int> jit(-s.jitter,s.jitter);
  for(uint32_t k=1;t<until;++k){t+=periodAt(k);ticks.push_back(t);}
  bool started=false;
  size_t nextTick=0;uint64_t nextPoll=pollPhase;
  while(true){
    uint64_t candidates[3]={nextPoll,nextTick<ticks.size()&&!s.external?ticks[nextTick]:~0ull,
                            nextAction<actions.size()?actions[nextAction].t:~0ull};
    uint64_t now=std::min({candidates[0],candidates[1],candidates[2],started?~0ull:startAt});
    if(now>=until)break;
    if(!started && now==startAt){
      started=true;
      if(s.external){
        for(uint64_t st:ticks)s.rxQueue.push_back(st+jit(s.rng)); // jittered F8 arrivals
        std::sort(s.rxQueue.begin(),s.rxQueue.end());
        // FA is handled at the poll that sees it.
      }else s.start(startAt);
      continue;
    }
    if(nextAction<actions.size() && now==actions[nextAction].t){actions[nextAction++].fn(s);continue;}
    if(!s.external && nextTick<ticks.size() && now==ticks[nextTick]){s.tick(now,false);++nextTick;continue;}
    if(now==nextPoll){
      if(s.external && started && !s.running && s.fires.empty() && s.absTick==0 && nextTick==0){
        s.start(now);nextTick=1; // FA observed at this poll
      }
      s.poll(now);nextPoll+=POLL;
    }
  }
}

static int64_t clampedOffset(int32_t off,uint32_t period){
  const int64_t lim=int64_t(MAX_LEAD)*period;
  return std::max<int64_t>(-lim,std::min<int64_t>(off,lim));
}

// Every pattern step fires exactly once; returns the max timing error.
static int64_t checkSteps(const Sim& s,uint32_t serialsFrom,uint32_t serialsTo,int32_t off,
                          int64_t lo,int64_t hi,uint32_t period){
  std::map<uint32_t,int> count;int64_t worst=0;
  for(auto& f:s.fires)if(!f.roll)++count[f.serial];
  for(uint32_t q=serialsFrom;q<=serialsTo;++q){
    if(!s.pattern(q))continue;
    if(count[q]!=1){fprintf(stderr,"step %u fired %d times (off %d)\n",q,count[q],off);exit(1);}
  }
  for(auto& f:s.fires){
    if(f.roll || f.serial<serialsFrom || f.serial>serialsTo)continue;
    auto st=s.stepTick.find(f.serial);assert(st!=s.stepTick.end());
    const int64_t want=int64_t(s.tickTime.at(st->second))+clampedOffset(off,period);
    const int64_t err=int64_t(f.t)-want;
    if(err<lo||err>hi){
      fprintf(stderr,"step %u err %lld us outside [%lld,%lld] (off %d, period %u)\n",
              f.serial,(long long)err,(long long)lo,(long long)hi,off,period);exit(1);
    }
    worst=std::max(worst,std::llabs(err));
  }
  return worst;
}

int main(){
  // UI mapping: 0 -> -20.0, 64 -> 0, 127 -> +20.0 ms; v25 advance migration.
  assert(OffsetUs(0)==-20000 && OffsetUs(64)==0 && OffsetUs(127)==20000 && OffsetUs(200)==20000);
  for(int v=1;v<128;++v)assert(OffsetUs(uint8_t(v))>OffsetUs(uint8_t(v-1)));
  char text[8];
  Format(0,text);assert(std::string(text)=="-20.0ms");
  Format(127,text);assert(std::string(text)=="+20.0ms");
  Format(64,text);assert(std::string(text)=="0.0ms");
  Format(65,text);assert(std::string(text)=="+0.3ms");
  assert(UiFromLegacyAdvance(0)==64 && UiFromLegacyAdvance(127)==0);
  for(int v=0;v<128;++v){
    const int32_t legacy=-v*20000/127, now=OffsetUs(UiFromLegacyAdvance(uint8_t(v)));
    assert(std::abs(legacy-now)<=160); // within half a UI step
  }
  // Roll pattern: 1+2+4+8 hits per bar on the 1/32 (3-tick) grid.
  {int hits=0;for(int p=0;p<96;++p)if(RollHit(uint8_t(p))){++hits;assert(p%3==0);}assert(hits==15);
   assert(RollHit(0)&&RollHit(24)&&RollHit(36)&&RollHit(48)&&RollHit(54)&&RollHit(72)&&RollHit(75)&&RollHit(93)&&!RollHit(12));}

  // 1) Internal clock, 60..200 BPM, every offset -20..+20 ms (1 ms steps plus
  // the UI extremes): each step exactly once, within one poll of step+offset.
  int64_t worstInternal=0;
  for(int bpm:{60,97,120,140,174,200}){
    const uint32_t period=2500000u/bpm;
    for(int off=-20000;off<=20000;off+=1000){
      Sim s;s.offset=off;
      const uint64_t until=uint64_t(period)*6*40;
      run(s,1000,until,[&](uint32_t){return period;});
      const uint32_t last=uint32_t((until-1000)/(period*6))-2;
      // Step 0 is never early: it plays at the start (within one poll).
      checkSteps(s,0,0,off<0?0:off,0,int64_t(POLL)-1,period);
      worstInternal=std::max(worstInternal,checkSteps(s,1,last,off,0,int64_t(POLL)-1,period));
    }
  }
  // 2) External clock with +/-200 us source jitter seen through the 250 us
  // poll. Late/zero: within one poll of the observed step + offset. Early:
  // predicted; the bound below is the stated residual error.
  constexpr int64_t EXT_EARLY_BOUND=1000;
  int64_t worstExternalEarly=0;
  for(int bpm:{60,120,174,200}){
    const uint32_t period=2500000u/bpm;
    for(int off=-20000;off<=20000;off+=1000){
      Sim s;s.external=true;s.jitter=200;s.offset=off;s.rng.seed(bpm*131+off);
      const uint64_t until=uint64_t(period)*6*48;
      run(s,1000,until,[&](uint32_t){return period;});
      const uint32_t last=uint32_t((until-1000)/(period*6))-2;
      if(off>=0)checkSteps(s,0,last,off,0,int64_t(POLL)-1,period);
      else {
        // Step 0 is never early; after the tracker settles (one beat) the
        // prediction error stays inside the stated bound.
        checkSteps(s,0,0,0,0,int64_t(POLL)-1,period);
        worstExternalEarly=std::max(worstExternalEarly,checkSteps(s,4,last,off,-EXT_EARLY_BOUND,EXT_EARLY_BOUND,period));
        checkSteps(s,1,last,off,-int64_t(period),int64_t(period),period);
      }
    }
  }
  // 3) Short steps: 300 BPM x4 rate (tick 2083 us, 5 ticks = 10.4 ms) clamps
  // a 20 ms offset either way, still exactly once per step.
  {const uint32_t period=2083;
   for(int off:{-20000,-9000,9000,20000}){
     Sim s;s.offset=off;run(s,1000,uint64_t(period)*6*60,[&](uint32_t){return period;});
     checkSteps(s,0,0,off<0?0:off,0,int64_t(POLL),period);
     checkSteps(s,1,55,off,-int64_t(POLL),int64_t(POLL),period);
   }}
  // 4) Tempo change (internal): 120 -> 170 BPM mid-run and back, early and
  // late. Exactly once; the early error is bounded by the period change times
  // the prediction distance (here < 1 tick of difference).
  for(int off:{-20000,-7000,7000,20000}){
    Sim s;s.offset=off;
    auto periodAt=[](uint32_t k){return k<200?20833u:k<400?14705u:20833u;};
    run(s,1000,20833ull*600,periodAt);
    std::map<uint32_t,int> count;for(auto& f:s.fires)++count[f.serial];
    for(uint32_t q=0;q<95;++q)assert(count[q]==1);
    for(auto& f:s.fires){
      if(f.serial==0)continue; // never early
      const int64_t want=int64_t(s.tickTime.at(s.stepTick.at(f.serial)))+off;
      assert(std::llabs(int64_t(f.t)-want)<=int64_t(POLL)+6*(20833-14705));
    }
  }
  // 5) Start/stop: an early first step fires at the start (no earlier step);
  // stop cancels a pending late step; restart begins cleanly.
  {const uint32_t period=12500; // 200 BPM
   Sim s;s.offset=-20000;run(s,5000,5000+75000*4,[&](uint32_t){return period;});
   assert(!s.fires.empty() && s.fires[0].serial==0 && s.fires[0].t>=5000 && s.fires[0].t<5000+POLL);
   Sim late;late.offset=20000;
   // Stop 10 ms after step 4: its +20 ms trigger is still pending.
   run(late,5000,5000+75000*6,[&](uint32_t){return period;},
       {{5000+75000*4+10000,[](Sim& x){x.stop();}}});
   for(auto& f:late.fires)assert(f.serial<4);
   assert(late.fires.size()==4 && !late.lane.active);}
  // 6) Changing the offset while running (sweeps across zero, hand-back to
  // the unshifted path at 0): never a lost or doubled step.
  for(bool ext:{false,true}){
    Sim s;s.external=ext;s.jitter=ext?150:0;
    std::vector<Action> acts;
    const uint32_t period=17361; // 144 BPM
    for(int i=0;i<60;++i){
      const int32_t off=(i%7==6)?0:int32_t((i*7919)%41-20)*1000;
      acts.push_back({uint64_t(50000+i*period*5+(i*37)%3000),[off](Sim& x){x.offset=off;}});
    }
    run(s,1000,uint64_t(period)*6*60,[&](uint32_t){return period;},acts);
    std::map<uint32_t,int> count;for(auto& f:s.fires)++count[f.serial];
    for(uint32_t q=0;q<56;++q)if(count[q]!=1){fprintf(stderr,"sweep ext=%d step %u x%d\n",ext,q,count[q]);return 1;}
  }
  // 7) Pad-10 roll: starts on the next beat after the press, lands on the
  // 3-tick grid with the same offset as the pattern kicks, merges with them.
  for(bool ext:{false,true})for(int off:{-20000,-12000,0,9000,20000}){
    const uint32_t period=20833; // 120 BPM
    Sim s;s.external=ext;s.jitter=ext?150:0;s.offset=off;
    s.pattern=[](uint32_t q){return q%4==0||q%8==6;};
    const uint64_t press=1000+uint64_t(period)*(24*2+7)+3000; // between beats 2 and 3
    const uint64_t release=press+uint64_t(period)*96*2;
    run(s,1000,release+uint64_t(period)*48,[&](uint32_t){return period;},
        {{press,[](Sim& x){x.rollHeld=true;}},{release,[](Sim& x){x.rollHeld=false;}}});
    std::set<uint32_t> kickTicks;
    for(auto& f:s.fires){
      assert(kickTicks.insert(f.tick).second); // never two hits on one tick
      if(f.tick==0)continue; // the first step is never early
      if(off>=0 || !ext){
        const int64_t err=int64_t(f.t)-(int64_t(s.tickTime.at(f.tick))+off);
        assert(err>=0 && err<int64_t(POLL));
      }else{
        const int64_t err=int64_t(f.t)-(int64_t(s.tickTime.at(f.tick))+off);
        assert(std::llabs(err)<=EXT_EARLY_BOUND || f.tick<24);
      }
    }
    // The roll's first hit is the first beat at or after the press, as seen
    // on the lane's own (shifted) timeline.
    uint32_t firstRoll=~0u;for(auto& f:s.fires)if(f.roll){firstRoll=std::min(firstRoll,f.tick);}
    uint32_t startTick=0;
    while(int64_t(s.tickTime.at(startTick))+off<int64_t(press))startTick+=24;
    for(uint32_t k=startTick;k<startTick+96*2;++k){
      const bool expect=RollHit(uint8_t((k-startTick)%96)) && int64_t(s.tickTime.at(k))+off<int64_t(release);
      const bool isPatternStep=(k%6==0)&&s.pattern(k/6);
      const bool got=kickTicks.count(k)>0;
      if(expect&&!got){fprintf(stderr,"roll ext=%d off=%d missing tick %u\n",ext,off,k);return 1;}
      if(!expect&&got&&!isPatternStep){fprintf(stderr,"roll ext=%d off=%d stray tick %u\n",ext,off,k);return 1;}
    }
    assert(firstRoll>=startTick);
    // Nothing on a tick that is neither a roll hit nor a pattern step.
    for(uint32_t k:kickTicks){
      const bool pat=(k%6==0)&&s.pattern(k/6);
      const bool inRoll=k>=startTick && k<startTick+96*2 && RollHit(uint8_t((k-startTick)%96));
      assert(pat||inRoll);
    }
  }
  // 8) Pad 1 + pad 10: only the roll sounds (pattern kicks off the roll grid
  // are skipped; those on it are played once, as roll hits).
  {const uint32_t period=20833;Sim s;s.muteHeld=true;
   s.pattern=[](uint32_t q){return q%2==1;}; // off-beat 8ths: mostly off the roll grid
   const uint64_t press=1000+uint64_t(period)*24*2-500;
   run(s,1000,press+uint64_t(period)*96,[&](uint32_t){return period;},{{press,[](Sim& x){x.rollHeld=true;}}});
   uint32_t rollStart=48;
   for(auto& f:s.fires)if(f.tick>=rollStart+2)assert(f.roll);}
  // 9b) External clock stalls 150 ms mid-bar (no Stop) and resumes: a late or
  // zero lane never plays a tick before it is observed, an early lane runs at
  // most MAX_LEAD ticks ahead; every step still plays exactly once.
  for(int off:{-20000,-5000,0,20000}){
    const uint32_t period=20833;
    Sim s;s.external=true;s.offset=off;
    run(s,1000,20833ull*400,[&](uint32_t k){return k==99?period+150000u:period;});
    std::map<uint32_t,int> count;for(auto& f:s.fires)if(!f.roll)++count[f.serial];
    for(uint32_t q=0;q<60;++q)if(count[q]!=1){fprintf(stderr,"stall off=%d step %u x%d\n",off,q,count[q]);return 1;}
    for(auto& f:s.fires){
      if(off>=0)assert(int64_t(f.t)>=int64_t(s.tickTime.at(f.tick)));
      else assert(f.tick==0 || int64_t(f.t)>=int64_t(s.tickTime.at(f.tick-MAX_LEAD)));
    }
  }
  // 9c) Step grid realigned mid-run (external clock lost: the step counter
  // restarts): an early lane may have played a predicted boundary, but a step
  // serial is still never played twice.
  for(int off:{-20000,-9000}){
    const uint32_t period=20833;Sim s;s.offset=off;
    run(s,1000,20833ull*300,[&](uint32_t){return period;},
        {{1000+20833ull*100+20833/2,[](Sim& x){x.stepCounter=2;}}});
    std::map<uint32_t,int> count;for(auto& f:s.fires)++count[f.serial];
    for(auto& c:count)assert(c.second==1);
    uint32_t missing=0;for(uint32_t q=0;q<45;++q)missing+=count.count(q)?0:1;
    printf("realign off=%d: %u step(s) lost at the realignment\n",off,missing);
    assert(missing<=1);
  }
  // 9) Transport stopped: no roll.
  {Sim s;s.rollHeld=true;s.stop();s.serviceLane(0);assert(s.fires.empty()&&!s.lane.active);}

  // External clock lost without a Stop while the lane runs early: the lane
  // must not keep predicting into the silence, and after the firmware's
  // fallback (step grid restarted, microStart(resume)) every step of the new
  // grid is played exactly once.
  {
    Clock c;Lane l;const uint32_t P=20833,OFFSET=uint32_t(-20000);
    uint32_t t=BASE;c.Start(t,0,P,0);l.Arm(0,false,0);
    uint32_t tick=0,lastTickAt=t;uint8_t phase=0;
    std::vector<uint32_t> played;int lateTicks=0;
    auto poll=[&](uint32_t now){
      l.Service(c,now,int32_t(OFFSET),[&](uint32_t n){
        if(int32_t(now-lastTickAt)>int32_t(2*P+POLL))++lateTicks;
        uint32_t s;if(c.Boundary(n,s)&&l.ClaimStep(s))played.push_back(s);});};
    for(int k=1;k<=40;++k){ // 40 ticks: the clock dies two ticks before a step
      t+=P;++tick;if(++phase>=6)phase=0;
      c.Tick(tick,t,phase==0,true);lastTickAt=t;
      for(uint32_t k=0;k<=P/POLL;++k)poll(t+k*uint32_t(POLL));
    }
    const size_t before=played.size();
    for(uint32_t k=0;k<2100000u/POLL;++k)poll(t+P+k*uint32_t(POLL));
    assert(lateTicks==0);                 // nothing replayed into the silence
    assert(played.size()<=before+1);      // at most the step already due
    // Fallback: grid restarts at this tick, lanes re-arm as on Continue.
    t+=2100000u;phase=0;played.clear();
    c.Start(t,tick,P,0);l.Arm(tick+1u,true,0);
    for(int k=1;k<=18;++k){
      t+=P;++tick;if(++phase>=6)phase=0;
      c.Tick(tick,t,phase==0,false);lastTickAt=t;
      for(uint32_t k=0;k<=P/POLL;++k)poll(t+k*uint32_t(POLL));
    }
    assert(played.size()>=3);
    for(size_t i=0;i<played.size();++i)assert(played[i]==uint32_t(i+1)); // 1,2,3.. once each
  }
  printf("PASS: microtiming internal worst %lld us (bound %llu), external early worst %lld us (bound %lld), "
         "clamp, tempo change, start/stop, live offset sweep, pad-10 roll grid/merge/mute\n",
         (long long)worstInternal,(unsigned long long)POLL-1,(long long)worstExternalEarly,(long long)EXT_EARLY_BOUND);
  return 0;
}

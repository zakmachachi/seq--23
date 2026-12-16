#include "SoftSynthProtocol.h"
#include "MidiWirePolicy.h"
#include "SimpleSequencer.h"
#include "OledFlush.h"
static uint8_t getScale(uint8_t mode, const uint8_t** outScale);
#include "KickShapeModel.h"
#include <IntervalTimer.h>
#include <math.h>

// Teensy 4.1's allocator grows in RAM2. Sampling the allocator break gives a
// cheap way to tell a slow heap leak from a timing or hard-fault problem.
extern "C" void* _sbrk(int incr);
extern "C" char _heap_end;
static uint32_t teensyHeapFreeBytes(){
  const uintptr_t heapEnd=reinterpret_cast<uintptr_t>(&_heap_end);
  const uintptr_t heapNow=reinterpret_cast<uintptr_t>(_sbrk(0));
  return heapNow<=heapEnd?(uint32_t)(heapEnd-heapNow):0u;
}
static uint32_t teensyHeapFreeAtBoot=0;
static uint32_t teensyHeapFreeMinimum=UINT32_MAX;
static uint32_t teensyHeapLastSampleMs=0;

// Background Hardware Timer for flawless MIDI clock
static IntervalTimer midiClockTimer;
static volatile bool midiTimerRunning = false;

// 250 us engine poll bounds external-clock RX and local step-dispatch latency.
static IntervalTimer engineTimer;
static volatile bool stepAdvanceRequested = false; // set by internalClockTick

// forward wrapper so ISR stays tiny
static void internalClockTickWrapper();

void sendClockISR() {
  // ISR must be as tiny as possible: emit MIDI Clock and advance internal tick counter
  if(SimpleSequencer::instancePtr)SimpleSequencer::instancePtr->midiSendByte(0xF8);
  internalClockTickWrapper();
}
// MIDI clock timing (24 PPQN)
static uint32_t lastMidiClockMicros = 0;

// external MIDI clock state
static bool externalMidiClockActive = false;
static uint32_t lastExternalClockMillis = 0;
static uint8_t midiStepTickCounter = 0; // counts MIDI clock ticks toward a 16th (6 ticks)

// No special auto-channel mapping: send notes on per-track channels by default

// Rate multiplier slots (no UI since the Pages menu went; stays at 1x)
const float SimpleSequencer::RATE_VALUES[SimpleSequencer::RATE_COUNT] = {
  0.25f, 0.5f, 1.0f, 2.0f, 4.0f
};

// Absolute Timestamp Window for Bulletproof BPM
#define BPM_TICK_WINDOW 49 // 49 timestamps = exactly 48 gaps (2 full beats)
static uint32_t tickTimestamps[BPM_TICK_WINDOW];
static uint8_t tickIndex = 0;
static uint8_t validTicks = 0;
static float smoothedBpm = 120.0f;



// Note length in exact MIDI Clock Ticks. 96 ticks = whole note (96 PPQN at 4/4).
// Granular set: whole, dotted-half, half, dotted-quarter, quarter, dotted-eighth,
// eighth, dotted-sixteenth, sixteenth, sixteenth-triplet, thirty-second.
static const uint8_t noteLenTicks[] = { 96, 72, 48, 36, 24, 18, 12, 9, 6, 4, 3 };
static const char* noteLenNames[] = { "1", "3/4", "1/2", "3/8", "1/4", "3/16", "1/8", "3/32", "1/16", "1/24", "1/32" };
static const uint8_t NOTE_LEN_COUNT = sizeof(noteLenTicks)/sizeof(noteLenTicks[0]);
static const uint8_t NOTE_LEN_DEFAULT_IDX = 8; // 1/16 in the new array

// Division printable names
static const char* divisionNames[] = { "Whole", "Half", "Quarter", "Eighth", "Sixteenth" };

// Trigger-machine helpers defined further down; forward-declared so the pot
// handlers above their definition can size density to each machine's pool.
static uint8_t machinePoolMax(uint8_t machine);

// --- CV out mode tables (Menu 2) ---
static const char* CV_MODE_NAMES[4]   = {"FIX", "GATE", "LFO", "TRIG"};
static const char* LFO_SHAPE_NAMES[3] = {"SAW", "SINE", "SQR"};
// BPM-synced LFO divisions, expressed in beats per cycle (4/1 bar = 16 beats).
static const uint8_t LFO_DIV_COUNT = 7;
static const float LFO_DIV_BEATS[LFO_DIV_COUNT] = {16.f, 8.f, 4.f, 2.f, 1.f, 0.5f, 0.25f};
static const char* LFO_DIV_NAMES[LFO_DIV_COUNT] = {"4/1","2/1","1/1","1/2","1/4","1/8","1/16"};

static float getDivisionFactor(SimpleSequencer::Division d){
  switch(d){
    case SimpleSequencer::DIV_WHOLE: return 4.0f;
    case SimpleSequencer::DIV_HALF: return 2.0f;
    case SimpleSequencer::DIV_QUARTER: return 1.0f;
    case SimpleSequencer::DIV_EIGHTH: return 0.5f;
    case SimpleSequencer::DIV_SIXTEENTH: return 0.25f;
  }
  return 0.25f;
}

SimpleSequencer::SimpleSequencer()
  : bpm(200), lastStepMillis(0), currentStep(0), selectedChannel(0),
    ledStrip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800)
{
  for (uint8_t c=0;c<NUM_CHANNELS;c++){
    pulses[c]=4;
    euclidOffset[c] = 0;
    retrig[c]=1;
    euclidEnabled[c]=false;
    euclidScaleMode[c] = 0;
    muted[c]=false;
    noteOffTick[c]=0;
    for (uint16_t s=0; s<TOTAL_STEPS; s++){
      fillState[c][s] = 0;
      steps[c][s]=false;
      euclidPattern[c][s]=false;
      pitch[c][s] = 255;
      noteLen[c][s] = 255;
      stepRatchet[c][s] = 0;
      stepVelocity[c][s] = 255;
      stepSlide[c][s] = false;
      machineOverlay[c][s] = 0;
    }
    for (uint8_t s=0; s<NUM_STEPS; s++){
      pendingToggle[s] = false;
    }
    numPages[c] = 1;
    editPage[c] = 0;
    numSteps[c] = NUM_STEPS; // default to full 16-step pattern length
    channelPitch[c] = 33; // default A1 — matches Rytm MK2 default TRIG NOTE
    channelVelocity[c] = 100;
    midiChannel[c] = c; // default: CH1->MIDI ch1, CH2->ch2, ... (0-indexed = MIDI ch 1-6)
    synthMidiChannel[c]=255;
    ratchetIntervalTicks[c] = 0;
    lastNotePlaying[c] = 255;
    // Generative defaults
    randomSlideProb[c] = 0;   // 0% slide by default
    octaveSpread[c]    = 0;   // 0 = no octave spread (notes stay in root octave)
    lastScaleMode[c]   = 1;   // remember Major as last-active scale
    randomVelEnabled[c] = false; // Pot 6 press toggles per-channel random velocity
    randomGateEnabled[c] = false;// Pot 5 press toggles per-channel random gate length
    contourBias[c]      = 0;     // Function + encoder 3: melodic contour bias
    // Trigger machine defaults
    trigMachine[c] = TM_OFF;
    trigDensity[c] = 50;
    trigShift[c]   = 0;
    for (uint8_t s = 0; s < NUM_STEPS; s++){
      machinePattern[c][s] = false;
      machineRatchet[c][s] = 0;
      machineKickBpf[c][s] = 255;
    }
    // Kick-specific defaults
    kickNoteSpread[c] = 0;
    kickMenu1ReverbSelected[c] = false;
    kickSweepTime[c] = 64;
    kickTailMod[c] = 0;
    kickBpfMix[c] = 64;
    kickRatchetProb[c] = 0;
    kickExtrasAreFills[c] = 0;
    for(unsigned i=0;i<6;++i){hooverParam[c][i]=softsynth::HOOVER_DEFAULTS[i];screechParam[c][i]=softsynth::SCREECH_DEFAULTS[i];}
    screechLevel[c]=96;skitterTiming[c]=1;
    hooverPeriod[c]=1;hooverMix[c]=64;hooverLevel[c]=96;acidLevel[c]=96;acidModded[c]=true;
    acidOutputLevel[c]=127;
    acidParam[c][0]=62; acidParam[c][1]=76; acidParam[c][2]=92;
    acidParam[c][3]=48; acidParam[c][4]=88; acidParam[c][5]=0;
    machineExtraCount[c] = 0;
    for (uint8_t i = 0; i < NUM_STEPS; i++) machineExtraSeq[c][i] = 0;
    // Gate length default per channel
    noteLenIdx[c] = NOTE_LEN_DEFAULT_IDX;
  }
  midiChannel[3]=softsynth::KICK_CHANNEL;
  synthMidiChannel[3]=softsynth::KICK_CHANNEL;
  midiChannel[4]=softsynth::CHANNEL;
  synthMidiChannel[4]=softsynth::CHANNEL;
  for (uint8_t i = 0; i < NUM_CV_OUTS; i++){
    cvVolts[i] = 0.0f;
    cvMode[i] = CV_FIX;
    cvChannel[i] = 0;
    lfoShape[i] = 1;        // sine
    lfoSyncBpm[i] = true;
    lfoDivIdx[i] = 4;       // 1/4
    lfoPeriodMs[i] = 500;
    trigLenMs[i] = 10;
    cvLastCode[i] = 0xFFFF; // force first DAC write
    cvOutEnabled[i] = true;
  }
  for (uint8_t c = 0; c < NUM_CHANNELS; c++) chTrigMs[c] = 0;
  for (uint8_t k=0;k<MATRIX_KEYS;k++){
    matrixRawState[k] = 0;
    matrixState[k] = false;
    matrixLastDebounce[k] = 0;
  }
  lastMidiClockMicros = 0;
  absoluteTickCounter = 0;
  globalPage = 0;
}

void SimpleSequencer::begin(){
  // set instance pointer for ISRs
  SimpleSequencer::instancePtr = this;
  setupPins();
  // euclidean functionality removed for simplified MIDI test
  lastStepMillis = millis();
  analogWriteResolution(12); // use full resolution where supported
  Serial.begin(115200);
  // init display
  Wire.begin();
  Wire.setClock(400000); // speed up I2C to 400kHz to reduce OLED blocking time
  // quick I2C scan to help debug wiring/address
  Serial.println("Scanning I2C bus...");
  bool any = false;
  // simple I2C scan
  for (uint8_t addr = 1; addr < 127; addr++){
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0){
      Serial.print("I2C device found at 0x"); Serial.println(addr, HEX);
      any = true;
    }
  }
  if (!any) Serial.println("No I2C devices found");

  // initialize display
  displayPresent = display.begin(0x3C);
  display.setRotation(SCREEN_ROTATION); // 0 = normal (release); override to 2 for upside-down PCB
  oledAttach(display, Wire, 0x3C);      // partial updates: only changed bytes go over I2C
  if (!displayPresent) Serial.println("OLED1 not found; continuing without it");

  // second I2C bus + second OLED (overview screen)
  Wire1.begin();
  Wire1.setClock(400000);
  // probe address 0x3C on Wire1 before begin() — avoids long blocking init if absent
  Wire1.beginTransmission(0x3C);
  if (Wire1.endTransmission() == 0){
    display2.begin(0x3C);
    display2.setRotation(SCREEN_ROTATION); // matches the primary screen
    // Screen 2's picture can sit a couple of columns off the glass on some
    // SH1106 modules. With the panel turned 180 degrees, moving the picture
    // away from its left edge means a lower controller column.
    const int nudge = OLED2_NUDGE_PX;
    const int ramColumn = (SCREEN_ROTATION == 2) ? 2 - nudge : 2 + nudge;
    oledAttach(display2, Wire1, 0x3C, (uint8_t)constrain(ramColumn, 0, 4));
    display2Present = true;
    Serial.println("OLED2 detected on Wire1");
  } else {
    Serial.println("OLED2 NOT found on Wire1 (skipping)");
  }
  // Initialize WS2812 step LED strip (16 LEDs at LED_PIN)
  ledStrip.begin();
  ledStrip.setBrightness(LED_BRIGHTNESS);
  ledStrip.clear();
  ledStrip.show();
  bootAnimation();

  // Initialize hardware MIDI_SERIAL for MIDI at 31250 baud
  MIDI_SERIAL.begin(31250);
  // UART-owned storage, drained by its IRQ: no foreground byte queue.
  static uint8_t midiTxBurstSpace[88];
  MIDI_SERIAL.addMemoryForWrite(midiTxBurstSpace,sizeof(midiTxBurstSpace));
  kickPerformance.begin(sendPerformanceCC, this);
  heldFxButtons.Begin(sendPerformanceCC,this);
  kickMixer.begin(sendPerformanceCC, this);
  // initialize high-resolution clock reference for internal MIDI output
  lastMidiClockMicros = micros();
  ARM_DEMCR |= ARM_DEMCR_TRCENA;
  ARM_DWT_CTRL |= ARM_DWT_CTRL_CYCCNTENA;

  // MIDI clock timing handled by global `lastMidiClockMicros`


  // attempt to auto-load saved state from EEPROM
  loadState();
  teensyHeapFreeAtBoot=teensyHeapFreeBytes();
  teensyHeapFreeMinimum=teensyHeapFreeAtBoot;
  teensyHeapLastSampleMs=millis();
  // Start only after restored state is complete, not during EEPROM loading.
  engineTimer.begin([](){ if (SimpleSequencer::instancePtr) SimpleSequencer::instancePtr->runEngine(); }, 250);

  // NOTE: the MAX11300 (PIXI) is brought up lazily on first use (see
  // ensurePixi), not here — so a quiet/half-wired SPI bus can never stall boot.

  // Boot straight into the Notes page so there's a real menu on screen instead
  // of the placeholder default overview.
  activeMenu = 1;
}

// Bring up the MAX11300 once, the first time CV is actually needed (entering the
// Analog menu or running the 'v' self-test). Kept out of begin() so SPI never
// blocks boot.
void SimpleSequencer::ensurePixi(){
  if (pixiInit) return;
  pixiInit = true;
  Serial.println("PIXI: init...");
  pixiPresent = pixi.begin();
  if (pixiPresent){
    uint16_t id = pixi.readReg(Max11300::REG_DEVICE_ID);
    Serial.print("PIXI MAX11300 detected, dev_id=0x"); Serial.println(id, HEX);
    for (uint8_t i = 0; i < NUM_CV_OUTS; i++){
      if (cvOutEnabled[i]) pixi.configDac(CV_PORTS[i], Max11300::RANGE_0_TO_10);
    }
    Serial.print("Configured "); Serial.print(NUM_CV_OUTS);
    Serial.println(" CV out(s) as 0-10V DACs (quarantined outs skipped)");
  } else {
    Serial.println("PIXI MAX11300 not detected on SPI");
  }
}

// Removed helper setStepLED and refreshStepLEDs; using updateLEDs() below.

void SimpleSequencer::midiSendByte(uint8_t b){
  if(!midiwire::IsSync(b))return;
  uint32_t mask;__asm__ volatile("mrs %0, primask":"=r"(mask)::"memory");__disable_irq();
  if(MIDI_SERIAL.availableForWrite()>0)MIDI_SERIAL.write(b);else ++midiRealtimeOverflows;
  __asm__ volatile("msr primask, %0"::"r"(mask):"memory");
}

bool SimpleSequencer::midiSendMessage(uint8_t status,uint8_t a,uint8_t b,bool control){
  uint32_t mask;__asm__ volatile("mrs %0, primask":"=r"(mask)::"memory");__disable_irq();
  bool sent=midiwire::Message(MIDI_SERIAL,status,a,b,control);
  __asm__ volatile("msr primask, %0"::"r"(mask):"memory");return sent;
}
void SimpleSequencer::retryMidiNoteOffs(){
  // Retain releases under overload; never leave a hanging receiver note.
  uint32_t mask;__asm__ volatile("mrs %0, primask":"=r"(mask)::"memory");__disable_irq();
  unsigned budget=8;
  for(unsigned ch=0;ch<16&&budget;++ch)for(unsigned word=0;word<4&&budget;++word){
    while(pendingMidiOff[ch][word]&&budget){
      unsigned bit=__builtin_ctz(pendingMidiOff[ch][word]);
      if(!midiSendMessage(0x90|ch,word*32+bit,0)){budget=0;break;}
      pendingMidiOff[ch][word]&=~(1u<<bit);--budget;
    }
  }
  __asm__ volatile("msr primask, %0"::"r"(mask):"memory");
}

void SimpleSequencer::sendAcidCC(uint8_t ch,uint8_t cc,uint8_t value){
  if(ch>=NUM_CHANNELS||!synthMachine(ch))return;
  cc&=127;value&=127;
  uint32_t primask;
  __asm__ volatile ("mrs %0, primask" : "=r" (primask) :: "memory");
  __disable_irq();
  synthCCValue[ch][cc]=value;synthCCPending[ch][cc]=true;
  if(midiSendMessage(0xB0|outputMidiChannel(ch),cc,value,cc!=29&&cc!=119&&cc!=77)){
    synthCCPending[ch][cc]=false;
  }
  __asm__ volatile ("msr primask, %0" :: "r" (primask) : "memory");
}

void SimpleSequencer::syncKickHeldControls(uint8_t ch){
  if(!kickSeedRow(ch))return;
  // Pad 1 + pad 10: the Teensy skips the pattern kicks instead, so the
  // Seed must not mute the roll hits.
  const bool mute=kickHeldButtonDown[0]&&!kickRollHeld;
  kickHeldMuteActive=mute;
  midiSendMessage(0xB0|softsynth::KICK_CHANNEL,heldfx::KICK_TEMP_MUTE,mute?127:0,true);

  const bool levelDown=kickHeldButtonDown[3];
  if(levelDown!=kickHeldLevelActive){
    if(midiSendMessage(0xB0|softsynth::KICK_CHANNEL,heldfx::KICK_TEMP_LEVEL,levelDown?127:0,true))
      kickHeldLevelActive=levelDown;
  }

  const bool dub=kickDubButtonHeld;
  if(dub!=kickDubActive){
    if(midiSendMessage(0xB0|softsynth::KICK_CHANNEL,heldfx::KICK_DUB_ECHO,dub?127:0,true))
      kickDubActive=dub;
  }

  const bool shortDecay=kickHeldButtonDown[4]||dub;
  if(shortDecay!=kickHeldDecayActive){
    if(midiSendMessage(0xB0|softsynth::KICK_CHANNEL,heldfx::KICK_TEMP_DECAY,shortDecay?127:0,true))
      kickHeldDecayActive=shortDecay;
  }

  const bool randomHeld=kickHeldButtonDown[1];
  if(randomHeld&&!kickHeldRandomHpfActive){
    kickHeldRng^=kickHeldRng<<13;kickHeldRng^=kickHeldRng>>17;kickHeldRng^=kickHeldRng<<5;
    kickHeldRandomHpfValue=(uint8_t)(1u+(kickHeldRng%127u)); // logarithmic 140..800 Hz range in the Seed
  }
  if(!randomHeld)kickHeldRandomHpfValue=0;
  kickHeldRandomHpfActive=randomHeld;

  kickHeldSweepHpfValue=0;kickHeldSweepActive=false;

  uint8_t hpf=kickHeldSweepHpfValue>kickHeldRandomHpfValue
                 ?kickHeldSweepHpfValue:kickHeldRandomHpfValue;
  if(hpf!=kickHeldLastHpfValue){
    if(midiSendMessage(0xB0|softsynth::KICK_CHANNEL,heldfx::KICK_PERFORMANCE_HPF,hpf,true))
      kickHeldLastHpfValue=hpf;
  }
  kickHeldPitchActive=kickHeldButtonDown[2];
}

void SimpleSequencer::randomizeKickCue(){
  const uint8_t kr=kickRow;
  if(!kickPresetInitialized){
    kickCurrentPreset.note=channelPitch[kr];
    kickCurrentPreset.decay=kickPerformance.parameterValue(KickPerformance::DECAY);
    kickCurrentPreset.shape=kickPerformance.parameterValue(KickPerformance::SHAPE);
    kickCurrentPreset.sweep=kickSweepTime[kr];
    kickPreviousPreset=kickCuePreset=kickCurrentPreset;
    kickPresetInitialized=true;
  }
  KickPreset base;
  uint32_t irqState;
  __asm__ volatile ("mrs %0, primask" : "=r" (irqState) :: "memory");
  __disable_irq();base=kickCurrentPreset;
  __asm__ volatile ("msr primask, %0" :: "r" (irqState) : "memory");
  auto nextRandom=[this](){
    uint32_t& x=kickPresetRng;x^=x<<13;x^=x>>17;x^=x<<5;return x;
  };
  const uint8_t mode=euclidScaleMode[kr] ? euclidScaleMode[kr] : 5; // diminished auxiliary when scale is OFF
  const uint8_t* scale=nullptr;const uint8_t size=getScale(mode,&scale);
  const int root=channelPitch[kr];
  uint8_t candidates[7];uint8_t count=0;
  for(int delta=-3;delta<=3;++delta){
    if(!delta)continue;
    const int note=int(base.note)+delta;
    if(note<0||note>127)continue;
    int pc=(note-root)%12;if(pc<0)pc+=12;
    bool inScale=false;
    for(uint8_t i=0;i<size;++i)if((scale[i]%12)==pc){inScale=true;break;}
    if(inScale)candidates[count++]=(uint8_t)note;
  }
  KickPreset cue=base;
  // Usually change pitch and decay, sometimes shape, but always change at
  // least two available parameters so the cue is audible and useful.
  bool doPitch=count&&(nextRandom()%100u)<80u;
  bool doDecay=(nextRandom()%100u)<75u;
  bool doShape=(nextRandom()%100u)<25u;
  for(uint8_t guard=0;guard<3&&(int(doPitch)+int(doDecay)+int(doShape))<2;++guard){
    if(!doPitch&&count)doPitch=true;
    else if(!doDecay)doDecay=true;
    else doShape=true;
  }
  if(doPitch)cue.note=candidates[nextRandom()%count];
  if(doDecay)cue.decay=(uint8_t)(nextRandom()&127u);
  if(doShape){
    int shape=int(base.shape)+int(nextRandom()%39u)-19;
    cue.shape=(uint8_t)constrain(shape,0,127);
  }
  __asm__ volatile ("mrs %0, primask" : "=r" (irqState) :: "memory");
  __disable_irq();kickCuePreset=cue;
  __asm__ volatile ("msr primask, %0" :: "r" (irqState) : "memory");
}

// UI values last synchronized with the active kick. Knob edits are adopted
// into the current preset on the next real kick trigger.
static uint8_t kickUiSynced[4]={0,0,0,0};
static bool kickUiSyncedValid=false;
static volatile bool kickUiSyncPending=false;
static uint8_t kickSweepSel=255;
static int kickStepOffset=0;
static bool kickLastHitSwap=false;

void SimpleSequencer::applyKickProgression(uint8_t& note){
  // Preset pitch is the root; preserve each step's relative pitch offset.
  const uint8_t kr=kickRow;
  kickStepOffset=(int)note-(int)channelPitch[kr];
  KickPreset live{channelPitch[kr],kickPerformance.parameterValue(KickPerformance::DECAY),
                  kickPerformance.parameterValue(KickPerformance::SHAPE),kickSweepTime[kr]};
  if(!kickPresetInitialized){
    kickCurrentPreset=kickPreviousPreset=kickCuePreset=live;
    kickPresetInitialized=true;
  }
  if(!kickUiSyncedValid){
    kickUiSynced[0]=live.note;kickUiSynced[1]=live.decay;
    kickUiSynced[2]=live.shape;kickUiSynced[3]=live.sweep;
    kickUiSyncedValid=true;
  }
  if(kickPresetPending==1){
    KickPreset old=kickCurrentPreset;kickCurrentPreset=kickPreviousPreset;
    kickPreviousPreset=old;kickPresetCommitted=true;kickPresetPending=0;
    kickUiSyncPending=true;
  }else if(kickPresetPending==2){
    kickPreviousPreset=kickCurrentPreset;kickCurrentPreset=kickCuePreset;
    kickPresetCommitted=true;kickPresetPending=0;
    kickUiSyncPending=true;
  }else if(!kickCueSwapHeld){
    const bool changed=live.note!=kickUiSynced[0]||live.decay!=kickUiSynced[1]||
                       live.shape!=kickUiSynced[2]||live.sweep!=kickUiSynced[3];
    if(changed){
      if(!kickPresetCommitted)kickPreviousPreset=kickCurrentPreset;
      if(live.note!=kickUiSynced[0])kickCurrentPreset.note=live.note;
      if(live.decay!=kickUiSynced[1])kickCurrentPreset.decay=live.decay;
      if(live.shape!=kickUiSynced[2])kickCurrentPreset.shape=live.shape;
      if(live.sweep!=kickUiSynced[3])kickCurrentPreset.sweep=live.sweep;
      kickUiSynced[0]=live.note;kickUiSynced[1]=live.decay;
      kickUiSynced[2]=live.shape;kickUiSynced[3]=live.sweep;
    }
  }
  const KickPreset& selected=kickCueSwapHeld?kickCuePreset:kickCurrentPreset;
  note=(uint8_t)constrain((int)selected.note+kickStepOffset,0,127);
  // These are sent on the trigger edge. Sweep uses updateKickShapeCC below.
  kickLastHitSwap=kickCueSwapHeld;
  kickSweepSel=selected.sweep;
}

void SimpleSequencer::sendKickOverlay(uint8_t mode,const KickPreset& preset){
  (void)mode;(void)preset; // Step 6/8 overlay audio path is temporarily disabled.
}

bool SimpleSequencer::synthMidiChannelInUse(uint8_t midiCh,uint8_t except) const{
  if(except!=4 && midiCh==softsynth::CHANNEL)return true;
  if(except!=3 && midiCh==softsynth::KICK_CHANNEL)return true;
  for(uint8_t c=0;c<NUM_CHANNELS;++c)
    if(c!=except&&synthMachine(c)&&synthMidiChannel[c]==midiCh)return true;
  return false;
}

bool SimpleSequencer::assignSynthMidiChannel(uint8_t ch){
  if(ch>=NUM_CHANNELS)return false;
  if(ch==3)return false;
  if(ch==4){synthMidiChannel[ch]=softsynth::CHANNEL;return true;}
  auto occupied=[this,ch](uint8_t candidate){
    for(uint8_t c=0;c<NUM_CHANNELS;++c){
      if(c==ch)continue;
      if(c==4&&candidate==softsynth::CHANNEL)return true;
      if(c==3&&candidate==softsynth::KICK_CHANNEL)return true;
      if(synthMachine(c)&&synthMidiChannel[c]==candidate)return true;
      if(!synthMachine(c)&&midiChannel[c]==candidate)return true;
    }
    return false;
  };
  if(synthMidiChannel[ch]>=softsynth::USER_CHANNEL_FIRST&&synthMidiChannel[ch]<=softsynth::USER_CHANNEL_LAST&&
     !occupied(synthMidiChannel[ch]))return true;
  for(uint8_t candidate=softsynth::USER_CHANNEL_FIRST;candidate<=softsynth::USER_CHANNEL_LAST;++candidate){
    if(!occupied(candidate)){synthMidiChannel[ch]=candidate;return true;}
  }
  return false;
}

void SimpleSequencer::syncAudioMachine(uint8_t ch){
  if(!synthMachine(ch))return;
  bool h=audioMachine[ch]==AM_HOOVER;
  bool sc=audioMachine[ch]==AM_SCREECH;
  sendAcidCC(ch,softsynth::ENGINE,sc?64:h?127:0);
  for(uint8_t i=0;i<6;++i)sendAcidCC(ch,(sc?90:h?70:20)+i,sc?screechParam[ch][i]:h?hooverParam[ch][i]:acidParam[ch][i]);
  if(h){sendAcidCC(ch,76,hooverPeriod[ch]==0?0:hooverPeriod[ch]==1?64:127);sendAcidCC(ch,78,hooverLevel[ch]);}
  else if(sc){sendAcidCC(ch,96,screechLevel[ch]);sendAcidCC(ch,97,screechStyle[ch]);}
  else {sendAcidCC(ch,26,24);sendAcidCC(ch,27,45);sendAcidCC(ch,28,acidLevel[ch]);sendAcidCC(ch,30,acidModded[ch]?127:0);}
  for(uint8_t i=0;i<6;++i)sendAcidCC(ch,softsynth::FX_BASE+i,synthFx[ch][i]);
  sendAcidCC(ch,softsynth::DIST_MODEL,synthDistModel[ch]?64:0);
  sendAcidCC(ch,softsynth::SKITTER,skitterEnabled[ch]?skitterTiming[ch]+1:0);
  sendAcidCC(ch,softsynth::ACID_COMP_AMOUNT,acidCompAmount[ch]);
  sendAcidCC(ch,softsynth::ACID_COMP_ENABLE,acidCompEnabled[ch]?127:0);
  sendAcidCC(ch,softsynth::ACID_OUTPUT_LEVEL,acidOutputLevel[ch]);
  static const uint8_t acidBpfPeriodCC[5]={0,1,2,4,8};
  sendAcidCC(ch,softsynth::ACID_BPF_PERIOD,acidBpfPeriodCC[acidBpfPeriod[ch]%5]);
}

void SimpleSequencer::cycleAudioMachine(uint8_t ch){
  if(ch>=NUM_CHANNELS||ch==3)return;
  // NONE -> ACID -> HOOVER -> SCREECH -> NONE. The Acid Seed plays all
  // three again; non-Kick patterns can use them independently of the
  // trigger generator selected on this row. Row 7 has one more stop, first
  // after NONE: EXT RADS (GESTALT on the Kick Seed's audio input), so one
  // press makes a plain row 7 the effect row.
  //   row 7: NONE -> EXT RADS -> ACID -> HOOVER -> SCREECH -> NONE
  const bool fromGestalt=gestaltRow(ch);
  const bool toGestalt=ch==GESTALT_ROW&&!fromGestalt&&audioMachine[ch]==AM_NONE;
  const uint8_t previous=audioMachine[ch];
  uint8_t next=toGestalt?(uint8_t)AM_NONE:(uint8_t)((previous+1)%AM_COUNT);
  if(previous==AM_NONE&&next!=AM_NONE&&!assignSynthMidiChannel(ch)){
    if(!fromGestalt)return;
    next=AM_NONE; // no free synth lane: EXT RADS goes straight back to NONE
  }
  uint32_t primask;
  __asm__ volatile ("mrs %0, primask" : "=r" (primask) :: "memory");
  __disable_irq();
  if(lastNotePlaying[ch]<128 && MIDI_SERIAL.availableForWrite()<6){
    audioCyclePending[ch]=true;
    __asm__ volatile ("msr primask, %0" :: "r" (primask) : "memory");return;
  }
  if(lastNotePlaying[ch]<128){
    midiSendNoteOff(outputMidiChannel(ch),lastNotePlaying[ch],0);
  }
  lastNotePlaying[ch]=255;noteOffTick[ch]=0;ratchetIntervalTicks[ch]=0;
  audioMachine[ch]=next;audioCyclePending[ch]=false;
  if(previous!=AM_NONE&&next==AM_NONE){
    if(ch!=4 && midiChannel[ch]==softsynth::CHANNEL)midiChannel[ch]=softsynth::CHANNEL_B;
    for(unsigned cc=0;cc<128;++cc)synthCCPending[ch][cc]=false;
  }
  // Inside the same guard as the note-off above, so no step can sound in
  // between: in EXT RADS the row sends no MIDI.
  if(toGestalt)gestaltMode=true;
  else if(fromGestalt)gestaltMode=false;
  __asm__ volatile ("msr primask, %0" :: "r" (primask) : "memory");
  kickMixMode=false;heldStep=-1;
  if(previous!=next)syncAudioMachine(ch);
  // Entering sends the stored settings; leaving switches the effect off on
  // the Seed and keeps them here.
  if(toGestalt)queueGestaltCC(GESTALT_ALL);
  else if(fromGestalt)queueGestaltCC(GESTALT_OFF);
}

// GESTALT CC i (TABLE_HI + i) as the Seed should have it. Outside EXT RADS
// the effect is off: TABLE OFF, COMP and WARM OFF, OUT 0 dB.
uint8_t SimpleSequencer::gestaltWireValue(uint8_t i) const {
  const bool on=gestaltMode;
  const uint16_t table=on?gestaltTable:gestalt::TABLE_OFF;
  if(i==0)return uint8_t(table>>7);
  if(i==1)return uint8_t(table&127);
  const uint8_t cc=uint8_t(gestalt::TABLE_HI+i);
  if(!on&&(cc==gestalt::COMP||cc==gestalt::WARM))return 0;
  if(!on&&cc==gestalt::OUT)return 64;
  return i-2<7?gestaltValue[i-2]&127:0;
}

// Through the kick CC path (sendPerformanceCC, which refuses while the UART is
// short of room for a note), so a GESTALT move can never delay a kick. What is
// refused stays pending for flushGestaltCC() from the foreground loop.
void SimpleSequencer::queueGestaltCC(uint16_t mask){
  gestaltPending|=mask&GESTALT_ALL;
  flushGestaltCC();
}

void SimpleSequencer::flushGestaltCC(){
  // Lowest CC first and stop at the first refusal, so TABLE_HI always goes
  // out before the TABLE_LO that applies it.
  while(gestaltPending){
    const uint8_t i=(uint8_t)__builtin_ctz(gestaltPending);
    if(!sendPerformanceCC(this,uint8_t(gestalt::TABLE_HI+i),gestaltWireValue(i)))return;
    gestaltPending&=uint16_t(~(1u<<i));
  }
}

// RADS: K1 TABLE, K2 DRIVE, K3 SRR, K4 MIX, K5 FAMILY. PUMP: K1 COMP, K2 REL,
// K3 WARM, K4 OUT. Only a change is sent.
void SimpleSequencer::adjustGestalt(uint8_t pot,int ticks){
  if(gestaltRadsPage()){
    if(pot==0||pot==4){
      int t=gestaltTable;
      if(pot==0)t=constrain(t+ticks,0,(int)gestalt::TABLE_MAX);
      else if(t==gestalt::TABLE_OFF){if(ticks>0)t=1;} // FAMILY from OFF: the first table
      else {
        const int pos=(t-1)%gestalt::FAMILY_SIZE;
        const int fam=constrain((t-1)/gestalt::FAMILY_SIZE+ticks,0,gestalt::FAMILY_COUNT-1);
        t=fam*gestalt::FAMILY_SIZE+pos+1;
      }
      if(t==gestaltTable)return;
      gestaltTable=(uint16_t)t;queueGestaltCC(3u);
      return;
    }
    if(pot>3)return;
    pot=uint8_t(pot-1); // DRIVE, SRR, MIX
  }else if(gestaltPumpPage()){
    if(pot>3)return;
    pot=uint8_t(pot+3); // COMP, REL, WARM, OUT
  }else return;
  const uint8_t v=(uint8_t)constrain((int)gestaltValue[pot]+ticks,0,127);
  if(v==gestaltValue[pot])return;
  gestaltValue[pot]=v;queueGestaltCC(uint16_t(1u<<(pot+2)));
}

// One page row in musical units (row 0..5, RADS on MENU 1, PUMP on MENU 2).
// name/value/note hold at least 16 chars; an empty name is an unused knob.
void SimpleSequencer::gestaltText(uint8_t row,char* name,char* value,char* note) const {
  name[0]=value[0]=note[0]=0;
  auto db=[](char* out,int d10){snprintf(out,16,"%c%d.%ddB",d10<0?'-':'+',abs(d10)/10,abs(d10)%10);};
  const uint16_t t=gestaltTable;
  if(gestaltRadsPage()){
    const uint8_t* v=gestaltValue;
    switch(row){
      case 0:strcpy(name,"TABLE");gestalt::TableLabel(t,value);
        if(t)strcpy(note,gestalt::FamilyName(gestalt::Family(t)));
        break;
      case 1:strcpy(name,"DRIVE");db(value,gestalt::DriveDb10(v[0]));break;
      case 2:{
        strcpy(name,"SRR");const uint32_t hz=gestalt::SrrHz(v[1]);
        if(v[1]>=127)strcpy(value,"OFF");
        else if(hz<1000)snprintf(value,16,"%luHz",(unsigned long)hz);
        else snprintf(value,16,"%lu.%lukHz",(unsigned long)(hz/1000),(unsigned long)(hz%1000/100));
        break;
      }
      case 3:strcpy(name,"MIX");snprintf(value,16,"%u%%",unsigned(v[2])*100u/127u);break;
      case 4:strcpy(name,"FAMILY");strcpy(value,t?gestalt::FamilyName(gestalt::Family(t)):"OFF");
        if(t)snprintf(note,16,"%u/%u",unsigned(gestalt::Family(t))+1u,unsigned(gestalt::FAMILY_COUNT));
        break;
      default:break;
    }
  }else{
    const uint8_t* v=gestaltValue+3;
    switch(row){
      case 0:strcpy(name,"COMP");if(v[0])snprintf(value,16,"%u",v[0]);else strcpy(value,"OFF");break;
      case 1:strcpy(name,"REL");snprintf(value,16,"%u %s",v[1],gestalt::RelName(v[1]));break;
      case 2:strcpy(name,"WARM");if(v[2])snprintf(value,16,"%u",v[2]);else strcpy(value,"OFF");break;
      case 3:strcpy(name,"OUT");db(value,gestalt::OutDb10(v[3]));break;
      default:break;
    }
  }
}

// Screen 1: the numbered list of the kick back menu (KickMixer::draw).
// Screen 2: the knob last turned, large.
void SimpleSequencer::drawGestaltView(Adafruit_SH1106G& d,bool focus){
  const bool rads=gestaltRadsPage();
  char name[16],value[16],note[16];
  d.clearDisplay();d.setTextWrap(false);d.setTextColor(SH110X_WHITE);d.setTextSize(1);
  if(!focus){
    d.setCursor(0,0);d.print(rads?"EXT RADS  KICK IN":"EXT PUMP  KICK IN");
    for(uint8_t i=0;i<6;++i){
      gestaltText(i,name,value,note);
      if(!name[0])continue;
      const uint8_t y=8+i*8;
      d.setCursor(0,y);d.print(i+1);d.print(' ');d.print(name);
      d.setCursor(56,y);d.print(value); // row 5 names the family of row 1
    }
    d.setCursor(0,57);d.print(rads?"MENU2 PUMP  K5 FAMILY":"MENU1 RADS  64=0dB");
  }else{
    uint8_t row=lastTouchedPot>=0&&lastTouchedPot<6?uint8_t(lastTouchedPot):0;
    gestaltText(row,name,value,note);
    if(!name[0]){row=0;gestaltText(0,name,value,note);}
    d.setCursor(2,1);d.print(rads?"RADS ":"PUMP ");d.print(name);
    d.setTextSize(strlen(value)<=10?2:1);d.setCursor(2,16);d.print(value);d.setTextSize(1);
    d.setCursor(2,38);d.print(note);
    // Raw position: TABLE across its 512 tables, everything else 0..127.
    const bool table=rads&&(row==0||row==4);
    const int raw=table?gestaltTable:gestaltValue[rads?row-1:row+3];
    const int full=table?gestalt::TABLE_MAX:127;
    d.drawRect(2,50,124,6,SH110X_WHITE);d.fillRect(3,51,raw*122/full,4,SH110X_WHITE);
  }
  d.setTextWrap(true);oledFlush(d);
}

void SimpleSequencer::midiSendNoteOn(uint8_t channel,uint8_t note,uint8_t vel){
  channel&=15;note&=127;
  uint32_t mask;__asm__ volatile("mrs %0, primask":"=r"(mask)::"memory");__disable_irq();
  uint32_t bit=1u<<(note%32);auto& pending=pendingMidiOff[channel][note/32];
  bool ready=true;
  if(pending&bit){ready=midiSendMessage(0x90|channel,note,0);if(ready)pending&=~bit;}
  if(!ready||!midiSendMessage(0x90|channel,note,vel))++midiNoteOverflows;
  __asm__ volatile("msr primask, %0"::"r"(mask):"memory");
}
void SimpleSequencer::midiSendNoteOff(uint8_t channel,uint8_t note,uint8_t){
  channel&=15;note&=127;
  uint32_t mask;__asm__ volatile("mrs %0, primask":"=r"(mask)::"memory");__disable_irq();
  uint32_t bit=1u<<(note%32);auto& pending=pendingMidiOff[channel][note/32];
  if(midiSendMessage(0x90|channel,note,0))pending&=~bit;else pending|=bit;
  __asm__ volatile("msr primask, %0"::"r"(mask):"memory");
}

void SimpleSequencer::setupPins(){
  // 1. Setup encoder pins FIRST
  // Pot push buttons (used as encoder switches) are configured later; no quadrature encoders present
  // (analog pot pins do not need pinMode). Ensure pot push buttons are inputs:
  for (uint8_t p=0; p< (sizeof(POT_BTN_PINS)/sizeof(POT_BTN_PINS[0])); p++){
    pinMode(POT_BTN_PINS[p], INPUT_PULLUP);
  }
  // 2. Setup matrix pins (rows inputs, cols outputs)
  for (uint8_t c=0; c< (sizeof(MATRIX_COL_PINS)/sizeof(MATRIX_COL_PINS[0])); c++){
    pinMode(MATRIX_COL_PINS[c], OUTPUT);
    digitalWrite(MATRIX_COL_PINS[c], MATRIX_COL_IDLE);
  }
  for (uint8_t r=0; r< (sizeof(MATRIX_ROW_PINS)/sizeof(MATRIX_ROW_PINS[0])); r++){
    // Use pulldown on rows; columns are driven HIGH when active
    pinMode(MATRIX_ROW_PINS[r], INPUT_PULLDOWN);
  }
  // Note: START / CHANNEL modifiers are now matrix buttons (see MATRIX_BTN_START_INDEX / MATRIX_BTN_CHANNEL_INDEX)

  // 3. Handle LED_BUILTIN conflict (Pin 13)
  bool isPin13Used = false;
  for (uint8_t p=0; p< (sizeof(POT_BTN_PINS)/sizeof(POT_BTN_PINS[0])); p++){
    if (POT_BTN_PINS[p] == 13) { isPin13Used = true; break; }
  }

  if (!isPin13Used) {
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, LOW);
  } else {
    // Ensure Pin 13 is strictly an input if used by an encoder
    pinMode(13, INPUT_PULLUP);
    Serial.println("Pin 13 LED disabled to support Encoder 3 Switch.");
  }

  debugLedFlag = false;
  debugLedOffTime = 0;
}

// static instance pointer for ISR forwarding
SimpleSequencer* SimpleSequencer::instancePtr = nullptr;

void SimpleSequencer::handleButtonIRQ(uint8_t idx){
  // (no-op when using Bounce2 polling). Kept for backward compatibility.
}

void SimpleSequencer::loop(){
  // UI-only loop: read controls and update display. Time-critical MIDI work runs in engine timer.
  readButtons();
  readEncoders();
  unsigned long now = millis();
  if((uint32_t)(now-teensyHeapLastSampleMs)>=1000u){
    teensyHeapLastSampleMs=(uint32_t)now;
    const uint32_t freeHeap=teensyHeapFreeBytes();
    if(freeHeap<teensyHeapFreeMinimum)teensyHeapFreeMinimum=freeHeap;
    // These breadcrumbs survive a Teensy hard fault/reset and are printed by
    // the existing 'f' diagnostic command. They show heap trend and timing
    // headroom at the time of the last sample.
    CrashReport.breadcrumb(1,freeHeap);
    CrashReport.breadcrumb(2,teensyHeapFreeMinimum);
    CrashReport.breadcrumb(3,(uint32_t)(now/1000u));
    CrashReport.breadcrumb(4,(midiEngineMaxCycles+300u)/600u);
    CrashReport.breadcrumb(5,midiEngineOverruns);
    CrashReport.breadcrumb(6,midiNoteOverflows+midiRealtimeOverflows);
  }
  if(kickUiSyncPending){
    KickPreset selected;
    uint32_t irqState;
    __asm__ volatile ("mrs %0, primask" : "=r" (irqState) :: "memory");
    __disable_irq();
    selected=kickCurrentPreset;
    kickUiSyncPending=false;
    __asm__ volatile ("msr primask, %0" :: "r" (irqState) : "memory");
    const uint8_t kr=kickRow;
    const int rootShift=(int)selected.note-(int)channelPitch[kr];
    __asm__ volatile ("mrs %0, primask" : "=r" (irqState) :: "memory");
    __disable_irq();
    channelPitch[kr]=selected.note;
    kickSweepTime[kr]=selected.sweep;
    for(uint16_t s=0;s<TOTAL_STEPS;++s)
      if(pitch[kr][s]!=255)
        pitch[kr][s]=(uint8_t)constrain((int)pitch[kr][s]+rootShift,0,127);
    __asm__ volatile ("msr primask, %0" :: "r" (irqState) : "memory");
    kickPerformance.setParameterValue(KickPerformance::DECAY,selected.decay);
    kickPerformance.setParameterValue(KickPerformance::SHAPE,selected.shape);
    kickUiSynced[0]=selected.note;kickUiSynced[1]=selected.decay;
    kickUiSynced[2]=selected.shape;kickUiSynced[3]=selected.sweep;
    kickSweepSel=selected.sweep;
    kickUiSyncedValid=true;
    kickPresetCommitted=false;
  }
  // Kick performance pads remain armed while the sequencer is focused on any
  // channel; the MIDI gestures still target the dedicated Kick Seed channel.
  heldFxButtons.Scope(1);
  if(heldFxTransportWasRunning && !isRunning){heldFxButtons.Clear();kickRollHeld=false;}
  heldFxTransportWasRunning=isRunning;
  heldFxButtons.Service(now);
  serviceKickPadOverrides();
  kickPerformance.setHeldFx(heldFxButtons.Selected(),heldFxButtons.Held(),now);
  if(heldFxDisplaySelection!=heldFxButtons.Selected()){
    heldFxDisplaySelection=heldFxButtons.Selected();kickMixer.invalidate();lastDisplayMillis=0;
  }

  // --- LIVE MODIFIERS (computed from fresh matrix state) ---
  bool fnHeld   = isFunctionHeld();
  bool fillNow  = isFillHeld();
  bool pageHeld = (MATRIX_BTN_PAGE_INDEX < MATRIX_KEYS) && matrixState[MATRIX_BTN_PAGE_INDEX];
  // Plain Fill = global fill performance (unchanged). Function+Fill = slide-all
  // on the active channel. Function+Page cycles the page count on release;
  // Fill joining in makes it the clear combo below, so the cycle is dropped.
  fillModeActive = fillNow && !fnHeld;
  slideAllHold   = fillNow && fnHeld;
  if (pageHeld && fillNow) pageCyclePending = false;
  // CV mode submenu lives only while Function is held; releasing FN returns to
  // the normal Analog view.
  if (!fnHeld && cvSubmenu) cvSubmenu = false;
  // Run the CV engine (gate/LFO/trig) every loop pass, in every menu.
  cvService();
  serviceMutateHold(now);
  serviceKickLane();
  if (fillModeActive != fillBtnLastState){
    Serial.print("FILL "); Serial.println(fillModeActive ? "ON" : "OFF");
    fillBtnLastState = fillModeActive;
  }

  // --- CLEAR: Function + Page + Fill held together for 1s clears active ch ---
  if (fnHeld && pageHeld && fillNow){
    if (clearComboStartMs == 0){
      clearComboStartMs = now;
    } else if (!clearComboFired && (now - clearComboStartMs) >= 1000){
      clearTrack(selectedChannel);
      clearComboFired = true;
      clearAnimCh = selectedChannel;
      clearAnimEndMs = now + 700;
      Serial.print("CLEAR (hold) CH"); Serial.println(selectedChannel + 1);
    }
  } else {
    clearComboStartMs = 0;
    clearComboFired = false;
  }

  // Transport (Play/Stop) is now Function + Menu 4 held together.
  bool startReading = fnHeld && matrixState[MATRIX_BTN_MENU4_INDEX];
  if (startReading != startLastReading){
    startLastDebounceTime = now;
  }
  if ((now - startLastDebounceTime) > debounceMs){
    if (startReading != startState){
      startState = startReading;
      if (startState){
        // PRESSED: Reset the modifier flag
        startStopModifierFlag = false;
      } else {
        // RELEASED: Only toggle transport if we DID NOT use it to mute a track
        if (!startStopModifierFlag) {
          // toggle running state
          isRunning = !isRunning;
          // Trigger play/stop OLED splash for ~900ms
          transportAnimIsPlay = isRunning;
          transportAnimEndMs = millis() + 900;
          Serial.print("TRANSPORT "); Serial.println(isRunning ? "PLAY" : "STOP");
          if (isRunning){
            midiStepTickCounter = 0;
            stepAdvanceRequested = false;
            // reset absolute tick counter so internal timing/ratchets start aligned
            absoluteTickCounter = 0;
            if(kickOffbassPlaying<128)midiSendNoteOff(softsynth::CHANNEL,kickOffbassPlaying,0);
            kickOffbassPlaying=255;kickOffbassOffTick=0;
            for(uint8_t i=0;i<4;++i)kickOffbassValid[i]=false;
            midiSendByte(0xFA); // MIDI Start
            midiSendByte(0xF8); // MIDI Clock
            currentStep = 0;
            globalPage = 0;
            microStart(micros(),externalMidiClockActive,false);
            for (uint8_t ch=0; ch<NUM_CHANNELS; ch++){
              bool isActive = isStepActive(ch, playIdx(ch, localStep(ch)));
              if (isActive && !laneOwns(ch)) triggerChannel(ch);
            }
            if (!externalMidiClockActive && !midiTimerRunning) {
              float eff = (float)bpm * rateCurrent;
              if (eff < 1.0f) eff = 1.0f;
              uint32_t interval = (uint32_t)(2500000.0f / eff);
              midiClockTimer.begin(sendClockISR, interval);
              midiTimerRunning = true;
            }
          } else {
            microStop();
            for (uint8_t ch=0; ch<NUM_CHANNELS; ch++){
              if (noteOffTick[ch]){
                if (lastNotePlaying[ch] < 128) midiSendNoteOff(outputMidiChannel(ch), lastNotePlaying[ch], 0);
                noteOffTick[ch] = 0;
              }
            }
            if(kickOffbassPlaying<128)midiSendNoteOff(softsynth::CHANNEL,kickOffbassPlaying,0);
            kickOffbassPlaying=255;kickOffbassOffTick=0;
            for(uint8_t i=0;i<4;++i)kickOffbassValid[i]=false;
            midiSendByte(0xFC); // MIDI Stop
            if (midiTimerRunning) { midiClockTimer.end(); midiTimerRunning = false; }
            currentStep = 0;
            midiStepTickCounter = 0;
            stepAdvanceRequested = false;
          }
        }
      }
    }
  }
  startLastReading = startReading;
  // serial commands: drain buffer and execute only the latest typed command
  if (Serial.available()){
    char c = 0;
    while (Serial.available()){
      char ch = Serial.read();
      if (ch == '\n' || ch == '\r') continue;
      c = ch;
    }
    if (c == 't' || c == 'T') runSwitchTest(10000);
    if (c == 'd' || c == 'D'){
      // cycle division
      stepDivision = (Division)((stepDivision + 1) % 5);
      Serial.print("Division: "); Serial.println(divisionNames[(int)stepDivision]);
    }
    if (c == 'c' || c == 'C'){
      // Clear saved EEPROM state (one-time clear)
      SaveData z = {};
      z.magicNumber = 0;
      EEPROM.put(0, z);
      Serial.println("Saved state cleared (EEPROM).");
    }
    if (c == 'p' || c == 'P'){
      // play test note C3 on channel 0 immediately
      Serial.println("Play C3 (ch1)");
      triggerChannel(0);
    }
    if (c == 'r' || c == 'R'){
      printEncoderRaw();
    }
    if (c == 'f' || c == 'F'){
      if (CrashReport){
        Serial.println(CrashReport);
      } else {
        Serial.println("No Teensy hard-fault report is stored.");
      }
    }
    if (c == 'v' || c == 'V'){
      cvSelfTest();
    }
    if (c == 'x' || c == 'X'){
      pixiDiag();
    }
    if (c == 'y' || c == 'Y'){
      pixiPinTest();
    }
    if (c == 'w' || c == 'W'){
      pixiDump();
    }
    if (c == 'z' || c == 'Z'){
      pixiStaged();
    }
    if (c == 'j' || c == 'J'){
      // Spare-port test: configure SPARE_PORT (assumed wired to nothing) as a
      // DAC at 5V. Survives -> chip+supply fine, the failing ports are
      // damaged/shorted/loaded. Dies -> global fault on any driver enable.
      const uint8_t SPARE_PORT = 10;
      Serial.print("--- PIXI SPARE-PORT (P"); Serial.print(SPARE_PORT); Serial.println(") TEST ---");
      pixiInit = true; pixiPresent = false;
      cvOutEnabled[0] = false; cvOutEnabled[1] = false; // quarantine both jacks
      if (!pixi.begin()){ Serial.println("DEAD after reset -> power-cycle again"); }
      else {
        uint16_t irq = pixi.readReg(0x01);
        Serial.print("VMON idle: "); Serial.println((irq & 0x8000) ? "FAULT" : "clear");
        pixi.configDac(SPARE_PORT, Max11300::RANGE_0_TO_10);
        delay(10);
        uint16_t id = pixi.readReg(Max11300::REG_DEVICE_ID);
        Serial.print("after cfg P"); Serial.print(SPARE_PORT);
        Serial.print(": dev_id=0x"); Serial.println(id, HEX);
        if (id == 0x424){
          pixi.setVoltage0to10(SPARE_PORT, 5.0f);
          delay(10);
          id = pixi.readReg(Max11300::REG_DEVICE_ID);
          Serial.print("after 5V on P"); Serial.print(SPARE_PORT);
          Serial.print(": dev_id=0x"); Serial.println(id, HEX);
          if (id == 0x424){
            irq = pixi.readReg(0x01);
            Serial.print("VMON loaded: "); Serial.println((irq & 0x8000) ? "FAULT" : "clear");
            Serial.print("P"); Serial.print(SPARE_PORT);
            Serial.println(" OK at 5.00V (measure that pin) -> chip+supply healthy");
          } else {
            Serial.println("-> died on DAC WRITE: supply collapses under output load");
          }
        } else {
          Serial.println("-> died on ANY driver enable");
        }
      }
    }
    if (c == 'k' || c == 'K'){
      // P19-only bring-up: skip P0 entirely (its driver latches the chip) to
      // prove the rest of the chip is healthy. Power-cycle first.
      Serial.println("--- PIXI P19-ONLY BRING-UP ---");
      pixiInit = true; pixiPresent = false;
      cvOutEnabled[0] = false; // quarantine P0: engine + watchdog won't touch it
      cvOutEnabled[1] = true;
      if (!pixi.begin()){ Serial.println("DEAD after reset -> power-cycle again"); }
      else {
        pixi.configDac(CV_PORTS[1], Max11300::RANGE_0_TO_10);
        delay(10);
        uint16_t id = pixi.readReg(Max11300::REG_DEVICE_ID);
        Serial.print("after cfg P19: dev_id=0x"); Serial.println(id, HEX);
        if (id == 0x424){
          pixi.setVoltage0to10(CV_PORTS[1], 5.0f);
          delay(10);
          id = pixi.readReg(Max11300::REG_DEVICE_ID);
          Serial.print("after 5V on P19: dev_id=0x"); Serial.println(id, HEX);
          if (id == 0x424){
            pixiPresent = true;
            cvVolts[1] = 5.0f;
            cvLastCode[1] = 0xFFFF;
            Serial.println("P19 OK at 5.00V (measure jack 2). P0 left untouched.");
            Serial.println("-> P0 is the fault: check jack-1 tip-to-ground short, else port damaged.");
          }
        }
      }
    }
    if (c == 'm' || c == 'M'){
      runMidiPinMonitor(2000);
    }
    if (c == 'e' || c == 'E'){
      // run encoder switch test for 10s
      runEncoderSwitchTest(10000);
    }
    // MIDI test notes: send one NoteOn at a known pitch on ch 1, then NoteOff
    // 100ms later, ignoring sequencer state. Used to find which MIDI note
    // actually triggers a pad on the Rytm. Press the corresponding key in
    // the serial monitor and listen.
    if (c == '1' || c == '2' || c == '3' || c == '4' || c == '5' || c == '6'){
      static const uint8_t testNotes[6] = {24, 36, 48, 60, 72, 84}; // C1..C6
      uint8_t n = testNotes[c - '1'];
      Serial.print("TEST note "); Serial.print(n); Serial.println(" on ch 1");
      midiSendNoteOn(0, n, 100);
      delay(120);
      midiSendNoteOff(0, n, 0);
    }
    if (c == 'g' || c == 'G'){
      // Diagnostic: dump current channel state to track down silent triggers
      Serial.println("--- DIAG ---");
      Serial.print("running="); Serial.print(isRunning);
      Serial.print(" bpm="); Serial.print(bpm);
      Serial.print(" sel=CH"); Serial.print(selectedChannel + 1);
      Serial.print(" gateIdx="); Serial.println(noteLenIdx[selectedChannel]);
      for (uint8_t cc = 0; cc < NUM_CHANNELS; cc++){
        uint8_t activeSteps = 0, fillSteps = 0;
        uint16_t base = (uint16_t)editPage[cc] * NUM_STEPS;
        for (uint8_t s = 0; s < NUM_STEPS; s++){
          if (steps[cc][base + s]) activeSteps++;
          if (fillState[cc][base + s] == 1) fillSteps++;
        }
        Serial.print("CH"); Serial.print(cc + 1);
        Serial.print(" muted="); Serial.print(muted[cc]);
        Serial.print(" eucEn="); Serial.print(euclidEnabled[cc]);
        Serial.print(" scale="); Serial.print(euclidScaleMode[cc]);
        Serial.print(" pulses="); Serial.print(pulses[cc]);
        Serial.print(" rootPitch="); Serial.print(channelPitch[cc]);
        Serial.print(" vel="); Serial.print(channelVelocity[cc]);
        Serial.print(" activeSteps="); Serial.print(activeSteps);
        Serial.print(" fillSteps="); Serial.println(fillSteps);
      }
      Serial.print("fillModeActive="); Serial.println(fillModeActive);
      Serial.print("MIDI tx drops: note="); Serial.print(midiNoteOverflows);
      Serial.print(" realtime="); Serial.println(midiRealtimeOverflows);
      Serial.print("Engine max/overruns: ");
      Serial.print((midiEngineMaxCycles + 300u) / 600u);
      Serial.print("us / "); Serial.println(midiEngineOverruns);
      Serial.print("Heap free/start/min: "); Serial.print(teensyHeapFreeBytes());
      Serial.print("/"); Serial.print(teensyHeapFreeAtBoot);
      Serial.print("/"); Serial.println(teensyHeapFreeMinimum);
      Serial.println("------------");
    }
  }
  // MIDI clock generation and external MIDI handling moved to `runEngine()` only to avoid race conditions.

  // Time-critical MIDI processing (advancing steps/note-offs/MIDI RX) now runs in the engine timer.
  // Update display + LEDs together at the configured refresh interval.
  // Pushing WS2812 too often disables interrupts during the bit-bang and starves
  // the matrix scan; the original 60Hz-ish cadence was correct.
  // Kick pad feedback takes screen 2 while a pad is held (plus a linger);
  // the page underneath redraws in full once it ends.
  const bool padOverlay=display2Present && kickPadOverlayActive(now);
  if(kickPadOverlayWasOn && !padOverlay){
    kickPerformance.invalidate();kickMixer.invalidate();lastDisplayMillis=0;
  }
  kickPadOverlayWasOn=padOverlay;
  const bool screen2Free=display2Present && !heldFxButtons.Selected() && !padOverlay;
  if(displayPresent && (kickCCPage() || kickFxPage() || kickMixPage())){
    // OLED1 stays a permanent grid; OLED2 keeps intentional focus.
    // The component renders dirty frames at no more than 25 FPS.
    if (kickMixPage()) kickMixer.render(display, screen2Free ? &display2 : nullptr, millis());
    else kickPerformance.render(display, screen2Free ? &display2 : nullptr, bpm, millis());
    if (millis() - lastDisplayMillis > displayRefreshMs){
      updateLEDs();
      lastDisplayMillis = millis();
    }
  } else if (displayPresent && millis() - lastDisplayMillis > displayRefreshMs){
    // drawDisplay() returns early for every menu view before its own LED
    // refresh, so the LEDs must be pushed here (as in v1.4.0).
    updateLEDs();
    drawDisplay();
    if (screen2Free) drawOverview();
    lastDisplayMillis = millis();
  }
  if(!displayPresent && millis()-lastDisplayMillis>displayRefreshMs){
    updateLEDs();
    lastDisplayMillis=millis();
  }
  if(display2Present && heldFxButtons.Selected())kickPerformance.renderHeldFx(display2,bpm,millis());
  if(padOverlay && (uint32_t)(millis()-kickPadFrameMs)>=40u){
    kickPadFrameMs=millis();
    drawKickPadOverlay(kickPadFrameMs);
  }
}

// Map row/col to linear button index (0..29)
static inline uint8_t matrixIndex(uint8_t row, uint8_t col){
  return (row * MATRIX_COLS) + col;
}

void SimpleSequencer::scanMatrixStep(){
  uint32_t now = millis();
  uint8_t col = matrixScanCol;

  digitalWrite(MATRIX_COL_PINS[col], MATRIX_COL_ACTIVE);
  delayMicroseconds(5);

  for (uint8_t r = 0; r < MATRIX_ROWS; r++){
    uint8_t raw = (digitalRead(MATRIX_ROW_PINS[r]) == HIGH) ? 1 : 0; // pressed when HIGH (match teensi.ino)
    uint8_t idx = matrixIndex(r, col);
    if (raw != matrixRawState[idx]){
      matrixRawState[idx] = raw;
      matrixLastDebounce[idx] = now;
    }
    if ((now - matrixLastDebounce[idx]) > debounceMs){
      bool pressed = (matrixRawState[idx] == 1);
      if (pressed != matrixState[idx]){
        matrixState[idx] = pressed;
        if (matrixPendingEdgeCount < MATRIX_KEYS){
          matrixPendingEdges[matrixPendingEdgeCount++] = pressed ? (uint8_t)(idx | 0x80) : idx;
        }
      }
    }
  }

  // restore column to idle and advance
  digitalWrite(MATRIX_COL_PINS[col], MATRIX_COL_IDLE);
  matrixScanCol = (matrixScanCol + 1) % MATRIX_COLS;
}

void SimpleSequencer::readButtons(){
  // Scan all 6 columns each call (~250us total). Matrix is now sampled at
  // full speed every loop iteration, including just after the 17ms OLED
  // I2C transfer, so no key-press goes longer than one loop iteration
  // before being seen.
  matrixPendingEdgeCount = 0;
  for (uint8_t c = 0; c < MATRIX_COLS; c++){
    scanMatrixStep();
  }

  // Snapshot before dispatching buttons or reading encoders: a simultaneous
  // Function+turn must not become part of the saved state.
  const bool fnHeld = isFunctionHeld();
  if (fnHeld && !fnHeldPrev) onFunctionPressed();
  else if (!fnHeld && fnHeldPrev) onFunctionReleased();
  fnHeldPrev = fnHeld;

  // Dispatch only once every column has updated matrixState. Function is on
  // column 4 but CH3-CH6 sit on columns 3..0, so dispatching inline let a
  // simultaneous FN+CHn press run the channel handler before Function's own
  // column had been read, silently turning a mute into a channel select.
  for (uint8_t e = 0; e < matrixPendingEdgeCount; e++){
    uint8_t idx = matrixPendingEdges[e] & 0x7F;
    uint8_t row = idx / MATRIX_COLS;
    uint8_t col = idx % MATRIX_COLS;
    if (matrixPendingEdges[e] & 0x80) onKeyPress(row, col); else onKeyRelease(row, col);
  }
}

// Called when a debounced press is detected
void SimpleSequencer::onKeyPress(uint8_t row, uint8_t col){
  uint8_t i = matrixIndex(row, col);
  // Five quick Function taps save the patch. A press that used Function as a
  // modifier (Function + Page, + Menu, + step...) breaks the run, so cycling
  // pages can never trigger a save.
  static uint8_t fnTapCount=0;
  if(i != MATRIX_BTN_FUNCTION_INDEX && isFunctionHeld())fnTapCount=0;
  if(kickPadScope())heldStep=-1;


  // --- Channel select buttons ---
  for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++){
    if (i == MATRIX_BTN_CH[ch]){
      if (isFunctionHeld()){
        muted[ch] = !muted[ch];
        if(ch==4&&muted[ch]&&kickOffbassPlaying<128){
          midiSendNoteOff(softsynth::CHANNEL,kickOffbassPlaying,0);
          kickOffbassPlaying=255;kickOffbassOffTick=0;
        }
        startStopModifierFlag = true;
        muteAnimCh    = ch;
        muteAnimMuted = muted[ch];
        muteAnimEndMs = millis() + 600;
        Serial.print("MUTE CH"); Serial.print(ch+1);
        Serial.println(muted[ch] ? " ON" : " OFF");
      } else {
        selectedChannel = ch;
        heldChannel = (int8_t)ch; // tracks held channel for OLED focus + Pot1 MIDI-out edit
        Serial.print("SEL CH"); Serial.println(ch+1);
      }
      return;
    }
  }

  // --- Function button ---
  // Modifier in most contexts. Elektron-style: while a step is held, tapping
  // Function flips that step's Fill state (0 = normal, 1 = fill-only).
  // Also: 5 quick taps in a row (no step held) saves the patch to EEPROM.
  if (i == MATRIX_BTN_FUNCTION_INDEX){
    static uint32_t fnLastTapMs=0;
    const uint32_t now=millis();
    if(now-fnLastTapMs>2000)fnTapCount=0;
    fnLastTapMs=now;
    if(++fnTapCount>=5){fnTapCount=0;saveState();return;}
    if (heldStep >= 0 && heldStep < (int8_t)NUM_STEPS){
      uint16_t eHs = editIdx(selectedChannel, (uint8_t)heldStep);
      uint8_t &fs = fillState[selectedChannel][eHs];
      fs = (fs == 1) ? 0 : 1;
      steps[selectedChannel][eHs] = true;
      pendingToggle[heldStep] = false;
      fillAnimStep = (uint8_t)heldStep;
      fillAnimSet  = (fs == 1);
      fillAnimEndMs = millis() + 700;
      Serial.print("FILL Ch"); Serial.print(selectedChannel+1);
      Serial.print(" Step ");  Serial.print(heldStep+1);
      Serial.print(" = ");     Serial.println(fs);
    } else {
      // Tap-count retained when a performance pad held the step context.
    }
    return;
  }

  // --- Fill button: held-only modifier (plain = global fill; Function+Fill =
  // slide-all). No on-press action; handled live in loop(). ---
  if (i == MATRIX_BTN_FILL_INDEX){
    return;
  }

  // --- Page button ---
  // Plain tap: step the selected channel's edit page through its enabled
  // pages. Function + Page: cycle that channel's page count 1..4, applied on
  // release so Function + Page + Fill (clear track) never changes it.
  if (i == MATRIX_BTN_PAGE_INDEX){
    lastPageBtnMs = millis();
    if (isFunctionHeld()){
      pageCyclePending = !isFillHeld();
    } else {
      pageCyclePending = false;
      uint8_t ch = selectedChannel;
      editPage[ch] = motifpages::nextEditPage(editPage[ch], numPages[ch]);
      showPageOverlay(ch, false);
      Serial.print("PAGE tap CH"); Serial.print(ch+1);
      Serial.print(" editPage="); Serial.println(editPage[ch] + 1);
    }
    return;
  }

  // --- Menu buttons ---
  if (i == MATRIX_BTN_MENU1_INDEX){
    activeMenu = 1;  // Notes/Scale page (RADS on row 7 in EXT RADS)
    heldStep = -1; focusEncoder = 0;
    // Opening a GESTALT page re-sends all nine, like the kick back menu does,
    // so a power-cycled Seed gets its settings back.
    if (gestaltRadsPage()) queueGestaltCC(GESTALT_ALL);
    Serial.print("MENU1 -> activeMenu=1 (Notes)"); Serial.println();
    return;
  }
  if (i == MATRIX_BTN_MENU2_INDEX){
    activeMenu = 6;  // Kick CC page for TM_KICK, otherwise Analog CV outputs
    heldStep = -1; focusEncoder = 0;
    // Function selects the kick's mix stage; a plain tap always returns to the
    // performance page so the modifier can never strand you on the wrong one.
    kickMixMode = isFunctionHeld() && isKickChannel(selectedChannel);
    acidCompMode = isFunctionHeld() && synthMachine(selectedChannel);
    if (gestaltPumpPage()) queueGestaltCC(GESTALT_ALL); // PUMP page (see MENU1)
    else if (!kickCCPage() && !kickMixPage() && !synthMachine(selectedChannel)) ensurePixi();
    Serial.println(gestaltPumpPage() ? "MENU2 -> GESTALT PUMP (CH15)"
                 : kickMixPage() ? "MENU2 -> Kick MIX (CH15)"
                 : kickCCPage()  ? "MENU2 -> Kick CC (CH15)"
                 : acidCompPage() ? "MENU2 -> Acid compressor" : "MENU2 -> Analog Outs");
    return;
  }
  if (i == MATRIX_BTN_MENU3_INDEX){
    // With or without Function: the Pages menu is gone (pages live on the
    // Page button now).
    activeMenu = 2;  // Euclid
    heldStep = -1; focusEncoder = 0;
    Serial.println("MENU3 -> activeMenu=2 (Euclid)");
    return;
  }
  if (i == MATRIX_BTN_MENU4_INDEX){
    // Function + Menu 4 is the transport (Play/Stop) combo, handled in loop();
    // only switch menus on a plain tap.
    if (!isFunctionHeld()){
      activeMenu = 4;  // Trigger Machines page
      heldStep = -1; focusEncoder = 0;
      Serial.println("MENU4 -> activeMenu=4 (Trigger Machines)");
    }
    return;
  }

  // FUNCTION + step 1/2/3 are the knob-loop record controls (commit edit /
  // make loop / clear loops, v1.2.0+). They skip the kick pads below and
  // reach the Function handlers further down, as in v1.4.0.
  const bool recordKey = isFunctionHeld() && i <= 2;

  // Show what a kick pad does on screen 2 while the pads are live.
  if(i<NUM_STEPS && kickPadScope() && !recordKey)noteKickPad(i,true);

  // LIVE STEPS: kick pads only exist while the KICK channel is selected; on
  // every other track the step buttons edit that track's pattern as normal.
  // KICK MODE (acid back menu, K4 push): the steps are kick pads everywhere.
  const bool kickPads = i<NUM_STEPS && kickPadScope() && !recordKey;
  int8_t kickGesture=-1;
  if(i==0)kickGesture=0;       // step 1: temporary mute
  else if(i==1)kickGesture=1;  // step 2: random 140..800 Hz HPF
  else if(i==2)kickGesture=2;  // step 3: temporary +1 semitone
  else if(i==3)kickGesture=4;  // step 4: new hits end at PUNCH END
  if(!kickPads)kickGesture=-1;
  if(kickGesture>=0){
    kickHeldButtonDown[(uint8_t)kickGesture]=true;
    kickPadClaimMask|=(uint16_t)(1u<<i);
    pendingToggle[i]=false;heldStep=-1;
    Serial.print("KICK GESTURE DOWN step ");Serial.println(i+1);
    return;
  }
  if(kickPads && i==10){kickHeldButtonDown[3]=true;kickPadClaimMask|=(uint16_t)(1u<<i);pendingToggle[i]=false;heldStep=-1;return;}
  if(kickPads && i==11){
    kickDubGestureMask|=1u;kickDubButtonHeld=true;kickPadClaimMask|=(uint16_t)(1u<<i);
    pendingToggle[i]=false;heldStep=-1;return;
  }
  if(kickPads && i==12){
    // Step 13: BPF LFO on the Kick Seed while held.
    kickBpfLfoHeld=true;kickPadClaimMask|=(uint16_t)(1u<<i);
    pendingToggle[i]=false;heldStep=-1;return;
  }
  if(i==4&&synthMachine(selectedChannel)&&!stepKickMode){
    // Let existing notes and feedback tails ring; block only subsequent triggers.
    acidTriggerBlockHeld=true;pendingToggle[i]=false;heldStep=-1;return;
  }

  // Six kick-progression pads are global to the selected KICK machine and
  // remain usable from any sequencer page. State changes are consumed only
  // at a real MIDI-15 trigger in triggerChannel().
  if(kickPadScope()){
    if(i==5){kickPadReverseHeld=true;kickProgressionOwnedMask|=1u<<i;pendingToggle[i]=false;heldStep=-1;return;} // step 6: REVERSE while held
    if(i==6){randomizeKickCue();pendingToggle[i]=false;heldStep=-1;return;} // step 7 (up): randomize cue
    if(i==7){kickPadDriveHeld=true;kickProgressionOwnedMask|=1u<<i;pendingToggle[i]=false;heldStep=-1;return;} // step 8: DRIVE flip while held
    if(i==13){kickPresetPending=1;pendingToggle[i]=false;heldStep=-1;return;} // step 14: restore previous
    if(i==14){kickCueSwapHeld=true;kickProgressionOwnedMask|=1u<<i;pendingToggle[i]=false;heldStep=-1;return;} // hold step 15: audition cue
    if(i==15){kickPresetPending=2;pendingToggle[i]=false;heldStep=-1;return;} // step 16: commit cue
  }

  // Held-FX pads (5, 9, 10) on the KICK row only.
  // Claim before Function shortcuts/pattern editing, so FX cannot alter steps.
  heldFxButtons.Scope(1);
  if(kickPads && heldFxButtons.Press(i)){
    kickRollHeld=(heldFxButtons.Held()&(1u<<9))!=0; // pad 10: sequencer roll
    pendingToggle[i]=false;heldStep=-1;return;
  }

  // --- Step buttons 0-15 only ---
  if (i < NUM_STEPS){
    // Function + step 1 commits the provisional edit so releasing Function
    // keeps it. Only claimed while an edit is actually armed, so Function +
    // step keeps cycling overlays on the Trigger Machines page.
    if (isFunctionHeld() && i == 0 && snapArmed){
      snapCommitted = true;
      pendingToggle[i] = false;
      Serial.println("SNAP commit");
      return;
    }
    // Function + step 2 on the kick page turns the gesture just recorded into
    // a looping modulation and stacks it on whatever is already running, then
    // re-arms so the next knob can be layered without releasing Function.
    if (isFunctionHeld() && i == 1 && (kickCCPage() || kickFxPage())){
      // The loops drive these parameters now, so releasing Function must not
      // revert them back underneath.
      if (commitKickLane()) snapCommitted = true;
      pendingToggle[i] = false;
      return;
    }
    // Same gesture on the Notes page, for pitch, gate and velocity.
    if (isFunctionHeld() && i == 1 && activeMenu == 1){
      if (commitNotesLane()) snapCommitted = true;
      pendingToggle[i] = false;
      return;
    }
    // Function + step 3 drops the per-step locks on this page, or every
    // running modulation on the kick page.
    if (isFunctionHeld() && i == 2 && (activeMenu == 1 || kickCCPage() || kickFxPage())){
      if (kickCCPage() || kickFxPage()) clearKickLanes();
      else {
        clearPageLocks(selectedChannel);
        clearNotesLanes(selectedChannel);
      }
      pendingToggle[i] = false;
      return;
    }
    // Function + step 1..4 jumps to that page when the channel already has
    // it (no auto-grow; Function + Page adds pages). Only after the record
    // controls above have passed on it, never on the kick pads, and not over
    // the Trigger Machines overlay edit. Single-page channels keep the toggle.
    if (isFunctionHeld() && i < numPages[selectedChannel] && numPages[selectedChannel] > 1
        && !isKickChannel(selectedChannel)
        && !(activeMenu == 4 && trigMachine[selectedChannel] != TM_OFF)){
      editPage[selectedChannel] = (uint8_t)i;
      pendingToggle[i] = false;
      showPageOverlay(selectedChannel, false);
      Serial.print("CH"); Serial.print(selectedChannel+1);
      Serial.print(" goto page "); Serial.println(i+1);
      return;
    }
    if (activeMenu == 4 && trigMachine[selectedChannel] != TM_OFF){
      uint8_t &ov = machineOverlay[selectedChannel][editIdx(selectedChannel, i)];
      ov = (ov + 1) % 3;
      heldStep = (int8_t)i;
      lastEncoderMoveTime = millis();
      focusEncoder = 0;
      pendingToggle[i] = false;  // suppress the on-release toggle below
      Serial.print("OVERLAY Ch"); Serial.print(selectedChannel+1);
      Serial.print(" Step "); Serial.print(i+1);
      Serial.print(" = ");
      Serial.println(ov == 0 ? "AUTO" : (ov == 1 ? "FORCE-ON" : "FORCE-OFF"));
      return;
    }
    pendingToggle[i] = true;
    heldStep = (int8_t)i;
    lastEncoderMoveTime = millis();
    focusEncoder = 0;
    Serial.print("STEP_PRESS idx="); Serial.print(i);
    Serial.print(" -> step "); Serial.println(i + 1);
    return;
  }

  // Fell through everything: orphan key, print so user knows it was ignored
  Serial.print("UNHANDLED KEY "); Serial.println(i);
}

// Called when a debounced release is detected
void SimpleSequencer::onKeyRelease(uint8_t row, uint8_t col){
  uint8_t i = matrixIndex(row,col);
  if(i<NUM_STEPS)noteKickPad(i,false);
  // Only steps that were claimed as kick pads on press are released as pads,
  // so the same steps still toggle notes on other tracks.
  const bool claimed = i<16 && (kickPadClaimMask&(1u<<i));
  if(claimed)kickPadClaimMask&=(uint16_t)~(1u<<i);
  int8_t kickGesture=-1;
  if(i==0)kickGesture=0;
  else if(i==1)kickGesture=1;
  else if(i==2)kickGesture=2;
  else if(i==3)kickGesture=4;
  if(claimed && kickGesture>=0){
    kickHeldButtonDown[(uint8_t)kickGesture]=false;
    pendingToggle[i]=false;if(heldStep==int8_t(i))heldStep=-1;
    Serial.print("KICK GESTURE UP step ");Serial.println(i+1);
    return;
  }
  if(claimed && i==10){kickHeldButtonDown[3]=false;pendingToggle[i]=false;return;}
  if(i==4&&acidTriggerBlockHeld){acidTriggerBlockHeld=false;pendingToggle[i]=false;return;}
  if(i==11&&(kickDubGestureMask&1u)){
    kickDubGestureMask&=(uint8_t)~1u;kickDubButtonHeld=kickDubGestureMask!=0;pendingToggle[i]=false;
    if(!kickDubButtonHeld&&midiSendMessage(0xB0|softsynth::KICK_CHANNEL,heldfx::KICK_DUB_ECHO,0,true))kickDubActive=false;
    return;
  }
  if(claimed && i==11){pendingToggle[i]=false;return;}
  if(claimed && i==12&&kickBpfLfoHeld){
    kickBpfLfoHeld=false;pendingToggle[i]=false; // serviceKickPadOverrides() sends the release
    return;
  }
  if(i<16&&(kickProgressionOwnedMask&(1u<<i))){
    kickProgressionOwnedMask&=~(1u<<i);
    if(i==5)kickPadReverseHeld=false;
    if(i==7)kickPadDriveHeld=false;
    if(i==14)kickCueSwapHeld=false;
    pendingToggle[i]=false;return;
  }
  if(i<NUM_STEPS && heldFxButtons.Release(i)){
    kickRollHeld=(heldFxButtons.Held()&(1u<<9))!=0;
    pendingToggle[i]=false;if(heldStep==int8_t(i))heldStep=-1;return;
  }
  // Clear held-channel latch when its button is released
  for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++){
    if (i == MATRIX_BTN_CH[ch] && heldChannel == (int8_t)ch){
      heldChannel = -1;
      break;
    }
  }
  // Function + Page: the page count changes on release (see onKeyPress).
  if (i == MATRIX_BTN_PAGE_INDEX && pageCyclePending){
    pageCyclePending = false;
    if (!isFillHeld()) cyclePageCount(selectedChannel);
  }
  if (i >= NUM_STEPS){
    if (heldStep == (int8_t)i) heldStep = -1;
    return;
  }
  // A normal step pressed before switching to KICK (or to KICK MODE) must not
  // edit its pattern on release. Claimed pads are already swallowed above.
  if(kickPadScope()){pendingToggle[i]=false;heldStep=-1;return;}
  if (pendingToggle[i]){
    bool startHeld = isStartHeld();
    if (startHeld) {
      pendingToggle[i] = false;
    } else {
      uint16_t eI = editIdx(selectedChannel, i);
      if (euclidEnabled[selectedChannel]){
        bool newState = !euclidPattern[selectedChannel][eI];
        euclidPattern[selectedChannel][eI] = newState;
        steps[selectedChannel][eI] = newState;
        if (newState){
          if (pitch[selectedChannel][eI] == 255) pitch[selectedChannel][eI] = channelPitch[selectedChannel];
          if (noteLen[selectedChannel][eI] == 255) noteLen[selectedChannel][eI] = noteLenIdx[selectedChannel];
          if (stepVelocity[selectedChannel][eI] == 255) stepVelocity[selectedChannel][eI] = channelVelocity[selectedChannel];
        }
      } else {
        steps[selectedChannel][eI] = !steps[selectedChannel][eI];
        if (!steps[selectedChannel][eI]){
          noteLen[selectedChannel][eI] = 255;
          pitch[selectedChannel][eI] = 255;
          fillState[selectedChannel][eI] = 0;
          stepRatchet[selectedChannel][eI] = 0;
          stepVelocity[selectedChannel][eI] = 255;
          stepSlide[selectedChannel][eI] = false;
        }
      }
      Serial.print("Ch"); Serial.print(selectedChannel+1);
      Serial.print(" Pg"); Serial.print(editPage[selectedChannel]+1);
      Serial.print(" Step "); Serial.print(i);
      Serial.print(" = "); Serial.println(steps[selectedChannel][eI]);
      pendingToggle[i] = false;
    }
  }
  // Always release the held-step latch when this step is released, otherwise a
  // later Function tap would keep marking the last-touched step as a fill.
  if (heldStep == (int8_t)i) heldStep = -1;
}
// --- Modifier accessors using matrix indices -----------------
bool SimpleSequencer::isFunctionHeld(){
  return (MATRIX_BTN_FUNCTION_INDEX < MATRIX_KEYS) && matrixState[MATRIX_BTN_FUNCTION_INDEX];
}

bool SimpleSequencer::isFillHeld(){
  return (MATRIX_BTN_FILL_INDEX < MATRIX_KEYS) && matrixState[MATRIX_BTN_FILL_INDEX];
}

// Aliases so existing runEngine/loop code compiles without changes
bool SimpleSequencer::isStartHeld()   { return isFunctionHeld() && matrixState[MATRIX_BTN_MENU4_INDEX]; }
bool SimpleSequencer::isChannelHeld() { return matrixState[MATRIX_BTN_PAGE_INDEX]; }

void SimpleSequencer::readEncoders(){
  // Replaced quadrature encoder handling with 6 potentiometers (infinite-scroll style)
  const uint8_t POT_COUNT = (uint8_t)(sizeof(POT_A_PINS)/sizeof(POT_A_PINS[0]));
  static float potPrevAngle[6] = {0};
  static float potAccumulator[6] = {0};
  static bool potFirstRun[6] = {true, true, true, true, true, true};
  static float potMinTick[6] = {0.08f,0.08f,0.08f,0.08f,0.08f,0.08f};
  const float TICK_ANGLE_DEFAULT = 0.08f;
  const float MIN_TICK = 0.03f;
  const float MAX_TICK = 0.20f;
  const float TICK_DECAY = 0.96f;
  const float SMALL_TICK_DIVIDER = 10.0f;
  static int potLastTick[6] = {0,0,0,0,0,0};

  // Pot button debounce (matches teensi.ino logic)
  static bool potBtnState[6] = {false,false,false,false,false,false};
  static bool lastPotBtnState[6] = {false,false,false,false,false,false};
  static unsigned long lastPotBtnChange[6] = {0,0,0,0,0,0};
  const unsigned long POT_BTN_DEBOUNCE_MS = 10;

  kickPerformance.bindSweepTime(&kickSweepTime[selectedChannel]);
  kickPerformance.setFxMenu(kickFxPage());
  kickPerformance.setActive(kickCCPage());
  kickPerformance.setFunctionHeld(kickFxPage() && isFunctionHeld());
  kickPerformance.transport(isRunning,fxBarCounter);
  kickMixer.setActive(kickMixPage());

  // Scan pot buttons (active LOW)
  for (uint8_t i=0;i<POT_COUNT;i++){
    bool pressed = (digitalRead(POT_BTN_PINS[i]) == LOW);
    if (pressed != lastPotBtnState[i]){
      lastPotBtnChange[i] = millis();
      lastPotBtnState[i] = pressed;
    } else if (pressed != potBtnState[i]) {
      if ((millis() - lastPotBtnChange[i]) >= POT_BTN_DEBOUNCE_MS){
        potBtnState[i] = pressed;
        if (kickCCPage() || kickFxPage()){
          kickPerformance.buttonEdge(i, pressed, millis());
        } else if (kickMixPage()){
          kickMixer.buttonEdge(i, pressed, millis());
        } else if (pressed) {
          onPotButtonPress(i);
        } else {
          onPotButtonRelease(i);
        }
      }
    }
  }

  kickPerformance.service(millis());
  kickMixer.service(millis());
  flushFillCC();
  flushGestaltCC();
  for(uint8_t ch=0;ch<NUM_CHANNELS;++ch)if(audioCyclePending[ch])cycleAudioMachine(ch);
  for(uint8_t ch=0;ch<NUM_CHANNELS&&MIDI_SERIAL.availableForWrite()>=124;++ch)if(synthMachine(ch))
    for(unsigned cc=0;cc<128&&MIDI_SERIAL.availableForWrite()>=124;++cc)
      if(synthCCPending[ch][cc])sendAcidCC(ch,cc,synthCCValue[ch][cc]);

  // Scan pots (infinite scroll algorithm)
  for (uint8_t i=0;i<POT_COUNT;i++){
    int valA = analogRead(POT_A_PINS[i]);
    int valB = analogRead(POT_B_PINS[i]);

    float a = (valA - 512.0f) / 512.0f;
    float b = (valB - 512.0f) / 512.0f;
    float angle = atan2f(b, a);
    if (kickCCPage() || kickFxPage() || kickMixPage()){
      if (kickMixPage()) kickMixer.sampleAngle(i, angle);
      else kickPerformance.sampleAngle(i, angle);
      potPrevAngle[i] = angle;
      potFirstRun[i] = false;
      potAccumulator[i] = 0;
      continue;
    }

    if (potFirstRun[i]){ potPrevAngle[i] = angle; potFirstRun[i] = false; }

    float delta = angle - potPrevAngle[i];
    if (delta > M_PI) delta -= 2.0f * M_PI;
    if (delta < -M_PI) delta += 2.0f * M_PI;
    delta = -delta; // match original direction

    float absDelta = fabsf(delta);
    if (absDelta > potMinTick[i]){
      potMinTick[i] = fmaxf(MIN_TICK, potMinTick[i] * 0.7f);
    } else if (absDelta > 0.01f){
      potMinTick[i] = fmaxf(MIN_TICK, potMinTick[i] * 0.97f);
    } else {
      potMinTick[i] = fminf(MAX_TICK, potMinTick[i] * TICK_DECAY + TICK_ANGLE_DEFAULT * (1.0f - TICK_DECAY));
    }

    float effectiveTick = potMinTick[i];
    if (effectiveTick == MIN_TICK) effectiveTick *= SMALL_TICK_DIVIDER;

    potAccumulator[i] += delta;
    int ticks = 0;
    while (potAccumulator[i] >= effectiveTick){ ticks++; potAccumulator[i] -= effectiveTick; }
    while (potAccumulator[i] <= -effectiveTick){ ticks--; potAccumulator[i] += effectiveTick; }

    if (ticks != 0){
      handlePotRotation(i, ticks);
      int target = potLastTick[i] + ticks;
      potLastTick[i] = target;
    }

    if (ticks == 0) potLastTick[i] = 0;
    potPrevAngle[i] = angle;
  }
}

// --- POT BUTTON PRESS HANDLER: Context-dependent actions -------
void SimpleSequencer::onPotButtonPress(uint8_t pot){
  if (kickCCPage() || kickFxPage() || kickMixPage()) return; // Debounced edges handled by the kick components.
  if (gestaltRadsPage() || gestaltPumpPage()) return; // GESTALT knobs have no push action
  if (acidCompPage()){
    if(pot==0){
      acidCompEnabled[selectedChannel]=!acidCompEnabled[selectedChannel];
      const uint8_t value=acidCompEnabled[selectedChannel]?127:0;
      for(uint8_t c=0;c<NUM_CHANNELS;++c){acidCompEnabled[c]=value!=0;if(synthMachine(c))sendAcidCC(c,softsynth::ACID_COMP_ENABLE,value);}
      lastTouchedPot=0;lastPotTouchMs=millis();
    }else if(pot==2){
      microTimeUi[TG_ACID]=microtiming::UI_CENTRE; // K3 push: ACID TIME back to 0 ms
      lastTouchedPot=2;lastPotTouchMs=millis();
    }else if(pot==3){
      stepKickMode=!stepKickMode; // K4 push: LIVE STEPS <-> KICK MODE
      heldStep=-1;lastTouchedPot=3;lastPotTouchMs=millis();
    }
    return;
  }
  // Knob 2 toggles the optional RAT stage on the synth FX page or voice page;
  // its rotation remains the corresponding amount control.
  if((activeMenu==6 || activeMenu==2) && synthMachine(selectedChannel) && pot==1){
    synthDistModel[selectedChannel]^=1u;
    sendAcidCC(selectedChannel,softsynth::DIST_MODEL,synthDistModel[selectedChannel]?64:0);
    lastTouchedPot=1;lastPotTouchMs=millis();return;
  }
  if(activeMenu==2 && synthMachine(selectedChannel) && audioMachine[selectedChannel]==AM_ACID && pot==0){
    uint8_t& period=acidBpfPeriod[selectedChannel];period=(period+1)%5;
    static const uint8_t periodCC[5]={0,1,2,4,8};
    sendAcidCC(selectedChannel,softsynth::ACID_BPF_PERIOD,periodCC[period]);
    lastTouchedPot=0;lastPotTouchMs=millis();return;
  }
  if (activeMenu == 4 && pot == 0){cycleAudioMachine(selectedChannel);return;}
  if (activeMenu == 6 && synthMachine(selectedChannel)){
    if(pot==3){
      if(isFunctionHeld())skitterTiming[selectedChannel]=(skitterTiming[selectedChannel]+1)%4;
      else skitterEnabled[selectedChannel]=!skitterEnabled[selectedChannel];
      sendAcidCC(selectedChannel,softsynth::SKITTER,skitterEnabled[selectedChannel]?skitterTiming[selectedChannel]+1:0);
      lastTouchedPot=3;lastPotTouchMs=millis();
    }else if(audioMachine[selectedChannel]==AM_ACID && pot==0){
      acidModded[selectedChannel]=!acidModded[selectedChannel];
      sendAcidCC(selectedChannel,30,acidModded[selectedChannel]?127:0);
      lastTouchedPot=0;lastPotTouchMs=millis();
    }else if(audioMachine[selectedChannel]==AM_SCREECH && pot==2){
      screechStyle[selectedChannel]=(screechStyle[selectedChannel]+1)%6;
      sendAcidCC(selectedChannel,97,screechStyle[selectedChannel]);
      lastTouchedPot=2;lastPotTouchMs=millis();
    }else if(audioMachine[selectedChannel]==AM_HOOVER && pot==4){
      uint8_t &period=hooverPeriod[selectedChannel];period=(period+1)%3;
      sendAcidCC(selectedChannel,76,period==0?0:period==1?64:127);
    }
    return;
  }
  if (activeMenu == 6){
    // Analog Outs:
    //   FN + pot-button N   -> cycle out N's source channel (1..7)
    //   pot-button N        -> reset that jack's DAC port (latch-up recovery)
    //   pot-button 6        -> soft-reset the whole PIXI + reapply all outs
    if (isFunctionHeld() && pot < NUM_CV_OUTS){
      cvChannel[pot] = (uint8_t)((cvChannel[pot] + 1) % NUM_CHANNELS);
      cvFocus = pot;
      Serial.print("CV"); Serial.print(pot + 1);
      Serial.print(" src=CH"); Serial.println(cvChannel[pot] + 1);
      return;
    }
    if (pot < NUM_CV_OUTS){
      resetCvOut(pot);
    } else if (pot == 5){
      resetPixiAll();
    }
    return;
  }
  if (activeMenu == 4 && pot == 3 && isKickChannel(selectedChannel)){
    // Kick machine page: Pot 4 button cycles random BPF through its intensity
    // and span settings and back to off. Re-seed so the new setting is heard
    // on the next pass instead of waiting for the next knob touch.
    uint8_t ch = selectedChannel;
    kickBpfRandom[ch] = (uint8_t)((kickBpfRandom[ch] + 1) % KICK_BPF_RANDOM_LEVELS);
    rerollKickBpf(ch);
    bpfRandomFocusEndMs = millis() + 1500;
    Serial.print("KICK BPF RND CH"); Serial.print(ch+1);
    Serial.print(" = "); Serial.println(kickBpfRandom[ch]);
    return;
  }
  if (activeMenu == 2){
    // Euclid page: Pot 1 button toggles euclid on/off
    if (pot == 0){
      euclidEnabled[selectedChannel] = !euclidEnabled[selectedChannel];
      if (euclidEnabled[selectedChannel]) updateEuclid(selectedChannel);
      Serial.print("EUCLID CH"); Serial.print(selectedChannel+1);
      Serial.println(euclidEnabled[selectedChannel] ? " ON" : " OFF");
    }
  } else if (activeMenu == 1){
    // Notes page generative controls
    if (pot == 0){
      // Toggle Generative Mode: swap euclidScaleMode between 0 and lastScaleMode
      uint8_t ch = selectedChannel;
      if (euclidScaleMode[ch] == 0){
        if (lastScaleMode[ch] == 0) lastScaleMode[ch] = 1; // safety: fall back to Major
        euclidScaleMode[ch] = lastScaleMode[ch];
        // First-time helper: if the user has no rhythm set on this channel
        // (no manual steps on any enabled page and Euclid off), enable every
        // enabled step so they hear something immediately. Otherwise respect
        // their existing pattern.
        if (!euclidEnabled[ch]){
          bool anyActive = false;
          const uint16_t enabled = motifpages::enabledSteps(numPages[ch]);
          for (uint16_t s = 0; s < enabled; s++){
            if (steps[ch][s]){ anyActive = true; break; }
          }
          if (!anyActive){
            for (uint16_t s = 0; s < enabled; s++){
              steps[ch][s] = true;
            }
          }
        }
        randomizeEuclidMelody(ch);
        Serial.print("GEN CH"); Serial.print(ch+1); Serial.println(" ON");
      } else {
        lastScaleMode[ch] = euclidScaleMode[ch];
        euclidScaleMode[ch] = 0;
        randomizeEuclidMelody(ch); // clears per-step pitches back to default
        Serial.print("GEN CH"); Serial.print(ch+1); Serial.println(" OFF");
      }
    } else if (pot == 1){
      // Regenerate notes using current settings
      randomizeEuclidMelody(selectedChannel);
      Serial.print("REGEN CH"); Serial.println(selectedChannel+1);
    } else if (pot == 2){
      if (isKickChannel(selectedChannel)){
        uint8_t ch = selectedChannel;
        euclidScaleMode[ch] = (uint8_t)((euclidScaleMode[ch] + 1) % 7);
        if (euclidScaleMode[ch]) lastScaleMode[ch] = euclidScaleMode[ch];
        Serial.print("KICK SCALE="); Serial.println(euclidScaleMode[ch]);
        return;
      }
      // Pot 3 button: mutate. Holding keeps evolving the pattern; holding
      // Function as well makes the burst an audition that reverts on release.
      mutateRevertOnRelease = isFunctionHeld();
      if (mutateRevertOnRelease) captureChannel(mutateSnap, selectedChannel);
      mutateHeld = true;
      mutateNextRepeatMs = millis() + MUTATE_REPEAT_DELAY_MS;
      mutatePattern(selectedChannel);
    } else if (pot == 3){
      if (isKickChannel(selectedChannel)){
        uint8_t ch = selectedChannel;
        kickMenu1ReverbSelected[ch] = !kickMenu1ReverbSelected[ch];
        if (kickMenu1ReverbSelected[ch]) kickPerformance.setInternalOnlyReverb();
        Serial.println(kickMenu1ReverbSelected[ch] ? "KICK KNOB4=REVERB" : "KICK KNOB4=PUMP");
        return;
      }
      // Pot 4 button: random slide on/off. Switching on re-rolls which notes
      // slide, the way the trigger machines re-seed, so each toggle gives a
      // new pattern. Pot 4's turn sets how many notes are caught.
      uint8_t ch = selectedChannel;
      randomSlideEnabled[ch] = !randomSlideEnabled[ch];
      if (randomSlideEnabled[ch]) rerollSlides(ch);
      else {
        const uint16_t enabled = motifpages::enabledSteps(numPages[ch]);
        for (uint16_t s = 0; s < enabled; s++) stepSlide[ch][s] = false;
      }
      Serial.print("RND SLIDE CH"); Serial.print(ch+1);
      Serial.print(randomSlideEnabled[ch] ? " ON " : " OFF ");
      Serial.print(randomSlideProb[ch]); Serial.println("%");
    } else if (pot == 4){
      // Pot 5 button: toggle random gate length for this channel. When on,
      // every note that uses the channel default gate gets a random length
      // across the full 1/32..1 range. On a kick channel: TMOD off.
      uint8_t ch = selectedChannel;
      if (isKickChannel(ch)){
        kickTailMod[ch] = 0;
        Serial.println("KICK TMOD=0 (off)");
        return;
      }
      randomGateEnabled[ch] = !randomGateEnabled[ch];
      Serial.print("RND GATE CH"); Serial.print(ch+1);
      Serial.println(randomGateEnabled[ch] ? " ON" : " OFF");
    } else if (pot == 5){
      // Pot 6 button: toggle random velocity for this channel. When on, every
      // note that uses the channel default velocity is jittered +/-27.
      uint8_t ch = selectedChannel;
      randomVelEnabled[ch] = !randomVelEnabled[ch];
      // Re-roll on every switch-on, so toggling gives a new shape rather than
      // the one from last time.
      if (randomVelEnabled[ch]) rollBakedVelocity(ch);
      Serial.print("RND VEL CH"); Serial.print(ch+1);
      Serial.println(randomVelEnabled[ch] ? " ON" : " OFF");
    }
  }
}

// --- POT ROTATION HANDLER: Context-dependent parameter control -------
void SimpleSequencer::handlePotRotation(uint8_t pot, int ticks){
  // Per-menu, per-pot sensitivity divisors (1 = native, higher = slower).
  // Notes page: pot 4 (slide%) stays at native speed; everything else dampened.
  // Euclid page: pulses=fast(3), offset=fast(3), scale=slow(5), velocity=med(3), gate=med(3).
  static const uint8_t divNotes[6]       = {3, 12, 3, 1, 3, 3};
  static const uint8_t divEuclid[6]      = {3, 3, 5, 3, 3, 1}; // pot 6 = slide%, native sensitivity
  static const uint8_t divTrigMachine[6] = {1, 4, 2, 3, 3, 1}; // machine select/fill toggle respond one detent at a time
  static const uint8_t divAnalog[6]      = {2, 2, 2, 2, 2, 2}; // CV outs: uniform, ~0.05V per detent
  static const uint8_t divDefault[6]     = {3, 12, 3, 3, 3, 3};
  static int potAcc[6] = {0,0,0,0,0,0};
  static uint8_t lastMenu = 0;
  static bool lastKickPage = false;
  bool specialPage = kickCCPage() || kickFxPage() || kickMixPage() || acidCompPage() ||
                     gestaltRadsPage() || gestaltPumpPage();
  if (lastMenu != activeMenu || lastKickPage != specialPage){
    for (uint8_t i = 0; i < 6; i++) potAcc[i] = 0;
    lastMenu = activeMenu;
    lastKickPage = specialPage;
  }
  const uint8_t* divTable = divDefault;
  // A KICK channel's Menu 1 pots 2, 3 and 5 are plain 0..127 kick controls,
  // not a scale picker, so pot 2 drops SCALE's heavy damping.
  static const uint8_t divKickNotes[6] = {3, 3, 3, 1, 3, 3};
  if (activeMenu == 1) divTable = isKickChannel(selectedChannel) ? divKickNotes : divNotes;
  else if (activeMenu == 2) divTable = divEuclid;
  else if (activeMenu == 4) divTable = divTrigMachine;
  else if (activeMenu == 6) divTable = divAnalog;
  // GESTALT: TABLE one table per detent (the acceleration covers 513 of
  // them), 0..127 knobs as the synth pages, FAMILY slower.
  static const uint8_t divGestaltRads[6] = {1, 2, 2, 2, 4, 1};
  if (gestaltRadsPage()) divTable = divGestaltRads;
  else if (gestaltPumpPage()) divTable = divAnalog;
  int dv = (pot < 6 && divTable[pot] > 0) ? (int)divTable[pot] : 1;
  potAcc[pot] += ticks;
  int forward = potAcc[pot] / dv;
  potAcc[pot] -= forward * dv;
  if (forward == 0) return;
  ticks = forward;

  if (kickCCPage() || kickFxPage() || kickMixPage()) return; // Relative endless-pot input belongs to the kick components.

  // Track which pot was last actually rotated so screen 2 can focus on it.
  lastTouchedPot  = (int8_t)pot;
  lastPotTouchMs  = millis();
  if(gestaltRadsPage() || gestaltPumpPage()){adjustGestalt(pot,ticks);return;}
  if(acidCompPage()){
    if(pot==0){
      acidCompAmount[selectedChannel]=constrain(int(acidCompAmount[selectedChannel])+ticks,0,127);
      const uint8_t value=acidCompAmount[selectedChannel];
      for(uint8_t c=0;c<NUM_CHANNELS;++c){acidCompAmount[c]=value;if(synthMachine(c))sendAcidCC(c,softsynth::ACID_COMP_AMOUNT,value);}
    }else if(pot==1){
      acidOutputLevel[selectedChannel]=constrain(int(acidOutputLevel[selectedChannel])+ticks,0,127);
      const uint8_t value=acidOutputLevel[selectedChannel];
      for(uint8_t c=0;c<NUM_CHANNELS;++c){acidOutputLevel[c]=value;if(synthMachine(c))sendAcidCC(c,softsynth::ACID_OUTPUT_LEVEL,value);}
    }else if(pot==2){
      microTimeUi[TG_ACID]=(uint8_t)constrain(int(microTimeUi[TG_ACID])+ticks,0,127);
    }
    return;
  }
  if(activeMenu==6 && synthMachine(selectedChannel)){
    const bool hoover=audioMachine[selectedChannel]==AM_HOOVER;
    const bool screech=audioMachine[selectedChannel]==AM_SCREECH;
    uint8_t *params=screech?screechParam[selectedChannel]:hoover?hooverParam[selectedChannel]:acidParam[selectedChannel];
    if(screech && isFunctionHeld() && pot==5){
      screechLevel[selectedChannel]=constrain(int(screechLevel[selectedChannel])+ticks,0,127);
      sendAcidCC(selectedChannel,96,screechLevel[selectedChannel]);
    }else if(!hoover && isFunctionHeld() && pot==5){
      acidLevel[selectedChannel]=constrain(int(acidLevel[selectedChannel])+ticks,0,127);
      sendAcidCC(selectedChannel,28,acidLevel[selectedChannel]);
    }else if(hoover && isFunctionHeld() && (pot==3 || pot==5)){
      uint8_t &value=pot==3?hooverMix[selectedChannel]:hooverLevel[selectedChannel];
      value=constrain(int(value)+ticks,0,127);sendAcidCC(selectedChannel,pot==3?77:78,value);
    }else{
      params[pot]=constrain(int(params[pot])+ticks,0,127);
      sendAcidCC(selectedChannel,(screech?90:hoover?70:20)+pot,params[pot]);
    }
    return;
  }
  if(activeMenu==2 && synthMachine(selectedChannel)){
    uint8_t &value=synthFx[selectedChannel][pot];
    value=constrain(int(value)+ticks,0,127);
    sendAcidCC(selectedChannel,softsynth::FX_BASE+pot,value);
    return;
  }


  // Grabbing a knob takes its parameter back from a running loop, so a
  // modulation can always be escaped by the control that recorded it.
  if (activeMenu == 1 && !isFunctionHeld()){
    releaseNotesLaneForPot(selectedChannel, pot);
  }

  // --- GLOBAL MODIFIER: Function + Pot 2 = BPM (anywhere except the Analog
  // menu, where FN + pots is the CV mode/param editor). Pot 1 gave this up so
  // it can snap back like the other unmodified knobs. ---
  if (pot == 1 && isFunctionHeld() && activeMenu != 6){
    int newBpm = (int)bpm + ticks;
    if (newBpm < 20) newBpm = 20;
    if (newBpm > 300) newBpm = 300;
    bpm = (uint32_t)newBpm;
    if (isRunning && !externalMidiClockActive && midiTimerRunning){
      float eff = (float)bpm * rateCurrent;
      if (eff < 1.0f) eff = 1.0f;
      uint32_t interval = (uint32_t)(2500000.0f / eff);
      midiClockTimer.update(interval);
    }
    bpmFocusEndMs = millis() + 1500;
    Serial.print("BPM="); Serial.println(bpm);
    return;
  }

  // --- GLOBAL MODIFIER: Function + Pot 3 (encoder 3) = melody contour bias ---
  // Clockwise -> ascending bias, anti-clockwise -> descending. Applied on the
  // next pattern generation. Shown as an arrow on the Menu 1 screen 2.
  // Function + pot 5 switches TMOD off on a kick channel.
  if (pot == 4 && isFunctionHeld() && activeMenu == 1 && isKickChannel(selectedChannel)){
    kickTailMod[selectedChannel] = 0;
    Serial.println("KICK TMOD=0 (off)");
    return;
  }
  // Not on a kick's Menu 1: there pot 3 is SWEEP, and Function + SWEEP
  // records its motion lane.
  if (pot == 2 && isFunctionHeld() && activeMenu != 6 &&
      !(activeMenu == 1 && isKickChannel(selectedChannel))){
    int v = (int)contourBias[selectedChannel] + ticks * 8; // ~8% per detent
    if (v < -100) v = -100;
    if (v > 100)  v = 100;
    contourBias[selectedChannel] = (int8_t)v;
    Serial.print("CONTOUR CH"); Serial.print(selectedChannel+1);
    Serial.print("="); Serial.println(contourBias[selectedChannel]);
    return;
  }

  // --- GLOBAL MODIFIER: Channel-held + Pot 1 = per-channel MIDI Out channel ---
  if (pot == 0 && heldChannel >= 0 && heldChannel < (int)NUM_CHANNELS){
    const uint8_t ch=(uint8_t)heldChannel;
    // Row 5's synth voice is fixed to the Acid Seed's MIDI 12 lane.
    if(ch==4&&synthMachine(ch)){
      Serial.print("CH5 synth voice locked to MIDI ");Serial.println(outputMidiChannel(ch)+1);
      return;
    }
    // Release the sounding note on the old channel before moving.
    if(lastNotePlaying[ch]<128){midiSendNoteOff(outputMidiChannel(ch),lastNotePlaying[ch],0);lastNotePlaying[ch]=255;noteOffTick[ch]=0;}
    if(synthMachine(ch)){
      // Acid Seed synth voices only listen on MIDI 13/14; skip a lane that
      // another synth row already owns.
      int direction=ticks>0?1:-1,remaining=abs(ticks);
      uint8_t candidate=synthMidiChannel[ch];
      while(remaining--){
        for(uint8_t tries=0;tries<16;++tries){
          int next=(int)candidate+direction;
          if(next<softsynth::USER_CHANNEL_FIRST)next=softsynth::USER_CHANNEL_LAST;
          if(next>softsynth::USER_CHANNEL_LAST)next=softsynth::USER_CHANNEL_FIRST;
          candidate=(uint8_t)next;
          if(!synthMidiChannelInUse(candidate,ch))break;
        }
      }
      synthMidiChannel[ch]=candidate;
      syncAudioMachine(ch);
    }else{
      // Any MIDI channel 1-16 on any row, as in v1.4.0. Row 4 must be on
      // MIDI 15 to play the Kick Seed (the default).
      int v=(int)midiChannel[ch]+ticks;
      if(v<0)v=0;
      if(v>15)v=15;
      midiChannel[ch]=(uint8_t)v;
    }
    Serial.print("CH"); Serial.print(heldChannel+1);
    Serial.print(" MIDI_OUT="); Serial.println(outputMidiChannel(ch)+1);
    return;
  }

  // --- GLOBAL MODIFIER: Channel-held + Pot 2 = per-channel root NOTE ---
  // Lets the user edit the channel's note in any menu (notably the drum
  // machine view) without leaving machine controls behind.
  if (pot == 1 && heldChannel >= 0 && heldChannel < (int)NUM_CHANNELS){
    int oldRoot = (int)channelPitch[heldChannel];
    int p = oldRoot + ticks;
    p = constrain(p, 0, 127);
    int delta = p - oldRoot;
    channelPitch[heldChannel] = (uint8_t)p;
    if (delta != 0) transposeChannelNotes(heldChannel, delta);
    Serial.print("CH"); Serial.print(heldChannel+1);
    Serial.print(" NOTE="); Serial.println(channelPitch[heldChannel]);
    return;
  }


  if (activeMenu == 1){
    uint8_t ch = selectedChannel;

    // --- P-LOCKS: holding a step re-targets the pots at that single step ---
    // While a step button is held, the per-step override arrays are edited
    // instead of the channel-wide values, so you can pin a fixed note, gate,
    // slide or velocity on one step. These overrides are wiped when the
    // channel is regenerated (randomizeEuclidMelody) so the step "re-joins".
    if (heldStep >= 0 && heldStep < (int8_t)NUM_STEPS){
      uint16_t eI = editIdx(ch, (uint8_t)heldStep);
      bool edited = true;
      switch (pot){
        case 0: { // Note (pitch) for this step
          int cur = (pitch[ch][eI] == 255) ? (int)channelPitch[ch] : (int)pitch[ch][eI];
          pitch[ch][eI] = (uint8_t)constrain(cur + ticks, 0, 127);
          Serial.print("PLOCK note s"); Serial.print(heldStep+1);
          Serial.print("="); Serial.println(pitch[ch][eI]);
          break;
        }
        case 3: { // Slide on/off for this step (direction sets state)
          if (isKickChannel(ch)){
            KickPerformance::Parameter p = kickMenu1ReverbSelected[ch]
              ? KickPerformance::REVERB : KickPerformance::PUMP;
            kickPerformance.setParameterValue(p,
              (uint8_t)constrain((int)kickPerformance.parameterValue(p) + ticks, 0, 127));
            edited = false;
            break;
          }
          stepSlide[ch][eI] = (ticks > 0);
          Serial.print("PLOCK slide s"); Serial.print(heldStep+1);
          Serial.println(stepSlide[ch][eI] ? "=ON" : "=OFF");
          break;
        }
        case 4: { // Gate length for this step (a kick channel has no gate)
          if (isKickChannel(ch)){ edited = false; break; }
          int cur = (noteLen[ch][eI] == 255) ? (int)noteLenIdx[ch] : (int)noteLen[ch][eI];
          noteLen[ch][eI] = (uint8_t)constrain(cur + ticks, 0, (int)NOTE_LEN_COUNT - 1);
          Serial.print("PLOCK gate s"); Serial.print(heldStep+1);
          Serial.print("="); Serial.println(noteLen[ch][eI]);
          break;
        }
        case 5: { // Velocity for this step
          int cur = (stepVelocity[ch][eI] == 255) ? (int)channelVelocity[ch] : (int)stepVelocity[ch][eI];
          stepVelocity[ch][eI] = (uint8_t)constrain(cur + ticks, 0, 127);
          Serial.print("PLOCK vel s"); Serial.print(heldStep+1);
          Serial.print("="); Serial.println(stepVelocity[ch][eI]);
          break;
        }
        default: edited = false; break; // scale/spread have no per-step meaning
      }
      if (edited){
        // Activate the held step so the p-lock is audible, and cancel the
        // on-release toggle so tweaking never flips the step off.
        steps[ch][eI] = true;
        if (euclidEnabled[ch]) euclidPattern[ch][eI] = true;
        pendingToggle[heldStep] = false;
      }
      return;
    }

    switch (pot){
      case 0: { // Pot 1: Root note — TRANSPOSE existing per-step notes (no regenerate)
        int oldRoot = (int)channelPitch[ch];
        int p = oldRoot + ticks;
        p = constrain(p, 0, 127);
        int delta = p - oldRoot;
        channelPitch[ch] = (uint8_t)p;
        if (delta != 0) transposeChannelNotes(ch, delta);
        Serial.print("ROOT="); Serial.println(channelPitch[ch]);
        break;
      }
      case 1: { // Pot 2: Scale selection — store only (next regenerate applies it)
        if (isKickChannel(ch)){
          // Kick channel: BPF MIX (CC75), the level of the Seed's resonant
          // bank after the distortion: 0 = off, 64 = 4x (default), 127 = 8x.
          // The knob was HARM (CC64), which was removed.
          kickBpfMix[ch] = (uint8_t)constrain((int)kickBpfMix[ch] + ticks * 2, 0, 127);
          Serial.print("KICK BPF MIX="); Serial.println(kickBpfMix[ch]);
          break;
        }
        int mode = (int)euclidScaleMode[ch];
        if (mode <= 0) mode = 1;
        mode += ticks;
        const int N = 6;
        mode = ((mode - 1) % N + N) % N + 1;
        euclidScaleMode[ch] = (uint8_t)mode;
        lastScaleMode[ch]   = (uint8_t)mode;
        Serial.print("SCALE="); Serial.println(mode);
        break;
      }
      case 2: { // Pot 3: Octave spread 0..60 semitones — store only (next regenerate applies it)
        if (isKickChannel(ch)){
          octaveSpread[ch] = (uint8_t)constrain((int)octaveSpread[ch] + ticks, 0, 60);
          kickNoteSpread[ch] = (uint8_t)((octaveSpread[ch] * 5u + 30u) / 60u);
          regenerateMachinePattern(ch);
          Serial.print("KICK SPREAD="); Serial.println(octaveSpread[ch]);
          break;
        }
        octaveSpread[ch] = (uint8_t)constrain(
          (int)octaveSpread[ch] + ticks, 0, 60);
        Serial.print("SPRD="); Serial.println(octaveSpread[ch]);
        break;
      }
      case 3: { // Pot 4: how many notes random slide catches. Its button is
                // the on/off, so turning this while off only stores the value.
        if (isKickChannel(ch)){
          KickPerformance::Parameter p = kickMenu1ReverbSelected[ch]
            ? KickPerformance::REVERB : KickPerformance::PUMP;
          uint8_t value = (uint8_t)constrain((int)kickPerformance.parameterValue(p) + ticks, 0, 127);
          kickPerformance.setParameterValue(p, value);
          Serial.print(kickMenu1ReverbSelected[ch] ? "KICK REVERB=" : "KICK PUMP=");
          Serial.println(value);
          break;
        }
        randomSlideProb[ch] = (uint8_t)constrain(
          (int)randomSlideProb[ch] + ticks, 0, 100);
        if (randomSlideEnabled[ch]) rerollSlides(ch);
        Serial.print("SLIDE%="); Serial.println(randomSlideProb[ch]);
        break;
      }
      case 4: { // Pot 5: Gate length (per-channel)
        if (isKickChannel(ch)){
          // Rate only; velocity/TUNE supplies signed modulation depth.
          kickTailMod[ch] = (uint8_t)constrain((int)kickTailMod[ch] + ticks, 0, 127);
          Serial.print("KICK TMOD="); Serial.println(kickTailMod[ch]);
          break;
        }
        int prev = noteLenIdx[ch];
        noteLenIdx[ch] = (uint8_t)constrain(prev + ticks, 0, (int)NOTE_LEN_COUNT - 1);
        // Generative mode gives every step a concrete gate, so the channel
        // value is never consulted at play time. Nudge the steps by the same
        // delta rather than flattening them, which used to wipe p-locks.
        int applied = (int)noteLenIdx[ch] - prev;
        // Every enabled page: generation writes them all.
        if (applied != 0 && euclidScaleMode[ch] != 0){
          const uint16_t enabled = motifpages::enabledSteps(numPages[ch]);
          for (uint16_t s = 0; s < enabled; s++){
            if (noteLen[ch][s] == 255) continue;
            noteLen[ch][s] = (uint8_t)constrain(
              (int)noteLen[ch][s] + applied, 0, (int)NOTE_LEN_COUNT - 1);
          }
        }
        Serial.print("GATE CH"); Serial.print(ch+1);
        Serial.print("="); Serial.println(noteLenIdx[ch]);
        break;
      }
      case 5: { // Pot 6: Base velocity 0..127
        int prev = (int)channelVelocity[ch];
        channelVelocity[ch] = (uint8_t)constrain(prev + ticks, 0, 127);
        // Same problem as gate: randomizeEuclidMelody() stamps a concrete
        // velocity on every step, so triggerChannel() never falls back to the
        // channel value and this pot did nothing at all with a scale active.
        // Offsetting keeps the generated spread and any deliberate p-locks.
        int applied = (int)channelVelocity[ch] - prev;
        if (applied != 0 && euclidScaleMode[ch] != 0){
          const uint16_t enabled = motifpages::enabledSteps(numPages[ch]);
          for (uint16_t s = 0; s < enabled; s++){
            if (stepVelocity[ch][s] == 255) continue;
            stepVelocity[ch][s] = (uint8_t)constrain(
              (int)stepVelocity[ch][s] + applied, 0, 127);
          }
        }
        Serial.print("VEL="); Serial.println(channelVelocity[ch]);
        break;
      }
    }
    return;
  }

  // --- Menu 4: Trigger Machines page ---
  if (activeMenu == 4){
    uint8_t ch = selectedChannel;
    switch (pot){
      case 0: { // Pot 1: machine type cycle
        int v = (int)trigMachine[ch] + ticks;
        const int N = (int)TM_COUNT;
        v = ((v % N) + N) % N;
        const uint8_t oldRoute=outputMidiChannel(ch);
        const uint8_t oldNote=lastNotePlaying[ch];
        bool enteringKick = v == TM_KICK && trigMachine[ch] != TM_KICK;
        trigMachine[ch] = (uint8_t)v;
        if(enteringKick){ channelVelocity[ch]=64; kickTailMod[ch]=0; }
        const uint8_t newRoute=outputMidiChannel(ch);
        if(oldRoute!=newRoute&&oldNote<128){
          midiSendNoteOff(oldRoute,oldNote,0);
          lastNotePlaying[ch]=255;noteOffTick[ch]=0;ratchetIntervalTicks[ch]=0;
        }
        // Newly-selected machines start at their skeleton (density 0) with a
        // fresh accumulation, so you always dial extras up from nothing.
        trigDensity[ch] = 0;
        machineExtraCount[ch] = 0;
        if (trigMachine[ch] == TM_EUCLID) updateEuclid(ch);
        regenerateMachinePattern(ch);
        Serial.print("MACHINE CH"); Serial.print(ch+1);
        Serial.print(" = "); Serial.println(trigMachine[ch]);
        break;
      }
      case 1: { // Pot 2: density — incremental extras (0..machine pool size)
        int maxV = machinePoolMax(trigMachine[ch]);
        if (maxV < 1) maxV = 1; // EUCLID/OFF have no pool
        trigDensity[ch] = (uint8_t)constrain((int)trigDensity[ch] + ticks, 0, maxV);
        regenerateMachinePattern(ch);
        Serial.print("DENSITY="); Serial.println(trigDensity[ch]);
        break;
      }
      case 2: { // Pot 3: shift
        int v = (int)trigShift[ch] + ticks;
        v = ((v % NUM_STEPS) + NUM_STEPS) % NUM_STEPS;
        trigShift[ch] = (uint8_t)v;
        regenerateMachinePattern(ch);
        Serial.print("SHIFT="); Serial.println(trigShift[ch]);
        break;
      }
      // Pots 4-6: per-machine extras. Currently only KICK uses them.
      case 3: { // Pot 4: kick note spread (0..5 semitones)
        if (trigMachine[ch] == TM_KICK){
          kickNoteSpread[ch] = (uint8_t)constrain((int)kickNoteSpread[ch] + ticks, 0, 5);
          octaveSpread[ch] = (uint8_t)(kickNoteSpread[ch] * 12u);
          regenerateMachinePattern(ch);
          Serial.print("KICK SPR="); Serial.println(kickNoteSpread[ch]);
        }
        break;
      }
      case 4: { // Pot 5: kick ratchet probability (0..100 %)
        if (trigMachine[ch] == TM_KICK){
          kickRatchetProb[ch] = (uint8_t)constrain((int)kickRatchetProb[ch] + ticks, 0, 100);
          regenerateMachinePattern(ch);
          Serial.print("KICK RCH%="); Serial.println(kickRatchetProb[ch]);
        }
        break;
      }
      case 5: { // Pot 6: kick "extras as fill" toggle
        if (trigMachine[ch] == TM_KICK){
          int v = (int)kickExtrasAreFills[ch] + ticks;
          if (v < 0) v = 0;
          if (v > 1) v = 1;
          if ((uint8_t)v != kickExtrasAreFills[ch]){
            kickExtrasAreFills[ch] = (uint8_t)v;
            Serial.print("KICK FILL=");
            Serial.println(kickExtrasAreFills[ch] ? "ON" : "OFF");
          }
        }
        break;
      }
      default: break;
    }
    return;
  }

  // --- Menu 2: Analog CV outputs ------------------------------------
  // Plain rotate on pot N: set out N's level (fixed V / gate-trig high / LFO amp).
  // FN + rotate pot N: cycle out N's mode (FIX/GATE/LFO/TRIG) + open its submenu.
  // FN held with submenu open: pots 3-6 edit the focused out's mode parameters.
  if (activeMenu == 6){
    if (isFunctionHeld()){
      if (pot < NUM_CV_OUTS){
        cvFocus = pot;
        cvSubmenu = true;
        int m = (int)cvMode[pot] + (ticks > 0 ? 1 : -1); // one mode per gesture
        m = ((m % (int)CV_MODE_COUNT) + (int)CV_MODE_COUNT) % (int)CV_MODE_COUNT;
        cvMode[pot] = (uint8_t)m;
        cvLastCode[pot] = 0xFFFF; // force a DAC rewrite in the new mode
        Serial.print("CV"); Serial.print(pot + 1);
        Serial.print(" mode="); Serial.println(CV_MODE_NAMES[cvMode[pot]]);
      } else if (cvSubmenu){
        uint8_t o = cvFocus;
        switch (pot){
          case 2: // Pot 3: level (volts for FIX, high level for GATE/TRIG, LFO amplitude)
            setCvOut(o, cvVolts[o] + (float)ticks * 0.1f);
            Serial.print("CV"); Serial.print(o + 1);
            Serial.print(" LVL="); Serial.print(cvVolts[o], 2); Serial.println("V");
            break;
          case 3: // Pot 4: LFO shape, or TRIG pulse length
            if (cvMode[o] == CV_LFO){
              int s = ((int)lfoShape[o] + (ticks > 0 ? 1 : -1) + 3) % 3;
              lfoShape[o] = (uint8_t)s;
              Serial.print("CV"); Serial.print(o + 1);
              Serial.print(" SHAPE="); Serial.println(LFO_SHAPE_NAMES[lfoShape[o]]);
            } else if (cvMode[o] == CV_TRIG){
              int L = (int)trigLenMs[o] + ticks;
              trigLenMs[o] = (uint16_t)constrain(L, 1, 200);
              Serial.print("CV"); Serial.print(o + 1);
              Serial.print(" TRIGLEN="); Serial.print(trigLenMs[o]); Serial.println("ms");
            }
            break;
          case 4: // Pot 5: LFO rate (BPM division when synced, ms when free)
            if (cvMode[o] == CV_LFO){
              if (lfoSyncBpm[o]){
                int d = (int)lfoDivIdx[o] + (ticks > 0 ? 1 : -1);
                lfoDivIdx[o] = (uint8_t)constrain(d, 0, (int)LFO_DIV_COUNT - 1);
                Serial.print("CV"); Serial.print(o + 1);
                Serial.print(" RATE="); Serial.println(LFO_DIV_NAMES[lfoDivIdx[o]]);
              } else {
                int step = (lfoPeriodMs[o] >= 1000) ? 100 : 10;
                int p = (int)lfoPeriodMs[o] + ticks * step;
                lfoPeriodMs[o] = (uint16_t)constrain(p, 20, 5000);
                Serial.print("CV"); Serial.print(o + 1);
                Serial.print(" RATE="); Serial.print(lfoPeriodMs[o]); Serial.println("ms");
              }
            }
            break;
          case 5: // Pot 6: LFO rate mode (cw = BPM-synced, ccw = free ms)
            if (cvMode[o] == CV_LFO){
              lfoSyncBpm[o] = (ticks > 0);
              Serial.print("CV"); Serial.print(o + 1);
              Serial.print(" SYNC="); Serial.println(lfoSyncBpm[o] ? "BPM" : "MS");
            }
            break;
          default: break;
        }
      }
      return;
    }
    if (pot < NUM_CV_OUTS){
      setCvOut(pot, cvVolts[pot] + (float)ticks * 0.1f);
      Serial.print("CV"); Serial.print(pot + 1);
      Serial.print("="); Serial.print(cvVolts[pot], 2); Serial.println("V");
    }
    return;
  }

  if (activeMenu != 2) return;  // Other menus: only Euclid handles rotation

  // Euclid page controls (reorganized: P1=pulses, P2=offset, P3=scale, P4=vel, P5=gate)
  switch (pot){
    case 0:  // Pot 1: pulses (number of triggers)
      pulses[selectedChannel] = (uint8_t)constrain(
        (int)pulses[selectedChannel] + ticks, 0, NUM_STEPS);
      updateEuclid(selectedChannel);
      Serial.print("PULSES="); Serial.println(pulses[selectedChannel]);
      break;

    case 1:  // Pot 2: offset
      euclidOffset[selectedChannel] =
        (euclidOffset[selectedChannel] + ticks + NUM_STEPS) % NUM_STEPS;
      updateEuclid(selectedChannel);
      Serial.print("OFFSET="); Serial.println(euclidOffset[selectedChannel]);
      break;

    case 2: { // Pot 3: cycle scale mode (0=OFF .. 6=Atonal, 7 modes)
      int m = (int)euclidScaleMode[selectedChannel] + ticks;
      const int N = 7;
      m = ((m % N) + N) % N;
      euclidScaleMode[selectedChannel] = (uint8_t)m;
      if (euclidEnabled[selectedChannel] && !isKickChannel(selectedChannel))
        randomizeEuclidMelody(selectedChannel);
      Serial.print("SCALE="); Serial.println(euclidScaleMode[selectedChannel]);
      break;
    }

    case 3:  // Pot 4: velocity
      channelVelocity[selectedChannel] = (uint8_t)constrain(
        (int)channelVelocity[selectedChannel] + ticks, 0, 127);
      Serial.print("VEL="); Serial.println(channelVelocity[selectedChannel]);
      break;

    case 4:  // Pot 5: gate length (per-channel)
      noteLenIdx[selectedChannel] = (uint8_t)constrain(
        (int)noteLenIdx[selectedChannel] + ticks, 0, (int)NOTE_LEN_COUNT - 1);
      Serial.print("GATE CH"); Serial.print(selectedChannel + 1);
      Serial.print("="); Serial.println(noteLenIdx[selectedChannel]);
      break;

    case 5: { // Pot 6: slide probability — re-rolls slides immediately (mirrors Menu 1)
      randomSlideProb[selectedChannel] = (uint8_t)constrain(
        (int)randomSlideProb[selectedChannel] + ticks, 0, 100);
      rerollSlides(selectedChannel);
      Serial.print("SLIDE%="); Serial.println(randomSlideProb[selectedChannel]);
      break;
    }
  }
}

// v11 images end at savedNumSteps; everything before it keeps its offsets in
// every version, so v11/v12/v13 all load the sequencer block field by field.
// The appended kick block changed shape in v13 (performance gained REVERB, the
// mix page lost its reverb flag), so it is only trusted under the v13
// signature — exactly how v12 already refused to read a v11 tail.
static const uint32_t SAVE_MAGIC_V11 = 13572477;
static const uint32_t SAVE_MAGIC_V12 = 13572478;
static const uint32_t SAVE_MAGIC_V13 = 13572479;
// v14 (v1.3.0) appends the tail fine controls and the per-channel kick sweep
// time / tail mod after the v13 image, which therefore still loads as-is.
// v15 adds WAVE and redefines TAIL MOD as a 0..127 wobble intensity, so a v14
// image's tail mod (then a centre-64 sweep) is not carried over.
static const uint32_t SAVE_MAGIC_V14 = 13572480;
static const uint32_t SAVE_MAGIC_V15 = 13572481;
// v16: the mix page's Tube gain slot became TAIL ATTACK, so an older image's
// value there is not carried over (it would be a ~26 ms attack out of nowhere).
static const uint32_t SAVE_MAGIC_V16 = 13572482;
// v17: the per-channel TAIL MOD slot holds CURVE and the mix page's TAIL
// ATTACK slot holds BELLY, both neutral at 64, so an older image's values
// there are not carried over (mostly 0: the snappiest curve, the tightest
// belly).
static const uint32_t SAVE_MAGIC_V17 = 13572483;
// v18 restores TMOD as rate; pre-v18 CURVE values reset to OFF.
static const uint32_t SAVE_MAGIC_V18 = 13572484;
static const uint32_t SAVE_MAGIC_V19 = 13572485;
static const uint32_t SAVE_MAGIC_V20 = 13572486;
static const uint32_t SAVE_MAGIC_V21 = 13572487;
static const uint32_t SAVE_MAGIC_V22 = 13572488;
static const uint32_t SAVE_MAGIC_V23 = 13572489;
static const uint32_t SAVE_MAGIC_V24 = 13572490;
static const uint32_t SAVE_MAGIC_V25 = 13572491;
// v26 appends signed KICK TIME / ACID TIME (64 = 0 ms) and the step-button
// mode. A v25 kick value meant 0..20 ms of advance and maps to its negative.
static const uint32_t SAVE_MAGIC_V26 = 13572492;
// v27 appends GESTALT: row 7's EXT RADS flag and the eight settings. Older
// images load with the mode off and the gestalt:: defaults.
static const uint32_t SAVE_MAGIC_V27 = 13572493;

void SimpleSequencer::saveState() {
  SaveData data;
  data.magicNumber = SAVE_MAGIC_V27;
  data.savedGestaltMode = gestaltMode ? 1 : 0;
  data.savedGestaltTableLo = (uint8_t)(gestaltTable & 0xFF);
  data.savedGestaltTableHi = (uint8_t)(gestaltTable >> 8);
  for (uint8_t i = 0; i < 7; i++) data.savedGestaltValue[i] = gestaltValue[i];
  data.savedKickPitch=kickPerformance.parameterValue(KickPerformance::PITCH);
  data.savedKickFx=kickPerformance.fxState();
  data.savedBpm = bpm;
  kickPerformance.saveTo(data.savedKickPerformance);
  data.savedKickErosion=kickPerformance.parameterValue(KickPerformance::EROSION);
  data.savedKickErosionFreq=kickPerformance.parameterValue(KickPerformance::EROSION_FREQ);
  data.savedKickBitcrush = kickPerformance.parameterValue(KickPerformance::BITCRUSH);
  kickMixer.saveTo(data.savedKickMixer);
  data.savedV14Reserved[0]=kickPerformance.parameterValue(KickPerformance::RAT);
  data.savedV14Reserved[1]=0; // v26 keeps KICK TIME in savedKickTime
  data.savedKickTime=kickMixer.microtiming();
  data.savedAcidTime=microTimeUi[TG_ACID];
  data.savedStepMode=stepKickMode?1:0;
  data.savedV14Reserved[2]=0;

  for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
    data.savedNoteLenIdx[c] = noteLenIdx[c];
    data.savedChannelPitch[c] = channelPitch[c];
    data.savedMuted[c] = muted[c];
    data.savedEuclidEnabled[c] = euclidEnabled[c];
    data.savedPulses[c] = pulses[c];
    data.savedEuclidOffset[c] = euclidOffset[c];
    data.savedEuclidScaleMode[c] = euclidScaleMode[c];

    for (uint16_t s = 0; s < TOTAL_STEPS; s++) {
      data.savedSteps[c][s] = steps[c][s];
      data.savedPitch[c][s] = pitch[c][s];
      data.savedNoteLen[c][s] = noteLen[c][s];
      data.savedFillStep[c][s] = fillState[c][s];
      data.savedStepRatchet[c][s] = stepRatchet[c][s];
      data.savedStepVelocity[c][s] = stepVelocity[c][s];
      data.savedStepSlide[c][s] = stepSlide[c][s] ? 1 : 0;
      data.savedMachineOverlay[c][s] = machineOverlay[c][s];
    }
    data.savedChannelVelocity[c] = channelVelocity[c];
    data.savedRandomSlideProb[c] = randomSlideProb[c];
    data.savedOctaveSpread[c]    = octaveSpread[c];
    data.savedMidiChannel[c]     = midiChannel[c];
    data.savedTrigMachine[c]     = trigMachine[c] | (audioMachine[c] ? (0x80 | (audioMachine[c]<<4)) : 0);
    data.savedTrigDensity[c]     = trigDensity[c];
    data.savedTrigShift[c]       = trigShift[c];
    data.savedKickNoteSpread[c]     = kickNoteSpread[c];
    data.savedKickRatchetProb[c]    = kickRatchetProb[c];
    data.savedKickExtrasAreFills[c] = kickExtrasAreFills[c];
    data.savedNumPages[c]           = numPages[c];
    data.savedNumSteps[c]           = numSteps[c];
    data.savedKickSweepTime[c]      = kickSweepTime[c];
    data.savedKickTailMod[c]        = kickTailMod[c];
    data.savedKickWave[c]           = 0x80 | (kickBpfMix[c] & 0x7F); // bit 7 marks a BPF MIX value
    data.savedAcidCompAmount[c]     = acidCompAmount[c];
    data.savedAcidCompEnabled[c]    = acidCompEnabled[c]?1:0;
    data.savedAcidOutputLevel[c]    = acidOutputLevel[c];
  }
  // Write to EEPROM
  EEPROM.put(0, data);
  if (kickCCPage() || kickFxPage() || kickMixPage()) return; // Keep the performance overview permanent.

  // Flash the OLED
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SH110X_WHITE);
  display.setCursor(24, 24);
  display.print("SAVED!");
  oledFlush(display);
  delay(600);
}

void SimpleSequencer::loadState() {
  SaveData data;
  EEPROM.get(0, data);
  const bool isV27=data.magicNumber==SAVE_MAGIC_V27;
  const bool isV26=isV27||data.magicNumber==SAVE_MAGIC_V26;
  const bool isV25=isV26||data.magicNumber==SAVE_MAGIC_V25;
  const bool isV24=isV25||data.magicNumber==SAVE_MAGIC_V24;
  const bool hasV23KickState=isV24||data.magicNumber==SAVE_MAGIC_V23;
  const bool hasV22KickState=hasV23KickState||data.magicNumber==SAVE_MAGIC_V22;
  const bool hasV21KickState=hasV22KickState||data.magicNumber==SAVE_MAGIC_V21;
  const bool hasV20KickState=hasV21KickState||data.magicNumber==SAVE_MAGIC_V20;
  const bool hasV19KickState=hasV20KickState||data.magicNumber==SAVE_MAGIC_V19;
  const bool hasAnySavedState=isV25||isV24||data.magicNumber==SAVE_MAGIC_V23||data.magicNumber==SAVE_MAGIC_V22||data.magicNumber==SAVE_MAGIC_V21||data.magicNumber==SAVE_MAGIC_V20||data.magicNumber==SAVE_MAGIC_V19||data.magicNumber==SAVE_MAGIC_V18||data.magicNumber==SAVE_MAGIC_V17||data.magicNumber==SAVE_MAGIC_V16||data.magicNumber==SAVE_MAGIC_V15||data.magicNumber==SAVE_MAGIC_V14||data.magicNumber==SAVE_MAGIC_V13||data.magicNumber==SAVE_MAGIC_V12||data.magicNumber==SAVE_MAGIC_V11;
  const bool hasKickMixState=isV25||isV24||data.magicNumber==SAVE_MAGIC_V23||data.magicNumber==SAVE_MAGIC_V22||data.magicNumber==SAVE_MAGIC_V21||data.magicNumber==SAVE_MAGIC_V20||data.magicNumber==SAVE_MAGIC_V19||data.magicNumber==SAVE_MAGIC_V18||data.magicNumber==SAVE_MAGIC_V17||data.magicNumber==SAVE_MAGIC_V16||data.magicNumber==SAVE_MAGIC_V15||data.magicNumber==SAVE_MAGIC_V14||data.magicNumber==SAVE_MAGIC_V13;
  const bool hasKickSweepState=hasV22KickState||data.magicNumber==SAVE_MAGIC_V21||data.magicNumber==SAVE_MAGIC_V20||data.magicNumber==SAVE_MAGIC_V19||data.magicNumber==SAVE_MAGIC_V18||data.magicNumber==SAVE_MAGIC_V17||data.magicNumber==SAVE_MAGIC_V16||data.magicNumber==SAVE_MAGIC_V15||data.magicNumber==SAVE_MAGIC_V14;

  if (hasAnySavedState) {
    bpm = data.savedBpm;

    for (uint8_t c = 0; c < NUM_CHANNELS; c++) {
      noteLenIdx[c] = data.savedNoteLenIdx[c];
      if (noteLenIdx[c] >= NOTE_LEN_COUNT) noteLenIdx[c] = NOTE_LEN_DEFAULT_IDX;
      channelPitch[c] = data.savedChannelPitch[c];
      muted[c] = data.savedMuted[c];
      euclidEnabled[c] = data.savedEuclidEnabled[c];
      pulses[c] = data.savedPulses[c];
      euclidOffset[c] = data.savedEuclidOffset[c];
      euclidScaleMode[c] = data.savedEuclidScaleMode[c];

      for (uint16_t s = 0; s < TOTAL_STEPS; s++) {
        steps[c][s] = data.savedSteps[c][s];
        pitch[c][s] = data.savedPitch[c][s];
        noteLen[c][s] = data.savedNoteLen[c][s];
        if (noteLen[c][s] != 255 && noteLen[c][s] >= NOTE_LEN_COUNT) noteLen[c][s] = 255;
        fillState[c][s] = data.savedFillStep[c][s];
        stepRatchet[c][s] = data.savedStepRatchet[c][s];
        stepVelocity[c][s] = data.savedStepVelocity[c][s];
        if (stepVelocity[c][s] != 255 && stepVelocity[c][s] > 127) stepVelocity[c][s] = 100;
        stepSlide[c][s] = (data.savedStepSlide[c][s] != 0);
        uint8_t ov = data.savedMachineOverlay[c][s];
        machineOverlay[c][s] = (ov <= 2) ? ov : 0;
      }
      channelVelocity[c] = data.savedChannelVelocity[c];
      if (channelVelocity[c] > 127) channelVelocity[c] = 100;
      randomSlideProb[c] = (data.savedRandomSlideProb[c] <= 100) ? data.savedRandomSlideProb[c] : 0;
      octaveSpread[c]    = (data.savedOctaveSpread[c] <= 60)     ? data.savedOctaveSpread[c]    : 0;
      midiChannel[c]     = (data.savedMidiChannel[c] < 16)       ? data.savedMidiChannel[c]     : c;
      // v22-compatible byte encoding: optional marker + audio bits, low bits pattern.
      uint8_t savedMachine=data.savedTrigMachine[c];
      uint8_t savedAudio=(savedMachine>>4)&3;
      bool packed=(savedMachine&0xc8)==0x80 && savedAudio>0 && savedAudio<AM_COUNT && (savedMachine&7)<TM_COUNT;
      audioMachine[c]=packed?savedAudio:AM_NONE;
      trigMachine[c]=packed?(savedMachine&7):(savedMachine<TM_COUNT?savedMachine:TM_OFF);
      acidCompAmount[c]=isV24&&data.savedAcidCompAmount[c]<=127?data.savedAcidCompAmount[c]:0;
      acidCompEnabled[c]=isV24&&data.savedAcidCompEnabled[c]!=0;
      acidOutputLevel[c]=isV25&&data.savedAcidOutputLevel[c]<=127?data.savedAcidOutputLevel[c]:127;
      // Earlier drafts stored ACID/HOOVER as pattern IDs and overwrote this channel.
      if((savedMachine==7 || savedMachine==8) && midiChannel[c]==13)midiChannel[c]=c;
      trigDensity[c]     = (data.savedTrigDensity[c] <= 100)     ? data.savedTrigDensity[c]     : 50;
      trigShift[c]       = (data.savedTrigShift[c] < NUM_STEPS)  ? data.savedTrigShift[c]       : 0;
      kickNoteSpread[c]     = (data.savedKickNoteSpread[c] <= 5)     ? data.savedKickNoteSpread[c]     : 0;
      kickRatchetProb[c]    = (data.savedKickRatchetProb[c] <= 100)  ? data.savedKickRatchetProb[c]    : 0;
      kickExtrasAreFills[c] = (data.savedKickExtrasAreFills[c] <= 1) ? data.savedKickExtrasAreFills[c] : 0;
      uint8_t np = data.savedNumPages[c];
      numPages[c] = (np >= 1 && np <= MAX_PAGES) ? np : 1;
      editPage[c] = 0;
      uint8_t ns = data.savedNumSteps[c];
      numSteps[c] = (ns >= 1 && ns <= NUM_STEPS) ? ns : NUM_STEPS;
      if (euclidScaleMode[c] > 0 && euclidScaleMode[c] <= 6) lastScaleMode[c] = euclidScaleMode[c];
      if (euclidEnabled[c]) updateEuclid(c);
      regenerateMachinePattern(c);
    }
    // Compressor and output level are shared by all Seed voices. If loading
    // an older per-track snapshot with different values, use the first active
    // synth lane and mirror it across every lane before routing MIDI.
    uint8_t sharedSource=0;
    while(sharedSource<NUM_CHANNELS&&!synthMachine(sharedSource))++sharedSource;
    if(sharedSource<NUM_CHANNELS){
      const uint8_t amount=acidCompAmount[sharedSource],level=acidOutputLevel[sharedSource];
      const bool enabled=acidCompEnabled[sharedSource];
      for(uint8_t c=0;c<NUM_CHANNELS;++c){acidCompAmount[c]=amount;acidCompEnabled[c]=enabled;acidOutputLevel[c]=level;}
    }
    // Synth-voice lanes only: row 5's synth stays on MIDI 12. The saved
    // MIDI channel of every ordinary row is restored exactly as chosen.
    synthMidiChannel[3]=softsynth::KICK_CHANNEL;
    synthMidiChannel[4]=softsynth::CHANNEL;
    // Restore user synths onto MIDI 13/14, with row 4/5 reserved.
    for(uint8_t c=0;c<NUM_CHANNELS;++c)
      if(synthMachine(c)&&!assignSynthMidiChannel(c))audioMachine[c]=AM_NONE;
    if (hasKickMixState) {
      // Restoring re-sends both pages; the Daisy boots to its own defaults.
      KickMixer::SavedState mix = data.savedKickMixer;
      if (!isV24 && data.magicNumber != SAVE_MAGIC_V23) mix = KickMixer::SavedState{};
      kickPerformance.restoreFrom(data.savedKickPerformance);
      kickPerformance.setParameterValue(KickPerformance::RAT, isV25 ? data.savedV14Reserved[0] : 0);
      kickPerformance.setParameterValue(KickPerformance::BITCRUSH,
          hasV19KickState && data.savedKickBitcrush <= 127 ? data.savedKickBitcrush : 0);
      kickPerformance.setParameterValue(KickPerformance::EROSION,
          hasV20KickState && data.savedKickErosion<=127 ? data.savedKickErosion:0);
      kickPerformance.setParameterValue(KickPerformance::EROSION_FREQ,
          hasV20KickState && data.savedKickErosionFreq<=127 ? data.savedKickErosionFreq:64);
      kickPerformance.restoreFx(hasV21KickState ? data.savedKickFx : KickPerformance::FxState{});
      kickPerformance.setParameterValue(KickPerformance::PITCH,hasV22KickState && data.savedKickPitch<=127 ? data.savedKickPitch:64);
      kickMixer.restoreFrom(mix);
      kickMixer.setMicrotiming(isV26 && data.savedKickTime<=127 ? data.savedKickTime
                               : isV25 ? microtiming::UiFromLegacyAdvance(data.savedV14Reserved[1])
                               : microtiming::UI_CENTRE);
    }
    if (hasKickSweepState) {
      bool v18 = (isV25 || data.magicNumber == SAVE_MAGIC_V24 || data.magicNumber == SAVE_MAGIC_V23 || data.magicNumber == SAVE_MAGIC_V22 || data.magicNumber == SAVE_MAGIC_V21 || data.magicNumber == SAVE_MAGIC_V20 || data.magicNumber == SAVE_MAGIC_V19 || data.magicNumber == SAVE_MAGIC_V18);
      for (uint8_t c = 0; c < NUM_CHANNELS; c++){
        kickSweepTime[c] = data.savedKickSweepTime[c] <= 127 ? data.savedKickSweepTime[c] : 64;
        kickTailMod[c]     = (v18 && data.savedKickTailMod[c] <= 127) ? data.savedKickTailMod[c] : 0;
        // The slot held HARM (0..127) until HARM was removed; it now holds
        // BPF MIX with bit 7 set. An old save gets the default.
        kickBpfMix[c]    = (data.savedKickWave[c] & 0x80) ? (data.savedKickWave[c] & 0x7F) : 64;
      }
    }
    microTimeUi[TG_ACID]=isV26&&data.savedAcidTime<=127?data.savedAcidTime:microtiming::UI_CENTRE;
    stepKickMode=isV26&&data.savedStepMode==1;
    // GESTALT (v27). Anything older, or out of range, gets the defaults.
    {
      static const uint8_t defaults[7]={gestalt::DEFAULT_DRIVE,gestalt::DEFAULT_SRR,gestalt::DEFAULT_MIX,
          gestalt::DEFAULT_COMP,gestalt::DEFAULT_REL,gestalt::DEFAULT_WARM,gestalt::DEFAULT_OUT};
      const uint16_t table=(uint16_t)(data.savedGestaltTableLo|(data.savedGestaltTableHi<<8));
      gestaltMode=isV27&&data.savedGestaltMode==1;
      gestaltTable=isV27&&table<=gestalt::TABLE_MAX?table:gestalt::DEFAULT_TABLE;
      for(uint8_t i=0;i<7;++i)
        gestaltValue[i]=isV27&&data.savedGestaltValue[i]<=127?data.savedGestaltValue[i]:defaults[i];
      if(gestaltMode)audioMachine[GESTALT_ROW]=AM_NONE; // EXT RADS is row 7's audio stop
    }
    Serial.println("State loaded from EEPROM (v10).");
  } else {
    Serial.println("No saved state (v10) found. Booting blank.");
  }
  for(uint8_t c=0;c<NUM_CHANNELS;++c)if(synthMachine(c))syncAudioMachine(c);
  // The Seed boots with GESTALT off, so only EXT RADS has anything to resend.
  if(gestaltMode)queueGestaltCC(GESTALT_ALL);
}

// --- TRIGGER MACHINE WEIGHT TABLES ----------------------------------
// Each table is 16 entries (one per step, 0-indexed). Higher weight = more
// likely to be active for a given density. A step is on iff weight >= (100-density).
// Weight 100 means "always on at any density >= 0".
// Step indices below are 0-based: step 1 in the user's terminology = idx 0.

// All machines now share one engine: weight==100 = skeleton (always on, the
// "density 0" pattern); every other weight is the draw probability for the
// accumulating extras (density adds one weighted-random step at a time). Since
// no weight is 0, max density fills all 16 steps for every machine — so they
// converge to the same pattern at the top and only differ in how they fill in.

// KICK: 4-on-the-floor skeleton (0,4,8,12). Extras strongly favour the 8th-note
// offbeats (2,6,10,14, weight 70) so density splits 4/4 -> 8/8 first, with the
// other 1/16ths (weight 15) as occasional ~30% variation.
static const uint8_t W_KICK[16] = {
  100, 15, 70, 15, 100, 15, 70, 15, 100, 15, 70, 15, 100, 15, 70, 15
};

// HIHAT: skeleton on the offbeats (2,6,10,14). Fills the downbeats (0,4,8,12,
// weight 70) next, then the other 1/16ths (weight 40).
static const uint8_t W_HIHAT[16] = {
  70, 40, 100, 40, 70, 40, 100, 40, 70, 40, 100, 40, 70, 40, 100, 40
};

// SNARE: skeleton on the backbeats (4,12). Extras are ghost notes that cluster
// just before/after the backbeats.
static const uint8_t W_SNARE[16] = {
  15, 15, 20, 40, 100, 40, 20, 15, 15, 15, 20, 40, 100, 40, 20, 30
};

// ANTI-KICK: skeleton on the 1/8 offbeats (2,6,10,14). Other 1/16ths (40) fill
// before the downbeats (10).
static const uint8_t W_ANTIKICK[16] = {
  10, 40, 100, 40, 10, 40, 100, 40, 10, 40, 100, 40, 10, 40, 100, 40
};

// PERC: skeleton on every 1/8 (even steps). Extras fill the in-between 1/16ths.
static const uint8_t W_PERC[16] = {
  100, 50, 100, 50, 100, 50, 100, 50, 100, 50, 100, 50, 100, 50, 100, 50
};


static const uint8_t* getMachineWeights(uint8_t machine){
  switch (machine){
    case SimpleSequencer::TM_KICK:     return W_KICK;
    case SimpleSequencer::TM_HIHAT:    return W_HIHAT;
    case SimpleSequencer::TM_SNARE:    return W_SNARE;
    case SimpleSequencer::TM_ANTIKICK: return W_ANTIKICK;
    case SimpleSequencer::TM_PERC:     return W_PERC;
    default: return nullptr;
  }
}

// Number of non-skeleton steps a machine can accumulate (its max density).
static uint8_t machinePoolMax(uint8_t machine){
  const uint8_t* w = getMachineWeights(machine);
  if (!w) return 0;
  uint8_t n = 0;
  for (uint8_t s = 0; s < NUM_STEPS; s++) if (w[s] != 100) n++;
  return n;
}

// Per-step kick fill CCs: slot 0 = active BPF layer count (0..3).
static const uint8_t FILL_CC[] = {47, 78, 79, 75, 77}; // slot 3: BPF MIX (was HARM, CC64)
static const uint8_t KICK_COUNT_VALUES[] = {0, 42, 85, 127};

// 255 means "use the dialled-in BPF layer count", the non-random default.
uint8_t SimpleSequencer::rollKickBpf(uint8_t ch, bool isBase){
  uint8_t level = kickBpfRandom[ch];
  if (level == 0) return 255;
  if (isBase && level < 3) return 255;
  if (level == 1){
    int dialled = (int)(kickPerformance.state().bpfLayerCount & 3);
    int v = dialled + (int)random(0, 3) - 1;
    return (uint8_t)constrain(v, 0, 3);
  }
  return (uint8_t)random(0, 4);
}

// Re-roll only the per-step BPF layer count. Changing its random setting must not
// disturb the rhythm, which a full regenerate would re-seed.
void SimpleSequencer::rerollKickBpf(uint8_t ch){
  if (trigMachine[ch] != TM_KICK) return;
  uint8_t shift = trigShift[ch] % NUM_STEPS;
  for (uint8_t s = 0; s < NUM_STEPS; s++){
    if (!machinePattern[ch][s]){ machineKickBpf[ch][s] = 255; continue; }
    uint8_t src = (s + NUM_STEPS - shift) % NUM_STEPS;
    machineKickBpf[ch][s] = rollKickBpf(ch, W_KICK[src] == 100);
  }
}

// Arduino RNG in the shape motifpages wants: uniform in [0, n).
static uint32_t motifRandom(uint32_t n){
  return n ? (uint32_t)random(0, (long)n) : 0u;
}

void SimpleSequencer::regenerateMachinePattern(uint8_t ch){
  uint8_t m = trigMachine[ch];
  uint8_t shift = trigShift[ch] % NUM_STEPS;

  if (m == TM_OFF || m >= TM_COUNT){
    for (uint8_t s = 0; s < NUM_STEPS; s++) machinePattern[ch][s] = false;
    return;
  }
  if (m == TM_EUCLID){
    // Euclid uses the live euclidPattern[] for whichever page is currently
    // playing. shift rotates the visible pattern.
    for (uint8_t s = 0; s < NUM_STEPS; s++){
      uint8_t src = (s + NUM_STEPS - shift) % NUM_STEPS;
      machinePattern[ch][s] = euclidPattern[ch][playIdx(ch, src)];
    }
    return;
  }
  const uint8_t* w = getMachineWeights(m);
  if (!w){
    for (uint8_t s = 0; s < NUM_STEPS; s++) machinePattern[ch][s] = false;
    return;
  }

  // Unified accumulation engine for every machine:
  //  - Lay the skeleton (weight==100 steps, shift-aware) = the density-0 sound.
  //  - Each density tick adds one new weighted-random extra to the stored
  //    sequence; lower weights come in less often, giving the machine its
  //    character. Decreasing density plays fewer entries; increasing again
  //    restores them. Dropping to 0 clears the list so it re-seeds fresh.
  for (uint8_t s = 0; s < NUM_STEPS; s++){
    uint8_t src = (s + NUM_STEPS - shift) % NUM_STEPS;
    machinePattern[ch][s] = (w[src] == 100);
    machineRatchet[ch][s] = 0;
    machineKickBpf[ch][s] = 255;
  }

  uint8_t poolMax = machinePoolMax(m);
  uint8_t n = trigDensity[ch];
  if (n > poolMax) n = poolMax;
  if (n == 0) machineExtraCount[ch] = 0; // re-seed on the way back up

  // Grow the stored accumulation with weighted draws (without replacement)
  // over source positions, using the machine weights as probabilities.
  if (n > machineExtraCount[ch]){
    bool used[NUM_STEPS] = {false};
    for (uint8_t s = 0; s < NUM_STEPS; s++) if (w[s] == 100) used[s] = true;
    for (uint8_t i = 0; i < machineExtraCount[ch]; i++) used[machineExtraSeq[ch][i]] = true;
    while (n > machineExtraCount[ch] && machineExtraCount[ch] < NUM_STEPS){
      uint32_t total = 0;
      for (uint8_t s = 0; s < NUM_STEPS; s++) if (!used[s]) total += w[s];
      if (total == 0) break;
      uint32_t r = (uint32_t)random(0, (long)total);
      uint8_t pick = 255;
      for (uint8_t s = 0; s < NUM_STEPS; s++){
        if (used[s]) continue;
        if (r < w[s]){ pick = s; break; }
        r -= w[s];
      }
      if (pick == 255) break;
      used[pick] = true;
      machineExtraSeq[ch][machineExtraCount[ch]++] = pick;
    }
  }
  // Render the first n stored extras (shift applied).
  uint8_t render = (n < machineExtraCount[ch]) ? n : machineExtraCount[ch];
  for (uint8_t i = 0; i < render; i++){
    uint8_t visPos = (machineExtraSeq[ch][i] + shift) % NUM_STEPS;
    machinePattern[ch][visPos] = true;
  }

  // KICK extras: for every step that's not a 4-on-the-floor base, roll
  // independently for note spread (transposes the pitch up by 1..N
  // semitones) and a ratchet (random 1..3 hits). The fill toggle and
  // visibility/play decision is handled later in isStepActive().
  if (m == TM_KICK){
    uint8_t spread = kickNoteSpread[ch] > 5 ? 5 : kickNoteSpread[ch];
    uint8_t ratProb = kickRatchetProb[ch] > 100 ? 100 : kickRatchetProb[ch];
    // Pitch overrides go on page 1; further enabled pages follow it as a
    // motif below. machineRatchet stays a 16-cell live array.
    for (uint8_t s = 0; s < NUM_STEPS; s++){
      uint16_t pI = s;
      if (!machinePattern[ch][s]){
        pitch[ch][pI] = 255;
        continue;
      }
      uint8_t src = (s + NUM_STEPS - shift) % NUM_STEPS;
      bool isBase = (W_KICK[src] == 100);
      if (isBase){
        pitch[ch][pI] = 255;
        machineRatchet[ch][s] = 0;
        // Only the widest random-BPF setting reaches the skeleton; below that
        // the downbeats keep the dialled-in layer count.
        machineKickBpf[ch][s] = rollKickBpf(ch, true);
        continue;
      }
      if (spread > 0){
        uint8_t off = (uint8_t)random(1, (int)spread + 1);
        int pn = (int)channelPitch[ch] + (int)off;
        pitch[ch][pI] = (uint8_t)constrain(pn, 0, 127);
      } else {
        pitch[ch][pI] = 255;
      }
      if (ratProb > 0 && (uint8_t)random(0, 100) < ratProb){
        machineRatchet[ch][s] = (uint8_t)random(1, 4);
      } else {
        machineRatchet[ch][s] = 0;
      }
      // Rolled here alongside spread/ratchet, so a fill step keeps one sound
      // until the extras re-seed. triggerChannel() only replays these.
      machineKickBpf[ch][s] = rollKickBpf(ch, false);
    }
    // Pages 2..N follow page 1's pitch overrides; an altered extra takes a
    // different spread offset. The rhythm, ratchets and BPF rolls are
    // page-agnostic (16 cells), so the note is all a page can vary here.
    auto rng = motifRandom;
    motifpages::derivePages(numPages[ch], rng,
      [&](uint16_t dst, uint16_t src){ pitch[ch][dst] = pitch[ch][src]; },
      [&](uint16_t idx, motifpages::Alteration){
        if (spread < 2 || pitch[ch][idx] == 255) return;
        const int cur = (int)pitch[ch][idx] - (int)channelPitch[ch];
        int off = cur;
        for (uint8_t tries = 0; tries < 8 && off == cur; tries++)
          off = (int)random(1, (int)spread + 1);
        pitch[ch][idx] = (uint8_t)constrain((int)channelPitch[ch] + off, 0, 127);
      });
  }
}

// Combined activity check: machine + overlay, falling back to legacy
// euclid/steps[] when no machine is active. `step` is now an ABSOLUTE step
// index in 0..TOTAL_STEPS-1 — caller maps via editIdx()/playIdx() depending
// on whether the check is for the visible edit page or the live playback.
bool SimpleSequencer::isStepActive(uint8_t ch, uint16_t step){
  if (step >= TOTAL_STEPS) return false;
  uint8_t s = (uint8_t)(step % NUM_STEPS); // step-within-page (0..15)
  if (trigMachine[ch] != TM_OFF){
    uint8_t ov = machineOverlay[ch][step];
    if (ov == 1) return true;
    if (ov == 2) return false;
    // Euclid replaces only the kick trigger rhythm; continue through the same
    // fill-only filter below so this control works in either rhythm mode.
    bool on = (trigMachine[ch] == TM_KICK && euclidEnabled[ch])
               ? euclidPattern[ch][step] : machinePattern[ch][s];
    // Kick "extras as fill" toggle: non-base kicks only fire while Fill is held
    if (on && trigMachine[ch] == TM_KICK && kickExtrasAreFills[ch]){
      uint8_t src = (s + NUM_STEPS - trigShift[ch]) % NUM_STEPS;
      bool isBase = (W_KICK[src] == 100);
      if (!isBase && !fillModeActive) return false;
    }
    return on;
  }
  if (euclidEnabled[ch]) return euclidPattern[ch][step];
  return steps[ch][step];
}

// Helper: get the active scale array for a given mode. Returns size.
static uint8_t getScale(uint8_t mode, const uint8_t** outScale){
  static const uint8_t maj[] = {0,2,4,5,7,9,11,12};
  static const uint8_t min[] = {0,2,3,5,7,8,10,12};
  static const uint8_t pen[] = {0,2,4,7,9,12};
  static const uint8_t loc[] = {0,1,3,5,6,8,10,12};
  static const uint8_t dim[] = {0,1,3,4,6,7,9,10,12};
  static const uint8_t ato[] = {0,1,2,3,4,5,6,7,8,9,10,11,12};
  switch (mode) {
    case 1: *outScale = maj; return 8;
    case 2: *outScale = min; return 8;
    case 3: *outScale = pen; return 6;
    case 4: *outScale = loc; return 8;
    case 5: *outScale = dim; return 9;
    default: *outScale = ato; return 13;
  }
}

// Re-roll only the slide flags based on randomSlideProb. Leaves notes untouched.
// Page 1 is rolled as before; further enabled pages follow it as a motif
// (motifpages::derivePages), an altered step re-rolling its slide. Slides
// cluster: after a slide step the next-step probability is boosted by +50%
// (capped at 100%) to recreate the 303-style consecutive-slide phrasing.
void SimpleSequencer::rerollSlides(uint8_t ch){
  uint8_t prob = randomSlideProb[ch];
  uint16_t base = 0;
  bool prevSlide = false;
  for (uint8_t s = 0; s < NUM_STEPS; s++){
    int eff = (int)prob + (prevSlide ? 50 : 0);
    if (eff > 100) eff = 100;
    bool sl = (random(0, eff > 0 ? 100 : 1) < eff);
    stepSlide[ch][base + s] = sl;
    prevSlide = sl;
  }
  auto rng = motifRandom;
  motifpages::derivePages(numPages[ch], rng,
    [&](uint16_t dst, uint16_t src){ stepSlide[ch][dst] = stepSlide[ch][src]; },
    [&](uint16_t idx, motifpages::Alteration){
      const bool prev = (idx % NUM_STEPS) ? stepSlide[ch][idx - 1] : false;
      int eff = (int)prob + (prev ? 50 : 0);
      if (eff > 100) eff = 100;
      stepSlide[ch][idx] = (random(0, eff > 0 ? 100 : 1) < eff);
    });
}

// Transpose every per-step pitch ACROSS ALL PAGES by `semitones`. Root changes
// affect every page on the channel — the melody shifts globally.
void SimpleSequencer::transposeChannelNotes(uint8_t ch, int semitones){
  if (semitones == 0) return;
  for (uint16_t s = 0; s < TOTAL_STEPS; s++){
    if (pitch[ch][s] == 255) continue;
    int n = (int)pitch[ch][s] + semitones;
    pitch[ch][s] = (uint8_t)constrain(n, 0, 127);
  }
}

void SimpleSequencer::duplicatePageContent(uint8_t ch, uint8_t srcPg, uint8_t dstPg){
  if (srcPg >= MAX_PAGES || dstPg >= MAX_PAGES || srcPg == dstPg) return;
  motifpages::copyPage(steps[ch],          srcPg, dstPg);
  motifpages::copyPage(pitch[ch],          srcPg, dstPg);
  motifpages::copyPage(noteLen[ch],        srcPg, dstPg);
  motifpages::copyPage(stepRatchet[ch],    srcPg, dstPg);
  motifpages::copyPage(stepVelocity[ch],   srcPg, dstPg);
  motifpages::copyPage(stepSlide[ch],      srcPg, dstPg);
  motifpages::copyPage(fillState[ch],      srcPg, dstPg);
  motifpages::copyPage(machineOverlay[ch], srcPg, dstPg);
  motifpages::copyPage(euclidPattern[ch],  srcPg, dstPg);
  // Random velocity is baked per step too; copy it so the new page sounds
  // the same as page 1 until something is generated or mutated.
  motifpages::copyPage(bakedVelOffset[ch], srcPg, dstPg);
}

void SimpleSequencer::growPagesAndDuplicate(uint8_t ch, uint8_t target){
  if (target > MAX_PAGES) target = MAX_PAGES;
  if (target <= numPages[ch]) return;
  uint8_t oldN = numPages[ch];
  motifpages::growPages(oldN, target, [&](uint8_t src, uint8_t dst){
    duplicatePageContent(ch, src, dst);
  });
  // A held Function edit or mutate audition reverts from its snapshot; give
  // the snapshot the same new pages so a revert matches the duplicated steps.
  growSnapshotPages(snapBack, ch, oldN, target);
  growSnapshotPages(mutateSnap, ch, oldN, target);
  numPages[ch] = target;
}

void SimpleSequencer::growSnapshotPages(ChannelSnapshot& snap, uint8_t ch,
                                        uint8_t oldPages, uint8_t newPages){
  if (!snap.valid || snap.ch != ch) return;
  motifpages::growPages(oldPages, newPages, [&](uint8_t src, uint8_t dst){
    motifpages::copyPage(snap.pitch,    src, dst);
    motifpages::copyPage(snap.noteLen,  src, dst);
    motifpages::copyPage(snap.velocity, src, dst);
    motifpages::copyPage(snap.slide,    src, dst);
  });
}

// Function + Page (on release): 1 -> 2 -> 3 -> 4 -> 1 pages on this channel.
// Growing duplicates page 1 into the new pages; shrinking only disables pages
// (their contents stay in memory, unread, until the count grows over them
// again, when they are re-seeded from page 1).
void SimpleSequencer::cyclePageCount(uint8_t ch){
  if (ch >= NUM_CHANNELS) return;
  const uint8_t next = motifpages::nextPageCount(numPages[ch]);
  if (next > numPages[ch]) growPagesAndDuplicate(ch, next);
  else numPages[ch] = next;
  editPage[ch] = motifpages::clampEditPage(editPage[ch], numPages[ch]);
  showPageOverlay(ch, true);
  Serial.print("CH"); Serial.print(ch + 1);
  Serial.print(" pages="); Serial.println(numPages[ch]);
}

void SimpleSequencer::showPageOverlay(uint8_t ch, bool countChanged){
  pageAnimCh = ch;
  pageAnimCount = countChanged;
  pageAnimEndMs = millis() + 800;
  lastDisplayMillis = 0; // draw it on the next pass
}

void SimpleSequencer::randomizeEuclidMelody(uint8_t ch) {
  uint8_t mode = euclidScaleMode[ch];
  uint8_t totalPages = numPages[ch];
  if (totalPages < 1) totalPages = 1;

  if (mode == 0) {
    // Clear generated note overrides on every active page.
    for (uint8_t pg = 0; pg < totalPages; pg++){
      uint16_t base = (uint16_t)pg * NUM_STEPS;
      for (uint8_t s = 0; s < NUM_STEPS; s++) {
        pitch[ch][base + s]        = 255;
        stepSlide[ch][base + s]    = false;
        stepVelocity[ch][base + s] = 255;
        noteLen[ch][base + s]      = 255;
      }
    }
    return;
  }

  uint8_t root = channelPitch[ch];
  const uint8_t* scale;
  uint8_t size = getScale(mode, &scale);

  // octaveSpread acts in semitones (0..60). For each step we sample a
  // semitone offset above root with exponential bias toward 0, then snap
  // to the nearest scale degree at-or-below that offset so notes stay in key.
  const uint8_t MAX_SPREAD = 60;
  uint8_t spread = octaveSpread[ch];
  if (spread > MAX_SPREAD) spread = MAX_SPREAD;

  // Build the list of valid scale-degree offsets within `spread` semitones.
  uint8_t valid[64];
  uint8_t nValid = 0;
  for (int oct = 0; oct * 12 <= (int)spread && nValid < 64; oct++){
    for (uint8_t i = 0; i < size && nValid < 64; i++){
      int off = oct * 12 + (int)scale[i];
      if (off > (int)spread) break;
      valid[nValid++] = (uint8_t)off;
    }
  }
  if (nValid == 0){ valid[0] = 0; nValid = 1; }

  // Probability the picked note is forced to be the root (gives the melody a
  // tonal centre regardless of spread).
  const int ROOT_BIAS_PERCENT = 35;

  // Contour bias (-100..+100): when non-zero, notes walk up/down the scale
  // instead of being sampled independently. Stronger bias -> more consistently
  // ascending (positive) or descending (negative). Root anchoring fades out as
  // the bias grows so a full sweep can run cleanly.
  int contour = contourBias[ch];

  // Independent pick (no contour): exponential bias toward the root over
  // valid[] with weight exp(-i/T), T = half the count, and a 35% chance of
  // forcing the root so the tonic recurs often enough to anchor the phrase.
  // Also the motif's "different in-scale note".
  auto pickFree = [&]() -> uint8_t {
    bool forceRoot = (random(0, 100) < ROOT_BIAS_PERCENT);
    if (forceRoot || spread == 0 || nValid <= 1) return 0;
    float T = (float)nValid * 0.5f;
    float total = 0.0f;
    float cum[64];
    for (uint8_t i = 0; i < nValid; i++){
      total += expf(-(float)i / T);
      cum[i] = total;
    }
    float r = ((float)random(1, 1000001)) * (total / 1000000.0f);
    uint8_t pick = nValid - 1;
    for (uint8_t i = 0; i < nValid; i++){
      if (r <= cum[i]){ pick = i; break; }
    }
    return pick;
  };

  // Page 1 gets fresh notes exactly as a single page always has; any further
  // enabled pages are derived from it below as a motif.
  {
    uint16_t base = 0;
    // Slide clustering state.
    bool prevSlide = false;
    // Contour walk position (scale-degree index into valid[]). Ascending bias
    // starts low and climbs; descending starts high and falls.
    int cur = (contour > 0) ? 0 : (contour < 0 ? (nValid - 1) : 0);
    for (uint8_t s = 0; s < NUM_STEPS; s++) {
      // Exponential bias: pick from valid[] with weight exp(-i/T) where T is
      // half the count. Falls back to uniform when spread = 0. With a 35%
      // probability we override the pick to the root (offset 0) so the
      // tonic recurs often enough to anchor the phrase.
      uint8_t pick;
      if (contour != 0 && spread != 0 && nValid > 1){
        int absC = contour < 0 ? -contour : contour;
        int rootProb = (ROOT_BIAS_PERCENT * (100 - absC)) / 100;
        if ((int)random(0, 100) < rootProb){
          pick = 0; cur = 0;
        } else {
          int pUp = 50 + contour / 2;          // +100 -> always up, -100 -> always down
          if (pUp < 0) pUp = 0;
          if (pUp > 100) pUp = 100;
          bool up = (int)random(0, 100) < pUp;
          int stepDeg = (int)random(1, 3);      // move 1..2 scale degrees
          cur += up ? stepDeg : -stepDeg;
          if (cur < 0) cur = 0;
          if (cur > nValid - 1) cur = nValid - 1;
          pick = (uint8_t)cur;
        }
      } else {
        pick = pickFree();
      }
      int note = (int)root + (int)valid[pick];
      pitch[ch][base + s] = (uint8_t)constrain(note, 0, 127);

      // Slide clustering: a slide on the previous step boosts the next-step
      // slide probability by +50% (capped at 100). Recreates 303-style
      // consecutive-slide phrasing without forcing the user to set it high.
      int slideProb = (int)randomSlideProb[ch] + (prevSlide ? 50 : 0);
      if (slideProb > 100) slideProb = 100;
      bool sl = slideProb > 0 ? (random(0, 100) < slideProb) : false;
      stepSlide[ch][base + s] = sl;
      prevSlide = sl;

      int v = (int)channelVelocity[ch] + random(-10, 10);
      stepVelocity[ch][base + s] = (uint8_t)constrain(v, 0, 127);
      noteLen[ch][base + s]      = noteLenIdx[ch];
      // Note: steps[] is intentionally NOT touched here. Whether a step fires
      // is the user's rhythm decision (manual toggle or Euclid). Generative
      // mode only paints the pitches.
    }
  }

  // Pages 2..N: copy page 1, then alter a few steps (many in the last-quarter
  // zone). An alteration is a different note from the same scale, spread and
  // root; otherwise (or when no other note exists) the slide is re-rolled
  // the way the generator rolls it. Either way the velocity jitter is redrawn.
  auto rng = motifRandom;
  motifpages::derivePages(totalPages, rng,
    [&](uint16_t dst, uint16_t src){
      pitch[ch][dst]        = pitch[ch][src];
      stepSlide[ch][dst]    = stepSlide[ch][src];
      stepVelocity[ch][dst] = stepVelocity[ch][src];
      noteLen[ch][dst]      = noteLen[ch][src];
    },
    [&](uint16_t idx, motifpages::Alteration kind){
      bool noteChanged = false;
      if (kind == motifpages::ALTER_NOTE && spread != 0 && nValid > 1){
        for (uint8_t tries = 0; tries < 8 && !noteChanged; tries++){
          uint8_t n = (uint8_t)constrain((int)root + (int)valid[pickFree()], 0, 127);
          if (n != pitch[ch][idx]){ pitch[ch][idx] = n; noteChanged = true; }
        }
      }
      if (!noteChanged){
        const bool prev = (idx % NUM_STEPS) ? stepSlide[ch][idx - 1] : false;
        int slideProb = (int)randomSlideProb[ch] + (prev ? 50 : 0);
        if (slideProb > 100) slideProb = 100;
        stepSlide[ch][idx] = slideProb > 0 ? (random(0, 100) < slideProb) : false;
      }
      int v = (int)channelVelocity[ch] + random(-10, 10);
      stepVelocity[ch][idx] = (uint8_t)constrain(v, 0, 127);
    });
}

// Pick one random active step on the current edit page and apply a single
// mutation: toggle slide, toggle accent, change note length, or change note
// value. Used for "subtle evolution" — keeps the pattern intact and just
// nudges one note.
void SimpleSequencer::armLaneRecording(){
  laneRecording = true;
  laneRecordParam = 0xFF;
  notesRecordParam = -1;
  for (uint8_t s = 0; s < NUM_STEPS; s++){
    laneRecordWritten[s] = false;
    notesRecordWritten[s] = false;
  }
}

int8_t SimpleSequencer::notesLaneParamForPot(uint8_t pot){
  if (pot == 0) return NL_PITCH;
  if (isKickChannel(selectedChannel)) { if (pot == 2) return NL_GATE; }
  else if (pot == 4) return NL_GATE;
  if (pot == 5) return NL_VELOCITY;
  return -1; // Scale, spread and slide probability only act on regenerate.
}

uint8_t SimpleSequencer::notesLaneValue(uint8_t ch, uint8_t param) const {
  if (param == NL_PITCH) return channelPitch[ch];
  if (param == NL_GATE) return isKickChannel(ch) ? kickSweepTime[ch] : noteLenIdx[ch];
  return channelVelocity[ch];
}

// How far this step's lane value sits from where the gesture started. Applied
// at trigger time rather than written into the pattern: in generative mode
// every step already carries a concrete pitch, gate and velocity, so writing
// the channel default would be ignored, and writing the steps themselves
// would compound away the pattern within a few bars.
int SimpleSequencer::notesLaneOffset(uint8_t ch, uint8_t param,uint8_t stepOverride) const {
  const NotesMotionLane& lane = notesLanes[ch][param];
  if (!lane.active) return 0;
  const uint8_t step=stepOverride==255?(uint8_t)currentStep:stepOverride;
  return (int)lane.slot[step%NUM_STEPS] - (int)lane.base;
}

void SimpleSequencer::rollBakedVelocity(uint8_t ch){
  for (uint16_t s = 0; s < TOTAL_STEPS; s++){
    bakedVelOffset[ch][s] = (int8_t)random(-RANDOM_VEL_RANGE, RANDOM_VEL_RANGE + 1);
  }
}

bool SimpleSequencer::commitNotesLane(){
  if (notesRecordParam < 0 || notesRecordParam >= NL_COUNT) return false;
  int first = -1;
  for (uint8_t s = 0; s < NUM_STEPS; s++){
    if (notesRecordWritten[s]){ first = (int)s; break; }
  }
  if (first < 0) return false;
  NotesMotionLane& lane = notesLanes[notesRecordCh][notesRecordParam];
  // Where the gesture began is the zero point, so committing a loop does not
  // itself shift the pattern.
  lane.base = notesRecordSlot[first];
  uint8_t hold = notesRecordSlot[first];
  for (uint8_t s = 0; s < NUM_STEPS; s++){
    uint8_t idx = (uint8_t)((first + s) % NUM_STEPS);
    if (notesRecordWritten[idx]) hold = notesRecordSlot[idx];
    lane.slot[idx] = hold;
  }
  lane.active = true;
  // Recording was destructive: these knobs transpose the notes and offset
  // every per-step value as they turn, and they leave the channel sitting at
  // the end of the gesture. Put the channel back as it was before Function,
  // so the loop replays the shape instead of stacking on top of it.
  restoreChannel(snapBack);
  Serial.print("NOTES LANE on CH"); Serial.print(notesRecordCh + 1);
  Serial.print(" param "); Serial.println(notesRecordParam);
  notesRecordParam = -1;
  for (uint8_t s = 0; s < NUM_STEPS; s++) notesRecordWritten[s] = false;
  return true;
}

void SimpleSequencer::clearNotesLanes(uint8_t ch){
  for (uint8_t p = 0; p < NL_COUNT; p++) notesLanes[ch][p].active = false;
  notesRecordParam = -1;
  Serial.print("NOTES LANES cleared CH"); Serial.println(ch + 1);
}

// Grabbing the knob takes its parameter back, same rule as the kick page.
void SimpleSequencer::releaseNotesLaneForPot(uint8_t ch, uint8_t pot){
  int8_t p = notesLaneParamForPot(pot);
  if (p < 0 || !notesLanes[ch][p].active) return;
  notesLanes[ch][p].active = false;
  Serial.print("NOTES LANE released by knob, param "); Serial.println((int)p);
}

void SimpleSequencer::serviceKickLane(){
  // Grabbing a knob takes that parameter back from its loop. Without this a
  // loop that reached a destructive value could not be escaped by the control
  // that set it, because the loop simply overwrote the knob every step.
  uint32_t reset=kickPerformance.takeResetParameters();
  for(uint8_t p=0;p<KickPerformance::PARAM_COUNT;++p)if(reset&(1ul<<p)){
    kickLanes[p].active=false;
    if(laneRecording && laneRecordParam==p)laneRecording=false;
  }
  KickPerformance::Parameter edited = kickPerformance.takeUserEditedParameter();
  if (edited < KickPerformance::PARAM_COUNT && kickLanes[edited].active){
    kickLanes[edited].active = false;
    Serial.print("LANE released by knob, param "); Serial.println((int)edited);
  }

  if (laneStepDirty){
    laneStepDirty = false;
    uint8_t step = laneStepPending;
    if (step < NUM_STEPS){
      if (laneRecording && (kickCCPage() || kickFxPage())){
        KickPerformance::Parameter p = kickPerformance.focusedParameter();
        if (KickPerformance::parameterIsLaneable(p)){
          // Reaching for a different knob starts a fresh gesture rather than
          // splicing two parameters into one lane.
          if ((uint8_t)p != laneRecordParam){
            laneRecordParam = (uint8_t)p;
            for (uint8_t s = 0; s < NUM_STEPS; s++) laneRecordWritten[s] = false;
          }
          laneRecordSlot[step] = kickPerformance.parameterValue(p);
          laneRecordWritten[step] = true;
        }
      }
      if (laneRecording && activeMenu == 1 && lastTouchedPot >= 0){
        int8_t np = notesLaneParamForPot((uint8_t)lastTouchedPot);
        if (np >= 0){
          // Reaching for a different knob starts a fresh gesture.
          if (np != notesRecordParam || notesRecordCh != selectedChannel){
            notesRecordParam = np;
            notesRecordCh = selectedChannel;
            for (uint8_t s = 0; s < NUM_STEPS; s++) notesRecordWritten[s] = false;
          }
          notesRecordSlot[step] = notesLaneValue(selectedChannel, (uint8_t)np);
          notesRecordWritten[step] = true;
        }
      }

      laneSendStep = step;
      laneSendCursor = 0; // begin emitting this step's values
    }
  }

  // At most one lane value per loop pass. The Daisy polls its UART between
  // blocking OLED transfers with no receive FIFO, so a whole stack of CCs
  // arriving at once overruns the receive register -- and an overrun there
  // latches ORE and stops the port receiving at all. Spreading the sends
  // keeps every lane well inside one step without ever bursting.
  while (laneSendCursor < KickPerformance::PARAM_COUNT){
    uint8_t p = laneSendCursor++;
    if (!kickLanes[p].active) continue;
    kickPerformance.setParameterValue(
      (KickPerformance::Parameter)p, kickLanes[p].slot[laneSendStep]);
    break;
  }
}

bool SimpleSequencer::commitKickLane(){
  if (laneRecordParam >= KickPerformance::PARAM_COUNT){
    Serial.println("LANE nothing recorded");
    return false;
  }
  int first = -1;
  for (uint8_t s = 0; s < NUM_STEPS; s++){
    if (laneRecordWritten[s]){ first = (int)s; break; }
  }
  if (first < 0){
    Serial.println("LANE nothing recorded");
    return false;
  }
  // Hold the last captured value across steps the gesture never reached, so a
  // move shorter than a bar still loops as a complete shape.
  KickMotionLane& lane = kickLanes[laneRecordParam];
  uint8_t hold = laneRecordSlot[first];
  for (uint8_t s = 0; s < NUM_STEPS; s++){
    uint8_t idx = (uint8_t)((first + s) % NUM_STEPS);
    if (laneRecordWritten[idx]) hold = laneRecordSlot[idx];
    lane.slot[idx] = hold;
  }
  lane.active = true;
  Serial.print("LANE on, param "); Serial.println(laneRecordParam);
  // Re-arm so the next gesture stacks on this one instead of replacing it.
  armLaneRecording();
  return true;
}

void SimpleSequencer::clearKickLanes(){
  for (uint8_t p = 0; p < KickPerformance::PARAM_COUNT; p++){
    kickLanes[p].active = false;
  }
  laneRecording = false;
  laneRecordParam = 0xFF;
  Serial.println("LANES cleared");
}

void SimpleSequencer::onFunctionPressed(){
  snapCommitted = false;
  if (isKickChannel(selectedChannel) || kickCCPage() || kickFxPage()){
    kickPerformance.saveTo(snapKickPerf);
    snapKickFx=kickPerformance.fxState();
    snapKickPitch=kickPerformance.parameterValue(KickPerformance::PITCH);
    snapKickRat=kickPerformance.parameterValue(KickPerformance::RAT);
    snapKickErosion=kickPerformance.parameterValue(KickPerformance::EROSION);
    snapKickErosionFreq=kickPerformance.parameterValue(KickPerformance::EROSION_FREQ);
    snapKickBitcrush = kickPerformance.parameterValue(KickPerformance::BITCRUSH);
    // Capture all kick pages, so changing menus during a hold still reverts.
    captureChannel(snapBack, selectedChannel);
    kickMixer.saveTo(snapKickMix);
    snapKind = 2;
    // Arm motion recording: every step from here captures the focused
    // parameter until step 2 turns it into a loop, or Function is released.
    armLaneRecording();
  } else if (kickMixPage()){
    kickMixer.saveTo(snapKickMix);
    snapKind = 3;
  } else if (activeMenu == 1 && !gestaltRadsPage()){ // RADS knobs are not notes lanes
    captureChannel(snapBack, selectedChannel);
    snapKind = 1;
    armLaneRecording();
  } else {
    snapKind = 0;
  }
  snapArmed = (snapKind != 0);
}

void SimpleSequencer::onFunctionReleased(){
  laneRecording = false;
  if (!snapArmed){ snapKind = 0; return; }
  if (!snapCommitted){
    // Function+Menu2 enters the Kick back menu. Function was pressed before
    // Menu2 is dispatched, so the performance snapshot may already be armed;
    // restoring it on release would resend stale mixer CCs (including the
    // tail-start time) and undo edits made on the back-menu page.
    if (kickMixPage()) {
      // Keep the current back-menu values and their pending MIDI updates.
    } else {
      // restoreFrom re-sends every CC, so the Daisy follows the revert too.
      if (snapKind == 1) restoreChannel(snapBack);
      else if (snapKind == 2) { restoreChannel(snapBack); kickMixer.restoreFrom(snapKickMix); const uint16_t pendingResets = kickPerformance.pendingResetMask(); kickPerformance.restoreFrom(snapKickPerf); kickPerformance.setParameterValue(KickPerformance::RAT,snapKickRat); kickPerformance.setParameterValue(KickPerformance::BITCRUSH,snapKickBitcrush); kickPerformance.setParameterValue(KickPerformance::EROSION,snapKickErosion); kickPerformance.setParameterValue(KickPerformance::EROSION_FREQ,snapKickErosionFreq); kickPerformance.restoreFx(snapKickFx); kickPerformance.setParameterValue(KickPerformance::PITCH,snapKickPitch); kickPerformance.restorePendingResets(pendingResets); }
      else if (snapKind == 3) kickMixer.restoreFrom(snapKickMix);
      Serial.println("SNAP revert");
    }
  } else {
    Serial.println("SNAP kept");
  }
  snapBack.valid = false;
  snapArmed = false;
  snapCommitted = false;
  snapKind = 0;
}

// Drop the sentinel-based per-step locks on the current edit page so those
// steps fall back to the channel values again. Slides are left alone: they
// have no "unlocked" state to return to.
void SimpleSequencer::clearPageLocks(uint8_t ch){
  uint16_t base = (uint16_t)editPage[ch] * NUM_STEPS;
  for (uint8_t s = 0; s < NUM_STEPS; s++){
    pitch[ch][base + s]        = 255;
    noteLen[ch][base + s]      = 255;
    stepVelocity[ch][base + s] = 255;
  }
  Serial.print("PLOCKS cleared CH"); Serial.print(ch+1);
  Serial.print(" page "); Serial.println(editPage[ch] + 1);
}

void SimpleSequencer::onPotButtonRelease(uint8_t pot){
  if (pot != 2 || !mutateHeld) return;
  mutateHeld = false;
  if (mutateRevertOnRelease){
    restoreChannel(mutateSnap);
    Serial.println("MUTATE revert");
  }
  mutateRevertOnRelease = false;
}

void SimpleSequencer::serviceMutateHold(uint32_t now){
  if (!mutateHeld || activeMenu != 1) return;
  if ((int32_t)(now - mutateNextRepeatMs) < 0) return;
  mutateNextRepeatMs = now + MUTATE_REPEAT_INTERVAL_MS;
  mutatePattern(selectedChannel);
}

void SimpleSequencer::captureChannel(ChannelSnapshot& out, uint8_t ch){
  out.ch = ch;
  for (uint16_t s = 0; s < TOTAL_STEPS; s++){
    out.pitch[s]    = pitch[ch][s];
    out.noteLen[s]  = noteLen[ch][s];
    out.velocity[s] = stepVelocity[ch][s];
    out.slide[s]    = stepSlide[ch][s];
  }
  out.channelPitch    = channelPitch[ch];
  out.channelVelocity = channelVelocity[ch];
  out.noteLenIdx      = noteLenIdx[ch];
  out.randomSlideProb = randomSlideProb[ch];
  out.kickSweepTime   = kickSweepTime[ch];
  out.kickTailMod     = kickTailMod[ch];
  out.kickBpfMix      = kickBpfMix[ch];
  out.valid = true;
}

void SimpleSequencer::restoreChannel(ChannelSnapshot& in){
  if (!in.valid) return;
  uint8_t ch = in.ch;
  for (uint16_t s = 0; s < TOTAL_STEPS; s++){
    pitch[ch][s]        = in.pitch[s];
    noteLen[ch][s]      = in.noteLen[s];
    stepVelocity[ch][s] = in.velocity[s];
    stepSlide[ch][s]    = in.slide[s];
  }
  channelPitch[ch]    = in.channelPitch;
  channelVelocity[ch] = in.channelVelocity;
  noteLenIdx[ch]      = in.noteLenIdx;
  randomSlideProb[ch] = in.randomSlideProb;
  kickSweepTime[ch]   = in.kickSweepTime;
  kickTailMod[ch]     = in.kickTailMod;
  kickBpfMix[ch]      = in.kickBpfMix;
  // Deliberately still valid: several lanes can be committed inside one
  // Function hold, and each needs to undo its own gesture from the same
  // pre-Function state. The owner clears it.
}

void SimpleSequencer::mutatePattern(uint8_t ch){
  // Every enabled page, uniformly (no motif zone): any sounding step may
  // change. Disabled pages are never touched. Scales with how busy the
  // enabled pattern is (1 + active/4), so a sparse bar still changes audibly
  // and a full one moves properly; each step is picked at most once a press.
  auto rng = motifRandom;
  uint8_t count = motifpages::mutateEnabled(numPages[ch], rng,
    [&](uint16_t idx){
      // Only mutate notes that are actually being triggered by the sequencer:
      // honour machine overlays/patterns and skip anti-fill steps so we never
      // touch a step that won't sound in the current pattern.
      return isStepActive(ch, idx) && fillState[ch][idx] != 2;
    },
    [&](uint16_t idx){
      applyOneMutation(ch, idx, (uint8_t)(idx % NUM_STEPS));
    });
  if (count == 0){
    Serial.print("MUTATE CH"); Serial.print(ch+1);
    Serial.println(" -> no active (triggered) steps");
  }
}

void SimpleSequencer::applyOneMutation(uint8_t ch, uint16_t idx, uint8_t pickStep){
  uint8_t mutation = (uint8_t)random(0, 4);
  switch (mutation){
    case 0: { // Toggle slide
      stepSlide[ch][idx] = !stepSlide[ch][idx];
      Serial.print("MUT slide CH"); Serial.print(ch+1);
      Serial.print(" step "); Serial.print(pickStep+1);
      Serial.println(stepSlide[ch][idx] ? " ON" : " OFF");
      break;
    }
    case 1: { // Toggle accent (max vs default velocity)
      uint8_t curV = stepVelocity[ch][idx];
      if (curV == 255) curV = channelVelocity[ch];
      if (curV >= 120){
        stepVelocity[ch][idx] = channelVelocity[ch];
        Serial.print("MUT accent OFF CH");
      } else {
        stepVelocity[ch][idx] = 127;
        Serial.print("MUT accent ON CH");
      }
      Serial.print(ch+1);
      Serial.print(" step "); Serial.println(pickStep+1);
      break;
    }
    case 2: { // Change note length to a different index
      uint8_t cur = noteLen[ch][idx];
      if (cur == 255) cur = noteLenIdx[ch];
      uint8_t next = cur;
      if (NOTE_LEN_COUNT > 1){
        do { next = (uint8_t)random(0, NOTE_LEN_COUNT); } while (next == cur);
      }
      noteLen[ch][idx] = next;
      Serial.print("MUT len CH"); Serial.print(ch+1);
      Serial.print(" step "); Serial.print(pickStep+1);
      Serial.print(" -> "); Serial.println(next);
      break;
    }
    case 3: { // Change note value (re-pick from active scale)
      uint8_t mode = euclidScaleMode[ch];
      if (mode == 0) mode = lastScaleMode[ch] > 0 ? lastScaleMode[ch] : 1;
      const uint8_t* scale;
      uint8_t size = getScale(mode, &scale);
      uint8_t SPRD = octaveSpread[ch];
      if (SPRD > 60) SPRD = 60;
      if (SPRD == 0) SPRD = 12; // mutation always allows at least one octave
      uint8_t valid[64];
      uint8_t nValid = 0;
      for (int oct = 0; oct * 12 <= (int)SPRD && nValid < 64; oct++){
        for (uint8_t i = 0; i < size && nValid < 64; i++){
          int off = oct * 12 + (int)scale[i];
          if (off > (int)SPRD) break;
          valid[nValid++] = (uint8_t)off;
        }
      }
      if (nValid == 0){ valid[0] = 0; nValid = 1; }
      uint8_t pick = (uint8_t)random(0, nValid);
      int note = (int)channelPitch[ch] + (int)valid[pick];
      pitch[ch][idx] = (uint8_t)constrain(note, 0, 127);
      Serial.print("MUT note CH"); Serial.print(ch+1);
      Serial.print(" step "); Serial.print(pickStep+1);
      Serial.print(" -> "); Serial.println(pitch[ch][idx]);
      break;
    }
  }
}

// Shift all euclid-generated notes up/down by "steps" scale degrees for channel ch.
void SimpleSequencer::shiftEuclidNotes(uint8_t ch, int steps){
  uint8_t mode = euclidScaleMode[ch];
  const uint8_t *scale = nullptr;
  uint8_t len = 12; // default chromatic
  static const uint8_t locrian[] = {0,1,3,5,6,8,10};
  static const uint8_t diminished[] = {0,1,3,4,6,7,9,10};
  static const uint8_t atonal[] = {0,1,2,3,4,5,6,7,8,9,10,11};

  if (mode == 1){ scale = locrian; len = sizeof(locrian)/sizeof(locrian[0]); }
  else if (mode == 2){ scale = diminished; len = sizeof(diminished)/sizeof(diminished[0]); }
  else { scale = atonal; len = sizeof(atonal)/sizeof(atonal[0]); }

  // Helper to convert a note to a global index (scale-step count)
  auto noteToGlobalIndex = [&](int note)->int{
    int bestGlobal = (note/12) * len; // fallback
    int bestDist = 1000;
    int baseOct = note / 12;
    for (int oct = baseOct-2; oct <= baseOct+2; oct++){
      for (int i=0;i<(int)len;i++){
        int cand = oct*12 + scale[i];
        if (cand < 0 || cand > 127) continue;
        int d = abs(cand - note);
        if (d < bestDist){ bestDist = d; bestGlobal = oct * len + i; }
      }
    }
    return bestGlobal;
  };

  // Helper to convert global index back to MIDI note
  auto globalIndexToNote = [&](int gidx)->int{
    int oct = gidx / len;
    int idx = gidx % len;
    if (idx < 0) { idx += len; oct -= 1; }
    int cand = oct*12 + scale[idx];
    if (cand < 0) cand = 0;
    if (cand > 127) cand = 127;
    return cand;
  };

  // Shift per-step pitches if present (across all pages)
  for (uint16_t s=0; s<TOTAL_STEPS; s++){
    if (pitch[ch][s] == 255) continue;
    int g = noteToGlobalIndex((int)pitch[ch][s]);
    int ng = g + steps;
    int nn = globalIndexToNote(ng);
    pitch[ch][s] = (uint8_t)nn;
  }

  // Shift channelPitch as well
  int groot = noteToGlobalIndex((int)channelPitch[ch]);
  int ngroot = groot + steps;
  int nroot = globalIndexToNote(ngroot);
  channelPitch[ch] = (uint8_t)nroot;
}



void SimpleSequencer::updateEuclid(uint8_t ch){
  // Apply the euclid rhythm to all pages so the loop is consistent across them.
  uint8_t k = pulses[ch];
  uint8_t n = NUM_STEPS;
  uint8_t offset = euclidOffset[ch];
  for (uint16_t s = 0; s < TOTAL_STEPS; s++) euclidPattern[ch][s] = false;
  if (k == 0) return;
  if (k >= n){
    for (uint16_t s = 0; s < TOTAL_STEPS; s++) euclidPattern[ch][s] = true;
    return;
  }

  bool tempPattern[NUM_STEPS];
  for (uint8_t j=0;j<n;j++){
    int x = (j * k) / n;
    int y = ((j+1) * k) / n;
    tempPattern[j] = (y > x);
  }

  for (uint8_t pg = 0; pg < MAX_PAGES; pg++){
    uint16_t base = (uint16_t)pg * NUM_STEPS;
    for (uint8_t j=0;j<n;j++){
      euclidPattern[ch][base + ((j + offset) % n)] = tempPattern[j];
    }
  }
}

void SimpleSequencer::clearKickOffbassSlot(uint8_t step){
  if(step<NUM_STEPS && (step&3u)==0u){
    const uint8_t slot=step>>2;
    if(slot<4)kickOffbassValid[slot]=false;
  }
}

void SimpleSequencer::triggerKickOffbass(uint8_t step){
  kickOffbassJustTriggered=false;
  if(step>=NUM_STEPS || (step&3u)!=2u)return;
  const uint8_t slot=step>>2;
  if(slot>=4)return;
  const bool hit=kickOffbassValid[slot];
  kickOffbassValid[slot]=false;
  if(!hit || fillModeActive)return;
  // Row 5 controls the follower's timbre and gate; the kick determines its
  // pitch and offbeat timing. Muting row 5 silences the MIDI-12 voice.
  constexpr uint8_t midi12Row=4;
  if(muted[midi12Row])return;
  // Only while row 5 is still routed to MIDI 12: once its channel is moved,
  // MIDI 12 may belong to another row's gear and must not get stray notes.
  if(outputMidiChannel(midi12Row)!=softsynth::CHANNEL)return;
  const uint8_t rowLength=numSteps[midi12Row]?numSteps[midi12Row]:1;
  const uint8_t rowStep=step%rowLength;
  const uint16_t rowIndex=playIdx(midi12Row,rowStep);
  if(lastNotePlaying[midi12Row]<128){
    midiSendNoteOff(softsynth::CHANNEL,lastNotePlaying[midi12Row],0);
    lastNotePlaying[midi12Row]=255;noteOffTick[midi12Row]=0;ratchetIntervalTicks[midi12Row]=0;
  }
  if(kickOffbassPlaying<128)
    midiSendNoteOff(softsynth::CHANNEL,kickOffbassPlaying,0);
  const uint8_t note=kickOffbassNote[slot];
  float tail=kickOffbassDepth[slot];
  const uint8_t tmod=kickOffbassTmod[slot];
  if(tmod){
    const float effectiveBpm=(float)bpm*(externalMidiClockActive?1.f:rateCurrent);
    const float elapsed=30.f/fmaxf(effectiveBpm,1.f)-.060f;
    if(elapsed<=0.f)tail=0.f;
    else {
      const float x=(float(tmod)-1.f)/126.f;
      const float hz=.02f*powf(800.f,x*x);
      float phase=elapsed*hz;phase-=floorf(phase);
      const float tri=phase<.25f?4.f*phase:phase<.75f?2.f-4.f*phase:4.f*phase-4.f;
      tail*=tri;
    }
  }
  const float exact=float(note)+12.f+tail;
  const int midiNote=(int)roundf(exact);
  const float bendSemitones=exact-float(midiNote);
  const uint16_t bend=(uint16_t)constrain((int)roundf(8192.f+bendSemitones*4096.f),0,16383);
  midiSendMessage(0xE0|softsynth::CHANNEL,bend&127,bend>>7,false);
  const uint8_t followerNote=(uint8_t)constrain(midiNote,0,127);
  midiSendNoteOn(softsynth::CHANNEL,followerNote,88); // steady off-bass, no forced accent
  kickOffbassPlaying=followerNote;
  kickOffbassJustTriggered=true;
  uint8_t lenIdx=noteLen[midi12Row][rowIndex];
  if(lenIdx==255)lenIdx=noteLenIdx[midi12Row];
  lenIdx=(uint8_t)constrain((int)lenIdx+notesLaneOffset(midi12Row,NL_GATE),0,(int)NOTE_LEN_COUNT-1);
  uint32_t gateTicks=noteLenTicks[lenIdx];
  if(gateTicks>1)--gateTicks;
  kickOffbassOffTick=(microServicingGroup>=0?microServicingTick:absoluteTickCounter)+gateTicks;
}

// Advance the internal MIDI tick counter (called from MIDI clock ISR)
void SimpleSequencer::internalClockTick(uint32_t stampMicros,bool external){
  // increment absolute tick counter
  absoluteTickCounter++;
  if(isRunning && absoluteTickCounter%96==0)++fxBarCounter;

  // A microtiming lane replays its group's releases/ratchets itself.
  if(kickOffbassOffTick && absoluteTickCounter>=kickOffbassOffTick && !microLane[TG_ACID].active){
    if(kickOffbassPlaying<128)midiSendNoteOff(softsynth::CHANNEL,kickOffbassPlaying,0);
    kickOffbassPlaying=255;kickOffbassOffTick=0;
  }

  // 1) Process tick-based note-offs FIRST so they clear before a new step triggers
  for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++){
    if (laneOwns(ch)) continue;
    uint8_t mch = outputMidiChannel(ch);
    if (noteOffTick[ch] > 0 && absoluteTickCounter >= noteOffTick[ch]){
      if (lastNotePlaying[ch] < 128){
        midiSendNoteOff(mch, lastNotePlaying[ch], 0);
      }
      noteOffTick[ch] = 0;
      lastNotePlaying[ch] = 255;
    }

    // 1b) Process pure-tick Ratchet Note-Ons
    if (ratchetIntervalTicks[ch] > 0 && absoluteTickCounter >= ratchetNextTick[ch]) {
      if (absoluteTickCounter < ratchetEndTick[ch]) {
        // Fire next ratchet
        midiSendNoteOn(mch, ratchetPitch[ch], 100);
        lastNotePlaying[ch] = ratchetPitch[ch];
        // Schedule its crisp note-off
        uint32_t offOffset = ratchetIntervalTicks[ch] / 2;
        if (offOffset == 0) offOffset = 1;
        noteOffTick[ch] = absoluteTickCounter + offOffset;
        // Schedule next hit
        ratchetNextTick[ch] += ratchetIntervalTicks[ch];
      } else {
        ratchetIntervalTicks[ch] = 0; // Burst finished
      }
    }
  }

  // 2) Advance the sequencer step using PPQN counting
  midiStepTickCounter++;
  if (midiStepTickCounter >= 6){
    midiStepTickCounter = 0;
    stepAdvanceRequested = true;
  }
  microClock.Tick(absoluteTickCounter,stampMicros,midiStepTickCounter==0,external);
}

// Small static wrapper to keep ISR tiny
static void internalClockTickWrapper(){ if (SimpleSequencer::instancePtr) SimpleSequencer::instancePtr->internalClockTick(micros(),false); }

// ── Microtiming lanes (see include/MicroTiming.h) ─────────────────────────
// KICK = rows playing the Kick Seed (MIDI 15); ACID = every other row routed
// to the Acid Seed's MIDI 12..14, plus the kick-follower off-bass on MIDI 12.
uint8_t SimpleSequencer::timingGroup(uint8_t ch) const {
  if(ch>=NUM_CHANNELS)return TG_NONE;
  if(kickSeedRow(ch))return TG_KICK;
  const uint8_t m=outputMidiChannel(ch);
  return (m>=softsynth::CHANNEL && m<softsynth::CHANNEL+softsynth::CHANNEL_COUNT)?TG_ACID:TG_NONE;
}

bool SimpleSequencer::laneWanted(uint8_t g) const {
  if(g>=TG_COUNT)return false;
  if(microtiming::OffsetUs(microTimeUi[g])!=0)return true;
  return g==TG_KICK && (kickRollHeld || kickRoll.Busy());
}

// The position the step advance in runEngine() will produce next. Must stay
// in step with it (currentStep wrap, then motifpages::nextBar on the bar).
SimpleSequencer::PlayPos SimpleSequencer::nextPlayPos(PlayPos p) const {
  p.step=(uint16_t)((p.step+1)%NUM_STEPS);
  if(p.step==0)p.page=motifpages::nextBar(p.page);
  return p;
}

// Transport start (lanes still owe step 0) or continue (current step played).
// Called with the position counters already reset; safe from loop() and ISR.
void SimpleSequencer::microStart(uint32_t nowMicros,bool external,bool resume){
  uint32_t mask;__asm__ volatile("mrs %0, primask":"=r"(mask)::"memory");__disable_irq();
  float eff=(float)bpm*(external?1.f:rateCurrent);
  if(eff<1.f)eff=1.f;
  microClock.Start(nowMicros,absoluteTickCounter,(uint32_t)(2500000.0f/eff),0);
  microPosCur.step=currentStep;microPosCur.page=globalPage;microPosPrev=microPosCur;
  kickRoll.Reset();
  // A fresh start resets the tick counter: drop ratchets scheduled before it.
  if(!resume)for(uint8_t ch=0;ch<NUM_CHANNELS;++ch)ratchetIntervalTicks[ch]=0;
  for(uint8_t g=0;g<TG_COUNT;++g){
    microLanePos[g]=microPosCur;
    if(!laneWanted(g)){microLane[g].Disarm();continue;}
    // The first step is never early: an early lane plays it at the next poll.
    if(resume)microLane[g].Arm(absoluteTickCounter+1u,true,0);
    else microLane[g].Arm(absoluteTickCounter,false,0);
  }
  __asm__ volatile("msr primask, %0"::"r"(mask):"memory");
}

// Transport stop: pending shifted events are dropped (the stop paths silence
// every sounding note themselves).
void SimpleSequencer::microStop(){
  uint32_t mask;__asm__ volatile("mrs %0, primask":"=r"(mask)::"memory");__disable_irq();
  microClock.Stop();kickRoll.Reset();
  for(uint8_t g=0;g<TG_COUNT;++g)microLane[g].Disarm();
  __asm__ volatile("msr primask, %0"::"r"(mask):"memory");
}

// Engine ISR, after the master step advance of this poll.
void SimpleSequencer::serviceMicroLanes(uint32_t nowMicros){
  if(!isRunning || !microClock.running)return;
  for(uint8_t g=0;g<TG_COUNT;++g){
    microtiming::Lane& lane=microLane[g];
    const bool want=laneWanted(g);
    if(!lane.active){
      if(!want)continue;
      // Take over from the master path after everything it has played.
      lane.Arm(microClock.tick+1u,true,microClock.serial);
      microLanePos[g]=microPosCur;
    }
    // A lane being handed back drains at offset 0 until it is in step.
    const int32_t offset=want?microtiming::OffsetUs(microTimeUi[g]):0;
    lane.Service(microClock,nowMicros,offset,[&](uint32_t n){microLaneTick(g,n);});
    if(!want && lane.Synced(microClock))lane.Disarm();
  }
}

// One replayed master tick for group g: what internalClockTick() and the step
// advance would have done for its rows, in the same order.
void SimpleSequencer::microLaneTick(uint8_t g,uint32_t n){
  microServicingGroup=(int8_t)g;microServicingTick=n;
  if(g==TG_ACID && kickOffbassOffTick && n>=kickOffbassOffTick){
    if(kickOffbassPlaying<128)midiSendNoteOff(softsynth::CHANNEL,kickOffbassPlaying,0);
    kickOffbassPlaying=255;kickOffbassOffTick=0;
  }
  for(uint8_t ch=0;ch<NUM_CHANNELS;++ch){
    if(timingGroup(ch)!=g)continue;
    const uint8_t mch=outputMidiChannel(ch);
    if(noteOffTick[ch]>0 && n>=noteOffTick[ch]){
      if(lastNotePlaying[ch]<128)midiSendNoteOff(mch,lastNotePlaying[ch],0);
      noteOffTick[ch]=0;lastNotePlaying[ch]=255;
    }
    if(ratchetIntervalTicks[ch]>0 && n>=ratchetNextTick[ch]){
      // While pad 10 is rolling, the roll is the kick's ratchet: a step
      // ratchet firing as well would double a roll hit on the same tick.
      if(g==TG_KICK && kickRoll.state==2)ratchetIntervalTicks[ch]=0;
      else if(n<ratchetEndTick[ch]){
        midiSendNoteOn(mch,ratchetPitch[ch],100);
        lastNotePlaying[ch]=ratchetPitch[ch];
        uint32_t offOffset=ratchetIntervalTicks[ch]/2;
        if(offOffset==0)offOffset=1;
        noteOffTick[ch]=n+offOffset;
        ratchetNextTick[ch]+=ratchetIntervalTicks[ch];
      }else ratchetIntervalTicks[ch]=0;
    }
  }
  if(g==TG_KICK)kickRoll.Hold(kickRollHeld);
  bool patternKick=false;
  uint32_t serial=0;
  if(microClock.Boundary(n,serial) && microLane[g].ClaimStep(serial)){
    const uint32_t master=microClock.serial;
    // A lane is at most one step from the master (MAX_LEAD/MAX_LAG < 6).
    const PlayPos pos=serial==master?microPosCur
                     :int32_t(serial-master)>0?nextPlayPos(microPosCur):microPosPrev;
    microLanePos[g]=pos;
    patternKick=microLaneStep(g,pos);
    if(g==TG_KICK)kickRoll.Boundary(pos.step%4u==0u);
  }
  // Pad-10 roll: a hit that lands on a pattern kick is that kick.
  if(g==TG_KICK && kickRoll.Advance() && !patternKick)fireKickRollHit();
  microServicingGroup=-1;
}

// One step for group g, played at the lane's position. The position counters
// are swapped in for the duration (we are inside the engine ISR, so nothing
// else reads them meanwhile) so playIdx()/localStep()/triggerChannel() resolve
// exactly as they do on the master path. Returns whether a kick note went out.
bool SimpleSequencer::microLaneStep(uint8_t g,const PlayPos& pos){
  const uint16_t savedStep=currentStep;const uint8_t savedPage=globalPage;
  currentStep=pos.step;globalPage=pos.page;
  bool fired=false;
  // Kick knob loops follow the kick's own (shifted) step, so their CCs keep
  // the same relation to the hit as at 0 ms.
  if(g==TG_KICK){laneStepPending=currentStep;laneStepDirty=true;}
  if(g==TG_KICK)clearKickOffbassSlot(currentStep);
  else triggerKickOffbass(currentStep);
  // Pad 1 + pad 10: only the roll sounds (the Seed's own mute would also
  // swallow the roll's MIDI hits, so the pattern kicks are skipped here).
  const bool rollOnly=g==TG_KICK && kickRollHeld && kickHeldButtonDown[0];
  for(uint8_t ch=0;ch<NUM_CHANNELS;++ch){
    if(timingGroup(ch)!=g)continue;
    if(g==TG_ACID && ch==4 && kickOffbassJustTriggered)continue;
    if(rollOnly)continue;
    if(isStepActive(ch,playIdx(ch,localStep(ch)))){
      triggerFired=false;triggerChannel(ch);
      fired|=triggerFired;
    }
  }
  if(g==TG_KICK){
    const uint8_t nextStep=(uint8_t)((currentStep+1)%NUM_STEPS);
    for(uint8_t ch=0;ch<NUM_CHANNELS;++ch)if(timingGroup(ch)==TG_KICK)updateKickFillCC(ch,nextStep);
  }
  currentStep=savedStep;globalPage=savedPage;
  return fired;
}

// A roll hit is an ordinary kick trigger of the kick row at the lane's
// current step (same packet, UART path and offset), minus fill gating,
// ratchets and the off-bass cache.
void SimpleSequencer::fireKickRollHit(){
  uint8_t ch=kickRow;
  if(!kickSeedRow(ch)){
    ch=NUM_CHANNELS;
    for(uint8_t c=0;c<NUM_CHANNELS;++c)if(kickSeedRow(c)){ch=c;break;}
    if(ch>=NUM_CHANNELS)return;
  }
  const uint16_t savedStep=currentStep;const uint8_t savedPage=globalPage;
  currentStep=microLanePos[TG_KICK].step;globalPage=microLanePos[TG_KICK].page;
  kickRollTrigger=true;triggerChannel(ch);kickRollTrigger=false;
  currentStep=savedStep;globalPage=savedPage;
}

// Engine runs at 250 us from hardware timer. It processes incoming MIDI bytes,
// handles external/internal clock state, advances steps when requested, and
// services scheduled note-offs. This function is intentionally minimal and
// avoids USB Serial printing to keep timing deterministic.
void SimpleSequencer::runEngine(){
  const uint32_t engineStartCycles=ARM_DWT_CYCCNT;
  // Use micros() for timing inside the engine to avoid reliance on millis()
  uint32_t nowMicros = micros();
  uint32_t nowMs = nowMicros / 1000;

  // 0) Advance rate-ramp envelope. Smoothly interpolates rateCurrent from
  // rateRampFrom toward rateTarget over rateRampDurMs (linear).
  if (rateRamping){
    uint32_t elapsed = nowMs - rateRampStartMs;
    float prevRate = rateCurrent;
    if (elapsed >= rateRampDurMs){
      rateCurrent = rateTarget;
      rateRamping = false;
    } else {
      float t = (float)elapsed / (float)rateRampDurMs;
      rateCurrent = rateRampFrom + (rateTarget - rateRampFrom) * t;
    }
    // Update timer interval if the internal clock is driving playback and
    // rate actually changed meaningfully (avoid hammering update()).
    if (!externalMidiClockActive && midiTimerRunning && fabsf(rateCurrent - prevRate) > 0.001f){
      float eff = (float)bpm * rateCurrent;
      if (eff < 1.0f) eff = 1.0f;
      uint32_t interval = (uint32_t)(2500000.0f / eff);
      midiClockTimer.update(interval);
    }
  }

  // Sync-only RX. Drain and discard all non-realtime data, including SysEx:
  // no channel parser, remote notes, CC, gate or slide handling.
  unsigned rxBudget=8; // >2x full wire rate at a 1 ms service interval
  while (rxBudget-- && MIDI_SERIAL.available() > 0){
    uint8_t b = MIDI_SERIAL.read();
    if(!midiwire::IsSync(b))continue;
    midiSendByte(b); // forward before generating this tick's local notes
    if (b == 0xF8){
      externalMidiClockActive = true;
      lastExternalClockMillis = nowMs;
      if (midiTimerRunning){ midiClockTimer.end(); midiTimerRunning = false; }
      // update timestamp window for BPM calculation
      uint32_t currentMicros = nowMicros;
      tickTimestamps[tickIndex] = currentMicros;
      if (validTicks < BPM_TICK_WINDOW) {
        validTicks++;
      } else {
        uint8_t oldestIndex = (tickIndex + 1) % BPM_TICK_WINDOW;
        uint32_t elapsedMicros = currentMicros - tickTimestamps[oldestIndex];
        if (elapsedMicros > 0){
          float calculatedBpm = 120000000.0f / (float)elapsedMicros;
          smoothedBpm = (smoothedBpm * 0.40f) + (calculatedBpm * 0.60f);
          bpm = (uint32_t)(smoothedBpm + 0.5f);
        }
      }
      tickIndex = (tickIndex + 1) % BPM_TICK_WINDOW;
      // Clock is forwarded even while stopped; do not emit stopped ratchets.
      if(isRunning)internalClockTick(nowMicros,true);
    }
    else if (b == 0xFA){
      // MIDI Start
      externalMidiClockActive = true;
      lastExternalClockMillis = nowMs;
      midiStepTickCounter = 0; validTicks = 0; tickIndex = 0;
      absoluteTickCounter = 0;stepAdvanceRequested=false;
      if (midiTimerRunning){ midiClockTimer.end(); midiTimerRunning = false; }
      // start playback
      isRunning = true;
      currentStep = 0;
      globalPage = 0;
      microStart(nowMicros,true,false);
      // immediately trigger steps at position 0
      if(kickOffbassPlaying<128)midiSendNoteOff(softsynth::CHANNEL,kickOffbassPlaying,0);
      kickOffbassPlaying=255;kickOffbassOffTick=0;
      for(uint8_t i=0;i<4;++i)kickOffbassValid[i]=false;
      for (uint8_t ch=0; ch<NUM_CHANNELS; ch++){
        bool isActive = isStepActive(ch, playIdx(ch, localStep(ch)));
        if (isActive && !laneOwns(ch)) triggerChannel(ch);
      }
    }
    else if (b == 0xFB){
      // MIDI Continue
      externalMidiClockActive = true;
      lastExternalClockMillis = nowMs;
      if (midiTimerRunning){ midiClockTimer.end(); midiTimerRunning = false; }
      // resume without resetting position
      if(!isRunning)microStart(nowMicros,true,true);
      isRunning = true;
    }
    else if (b == 0xFC){
      // MIDI Stop
      externalMidiClockActive = true;
      lastExternalClockMillis=nowMs;
      if (midiTimerRunning){ midiClockTimer.end(); midiTimerRunning = false; }
      isRunning = false;
      microStop();
      // silence any playing notes immediately
      for (uint8_t ch=0; ch<NUM_CHANNELS; ch++){
        if (lastNotePlaying[ch] < 128){ midiSendNoteOff(outputMidiChannel(ch), lastNotePlaying[ch], 0); lastNotePlaying[ch] = 255; }
        noteOffTick[ch] = 0;ratchetIntervalTicks[ch]=0;
      }
      if(kickOffbassPlaying<128)midiSendNoteOff(softsynth::CHANNEL,kickOffbassPlaying,0);
      kickOffbassPlaying=255;kickOffbassOffTick=0;
      for(uint8_t i=0;i<4;++i)kickOffbassValid[i]=false;
      // reset metronome counters on external Stop
      midiStepTickCounter = 0;
      stepAdvanceRequested = false;
      absoluteTickCounter = 0;
    }
    else {
      // other MIDI bytes ignored by engine to keep it tight
    }
  }

  retryMidiNoteOffs();

  // 2) Detect loss of external clock and fall back to internal timer if needed
  if (externalMidiClockActive){
    if ((nowMs - lastExternalClockMillis) > 2000){
      externalMidiClockActive = false;
      midiStepTickCounter = 0;
      validTicks = 0; tickIndex = 0;
      // The step grid restarts here; re-sync the microtiming lanes to it so
      // an early lane cannot be left holding a step the new grid still owes.
      if (isRunning) microStart(nowMicros, false, true);
      // restart internal hardware timer if needed
      if (isRunning && !midiTimerRunning){
        float eff = (float)bpm * rateCurrent;
        if (eff < 1.0f) eff = 1.0f;
        uint32_t interval = (uint32_t)(2500000.0f / eff);
        midiClockTimer.begin(sendClockISR, interval);
        midiTimerRunning = true;
      }
    }
  }

  // 3) Advance step when requested (set by internalClockTick)
  if (stepAdvanceRequested){
    stepAdvanceRequested = false;
    if (isRunning){
      currentStep = (currentStep + 1) % NUM_STEPS;
      // Record/replay of the kick motion lane happens in loop(), so the kick
      // controller's MIDI queue is never touched from this ISR.
      if (!microLane[TG_KICK].active){
        laneStepPending = currentStep;
        laneStepDirty = true;
      }
      if (currentStep == 0){
        // Just wrapped a full 16-step bar. Wraps at 12 (lcm of 1..4) so every
        // channel plays its own pages in order (3 pages: 1,2,3,1,...).
        globalPage = motifpages::nextBar(globalPage);
      }
      microPosPrev=microPosCur;microPosCur.step=currentStep;microPosCur.page=globalPage;
      // A microtiming lane plays its own group's part of this step.
      if(!microLane[TG_KICK].active)clearKickOffbassSlot(currentStep);
      // Fire the reserved off-bass before normal synth tracks at the same
      // step, giving MIDI 12 deterministic priority over MIDI 13/14.
      if(!microLane[TG_ACID].active)triggerKickOffbass(currentStep);
      else kickOffbassJustTriggered=false;
      // NOTE: do NOT regenerate machine patterns on page wrap. Random
      // placements (kick extras, spread, ratchet rolls) are baked in when
      // the user touches a knob and stay stable until the next edit.
      // trigger channels that have the step enabled
        for (uint8_t ch=0; ch<NUM_CHANNELS; ch++){
          // At the follower offbeat, its kick-derived pitch owns the MIDI-12
          // event; don't retrigger the voice with the row's note at that edge.
          if(ch==4&&kickOffbassJustTriggered)continue;
          if(laneOwns(ch))continue;
          bool isActive = isStepActive(ch, playIdx(ch, localStep(ch)));
          if (isActive) triggerChannel(ch);
        }
        // Pre-send the NEXT step's kick BPF amount. The Daisy smooths the send
        // over roughly 7 ms, so sending it just before the note-on left the
        // filter mid-transition across the transient and a fill's setting bled
        // into the following hit. A whole step of lead time settles it.
        {
          uint8_t nextStep = (uint8_t)((currentStep + 1) % NUM_STEPS);
          for (uint8_t ch=0; ch<NUM_CHANNELS; ch++){
            if (isKickChannel(ch) && !laneOwns(ch)) updateKickFillCC(ch, nextStep);
          }
        }
    }
  }

  // Shifted (KICK TIME / ACID TIME) and pad-10 roll events.
  serviceMicroLanes(nowMicros);

  // Note-offs are now handled in `internalClockTick()` on MIDI ticks.
  const uint32_t engineCycles=ARM_DWT_CYCCNT-engineStartCycles;
  if(engineCycles>midiEngineMaxCycles)midiEngineMaxCycles=engineCycles;
  if(engineCycles>150000u)++midiEngineOverruns; // 250 us at 600 MHz
}

void SimpleSequencer::triggerChannel(uint8_t ch,uint8_t stepOverride,uint8_t pageOffset){
  // 1. THE NORMAL MUTE & FILL BLOCK — per-step values resolve via playIdx()
  if (muted[ch]) return;
  if (gestaltRow(ch)) return; // EXT RADS: row 7's steps send no MIDI at all
  if(acidTriggerBlockHeld&&synthMachine(ch)&&!isKickChannel(ch))return;
  // A normal row-5 note can take over the mono MIDI-12 voice from a still
  // sounding kick follower; cancel its pending release before retriggering.
  if(ch==4&&kickOffbassPlaying<128){
    midiSendNoteOff(softsynth::CHANNEL,kickOffbassPlaying,0);
    kickOffbassPlaying=255;kickOffbassOffTick=0;
  }
  const uint8_t step=stepOverride==255?(uint8_t)currentStep:stepOverride;
  const uint8_t pageCount=numPages[ch]?numPages[ch]:1;
  const uint8_t page=(uint8_t)((globalPage+pageOffset)%pageCount);
  uint16_t pIdx = uint16_t(page)*NUM_STEPS + (step%NUM_STEPS);
  uint8_t fstate = fillState[ch][pIdx];
  if (fstate == 1 && !fillModeActive && !kickRollTrigger) return;
  if (fstate == 2 && fillModeActive && !kickRollTrigger) return;
  // Any KICK row on MIDI 15 plays the Kick Seed (not only row 4).
  const bool kickSeed=kickSeedRow(ch);
  if(kickSeed){kickRow=ch;syncKickHeldControls(ch);}
  chTrigMs[ch] = millis(); // CV TRIG mode + screen-2 flash follow real triggers
  uint8_t p = pitch[ch][pIdx];
  if (p == 255) p = channelPitch[ch];
  uint8_t note = (uint8_t)constrain((int)p + notesLaneOffset(ch, NL_PITCH,step), 0, 127);
  if(kickSeed){
    applyKickProgression(note);
    if(kickPresetInitialized){
      uint8_t layerMode=kickCueLayerHeld?2:kickPreviousLayerHeld?1:0;
      KickPreset layer=layerMode==2?kickCuePreset:kickPreviousPreset;
      layer.note=(uint8_t)constrain((int)layer.note+kickStepOffset,0,127);
      sendKickOverlay(layerMode,layer);
    }
  }
  if(kickSeed&&kickHeldPitchActive)note=(uint8_t)constrain((int)note+1,0,127);

  uint8_t vel = stepVelocity[ch][pIdx];
  if (vel == 255){
    vel = channelVelocity[ch];
    // Random velocity is rolled once per pattern and held, so a bar keeps its
    // shape instead of shimmering. Stored as an offset, so moving the channel
    // velocity carries the whole shape with it. P-locked steps keep theirs.
    if (randomVelEnabled[ch]){
      vel = (uint8_t)constrain((int)vel + bakedVelOffset[ch][pIdx], 0, 127);
    }
  }
  vel = (uint8_t)constrain((int)vel + notesLaneOffset(ch, NL_VELOCITY,step), 0, 127);
  // Preserve the established per-step tail-tune source, but carry it in the
  // committed CC packet so the Seed receives every kick setting before its
  // fixed-key trigger. Keep the actual note velocity unchanged.
  const uint8_t tailTune=vel;
  if (isKickChannel(ch) && vel < 1){
    queueFillCC(4, 0);
    fillCCPending[4] = false;
    vel = 1;
  }
  // Slide-all (Function + Fill) forces slide on the active channel.
  bool slideNow = stepSlide[ch][pIdx] || encoderSlideHold ||
                  (slideAllHold && ch == selectedChannel);
  uint8_t mch = outputMidiChannel(ch);

  if(kickSeed){
    const uint8_t cc[5]={softsynth::KICK_NEXT_PITCH,softsynth::KICK_NEXT_DECAY,
                         softsynth::KICK_NEXT_SHAPE,softsynth::KICK_NEXT_SWEEP,
                         softsynth::KICK_NEXT_TAIL};
    const KickPreset& hitPreset=kickCueSwapHeld?kickCuePreset:kickCurrentPreset;
    const uint8_t values[5]={note,hitPreset.decay,hitPreset.shape,
                             hitPreset.sweep,tailTune};
    uint32_t irqState;
    __asm__ volatile ("mrs %0, primask" : "=r" (irqState) :: "memory");
    __disable_irq();
    // Reserve the full preset packet plus note-off/note-on (and a queued
    // defensive note-off) before writing its first byte. A partial packet is
    // never committed.
    bool packetReady=MIDI_SERIAL.availableForWrite()>=30;
    for(uint8_t i=0;i<5&&packetReady;++i)
      if(!midiSendMessage(0xB0|softsynth::KICK_CHANNEL,cc[i],values[i],false)){
        packetReady=false;break;
      }
    if(packetReady)
      packetReady=midiSendMessage(0xB0|softsynth::KICK_CHANNEL,
                                  softsynth::KICK_NEXT_COMMIT,127,false);
    __asm__ volatile ("msr primask, %0" :: "r" (irqState) : "memory");
    (void)packetReady; // On TX pressure the Seed safely retains its last committed preset.
  }

  // Safety net only: the value for this step was already pre-sent a step
  // early (see the step-advance), so this normally dedupes to nothing.
  if (isKickChannel(ch)) updateKickFillCC(ch, step);
  // Per-hit kick shape: the Daisy latches these at its next note-on, so they
  // go out just ahead of it. Queued from the ISR the same way as CC47.
  if (isKickChannel(ch)) updateKickShapeCC(ch, step);

  // 2. THE MONOSYNTH LEGATO MAGIC — route to per-channel MIDI Out
  static bool prevSlide[NUM_CHANNELS] = {false};
  // A fixed-key kick trigger must always send note-off before note-on. The
  // synth slide ordering (note-on then old-note-off) would silence the new
  // kick now that every hit uses the same MIDI key.
  bool isSlidingIntoThis = !kickSeed && prevSlide[ch] && lastNotePlaying[ch]<128;
  const uint8_t midiNote=kickSeed?60:note;

  if (synthMachine(ch)){
    sendAcidCC(ch,softsynth::ENGINE,audioMachine[ch]==AM_SCREECH?64:audioMachine[ch]==AM_HOOVER?127:0);
    // The acid Seed consumes this edge as the 303's slide gate. Velocity is
    // deliberately left as MIDI velocity so accent remains per step.
    sendAcidCC(ch,29,isSlidingIntoThis?127:0);
  }

  if (lastNotePlaying[ch] < 128) {
    if (isSlidingIntoThis) {
      midiSendNoteOn(mch, midiNote, vel);
      if(!synthMachine(ch) || midiNote!=lastNotePlaying[ch])midiSendNoteOff(mch, lastNotePlaying[ch], 0);
    } else {
      midiSendNoteOff(mch, lastNotePlaying[ch], 0);
      midiSendNoteOn(mch, midiNote, vel);
    }
  } else {
    midiSendNoteOn(mch, midiNote, vel);
  }

  lastNotePlaying[ch] = midiNote;
  triggerFired = true;
  prevSlide[ch] = slideNow;

  // Cache the actual channel-15 kick key and its TUNE setting only when a
  // real kick trigger made it through mute/fill/step gating. MIDI 12 follows
  // this settled tail pitch one octave up two sixteenths later.
  if(isKickChannel(ch) && outputMidiChannel(ch)==softsynth::KICK_CHANNEL &&
     (step&3u)==0u && !fillModeActive && !kickRollTrigger){
    const uint8_t slot=step>>2;
    if(slot<4){
      const float tune=tailTune<=64 ? (float(tailTune)-64.f)/64.f
                                   : (float(tailTune)-64.f)/63.f;
      const float semitones=12.f*tune*fabsf(tune);
      float shape=float(kickPerformance.state().kickShape)*(5.f/127.f);
      if(shape>1.f)shape=1.f;
      const float character=shape*shape*(3.f-2.f*shape);
      kickOffbassDepth[slot]=semitones*character;
      kickOffbassTmod[slot]=kickTailMod[ch];
      kickOffbassNote[slot]=note;
      kickOffbassValid[slot]=true;
    }
  }

  // 3. RATCHET & GATE LENGTH
  uint8_t lenIdx = noteLen[ch][pIdx];
  if (lenIdx == 255){
    lenIdx = noteLenIdx[ch];
    // Random gate only affects notes that follow the channel default, leaving
    // per-step (p-locked) gate lengths fixed. Full 1/32..1 range.
    if (randomGateEnabled[ch]) lenIdx = (uint8_t)random(0, (int)NOTE_LEN_COUNT);
  }
  if (isKickChannel(ch)){
    // The Daisy ignores gate, and on a kick channel pot 5 and its lane drive
    // TAIL MOD instead, so the note length is simply a fixed 1/16.
    lenIdx = NOTE_LEN_DEFAULT_IDX;
  } else {
    int shifted = (int)lenIdx + notesLaneOffset(ch, NL_GATE,step);
    lenIdx = (uint8_t)constrain(shifted, 0, (int)NOTE_LEN_COUNT - 1);
  }

  uint8_t rIdx = stepRatchet[ch][pIdx];
  // Merge machine-driven ratchets (e.g., kick fill notes) with user P-Locks
  if (trigMachine[ch] != TM_OFF){
    uint8_t mr = machineRatchet[ch][step];
    if (mr > rIdx) rIdx = mr;
  }
  if (kickRollTrigger) rIdx = 0; // a roll hit is a single hit
  // Ticks count on the replaying microtiming lane when one is playing.
  const uint32_t tickNow = microServicingGroup >= 0 ? microServicingTick : absoluteTickCounter;
  if (rIdx > 0) {
    const uint8_t rTicks[] = {0, 6, 4, 3, 2, 1};
    uint8_t ticksPerHit = rTicks[rIdx];

    ratchetIntervalTicks[ch] = ticksPerHit;
    ratchetNextTick[ch] = tickNow + ticksPerHit;
    ratchetEndTick[ch] = tickNow + 6; 
    // Kick ratchets reuse the Seed's committed preset and fixed trigger key;
    // sending the pattern pitch here would bypass the CC preset protocol.
    ratchetPitch[ch] = kickSeed ? midiNote : note;
    uint32_t offOffset = ticksPerHit / 2;
    if (offOffset == 0) offOffset = 1;
    noteOffTick[ch] = tickNow + offOffset;


  } else {
    // Normal single-hit logic
    ratchetIntervalTicks[ch] = 0;
    uint32_t ticks = noteLenTicks[lenIdx];
    uint32_t gateLength;

    if (slideNow) {
      gateLength = (ticks < 7) ? 7 : (ticks + 1);
    } else {
      gateLength = (ticks > 1) ? (ticks - 1) : 1;
    }
    noteOffTick[ch] = tickNow + gateLength;


  }
}

// CV/Gate functions removed; using MIDI out only

void SimpleSequencer::drawDisplay(){
  // Transport splash — overlays everything else for ~600ms after a play/stop edge
  uint32_t nowMs = millis();
  if (transportAnimEndMs && nowMs < transportAnimEndMs){
    // Full-screen inverse splash so it's unmistakable
    display.clearDisplay();
    display.fillRect(0, 0, 128, 64, SH110X_WHITE);
    // Icon on the left, text fits within the right side (4 chars * 18px = 72px).
    // Cursor at x=54 puts visible glyphs in 54..120, well inside 128.
    if (transportAnimIsPlay){
      display.fillTriangle(12, 12, 46, 32, 12, 52, SH110X_BLACK);
      display.setTextColor(SH110X_BLACK);
      display.setTextSize(3);
      display.setCursor(54, 22);
      display.print("PLAY");
    } else {
      display.fillRect(14, 16, 32, 32, SH110X_BLACK);
      display.setTextColor(SH110X_BLACK);
      display.setTextSize(3);
      display.setCursor(54, 22);
      display.print("STOP");
    }
    oledFlush(display);
    return;
  } else if (transportAnimEndMs && nowMs >= transportAnimEndMs){
    transportAnimEndMs = 0;
  }

  // Fill-mark splash — shows clearly which step was just toggled
  if (fillAnimEndMs && nowMs < fillAnimEndMs){
    display.clearDisplay();
    display.drawRect(0, 0, 128, 64, SH110X_WHITE);
    display.setTextColor(SH110X_WHITE);
    display.setTextSize(2);
    display.setCursor(8, 6);
    display.print("STEP "); display.print(fillAnimStep + 1);
    display.setTextSize(3);
    display.setCursor(8, 30);
    display.print(fillAnimSet ? "FILL" : "NORM");
    if (fillAnimSet){
      display.setTextSize(1);
      display.setCursor(80, 38);
      display.print("on FILL");
      display.setCursor(80, 48);
      display.print("only");
    }
    oledFlush(display);
    return;
  } else if (fillAnimEndMs && nowMs >= fillAnimEndMs){
    fillAnimEndMs = 0;
  }

  // Mute toggle splash
  if (muteAnimEndMs && nowMs < muteAnimEndMs){
    display.clearDisplay();
    display.drawRect(0, 0, 128, 64, SH110X_WHITE);
    display.setTextColor(SH110X_WHITE);
    display.setTextSize(2);
    display.setCursor(8, 6);
    display.print("CH "); display.print(muteAnimCh + 1);
    display.setTextSize(3);
    display.setCursor(8, 30);
    display.print(muteAnimMuted ? "MUTE" : "ON");
    if (muteAnimMuted){
      // Strikethrough decorate
      display.drawLine(8, 44, 80, 44, SH110X_WHITE);
    }
    oledFlush(display);
    return;
  } else if (muteAnimEndMs && nowMs >= muteAnimEndMs){
    muteAnimEndMs = 0;
  }

  // Clear-track splash
  if (clearAnimEndMs && nowMs < clearAnimEndMs){
    display.clearDisplay();
    display.fillRect(0, 0, 128, 64, SH110X_WHITE);
    display.setTextColor(SH110X_BLACK);
    display.setTextSize(3);
    display.setCursor(8, 8);
    display.print("CLEAR");
    display.setTextSize(2);
    display.setCursor(8, 40);
    display.print("CH "); display.print(clearAnimCh + 1);
    oledFlush(display);
    return;
  } else if (clearAnimEndMs && nowMs >= clearAnimEndMs){
    clearAnimEndMs = 0;
  }

  // Page splash: Function + Page (page count) or a Page tap / Function +
  // step 1..4 (edit page). Four boxes: enabled pages outlined, the edit page
  // filled, disabled pages a dot.
  if (pageAnimEndMs && (int32_t)(nowMs - pageAnimEndMs) < 0){
    const uint8_t pc = pageAnimCh < NUM_CHANNELS ? pageAnimCh : 0;
    const uint8_t np = motifpages::clampPages(numPages[pc]);
    display.clearDisplay();
    display.drawRect(0, 0, 128, 64, SH110X_WHITE);
    display.setTextColor(SH110X_WHITE);
    display.setTextSize(2);
    display.setCursor(8, 6);
    display.print("CH "); display.print(pc + 1);
    display.setTextSize(1);
    display.setCursor(70, 10);
    if (pageAnimCount){ display.print(np); display.print(np == 1 ? " PAGE" : " PAGES"); }
    else { display.print("EDIT P"); display.print(editPage[pc] + 1); }
    for (uint8_t pg = 0; pg < MAX_PAGES; pg++){
      const int bx = 8 + pg * 29, by = 30;
      if (pg >= np){ display.drawPixel(bx + 12, by + 11, SH110X_WHITE); continue; }
      const bool isEdit = (pg == editPage[pc]);
      if (isEdit) display.fillRect(bx, by, 25, 22, SH110X_WHITE);
      else display.drawRect(bx, by, 25, 22, SH110X_WHITE);
      display.setTextSize(2);
      display.setTextColor(isEdit ? SH110X_BLACK : SH110X_WHITE);
      display.setCursor(bx + 7, by + 4);
      display.print(pg + 1);
    }
    oledFlush(display);
    return;
  } else if (pageAnimEndMs){
    pageAnimEndMs = 0;
  }

  // Function + Pot1 BPM splash: shows current BPM while editing
  if (bpmFocusEndMs && nowMs < bpmFocusEndMs){
    display.clearDisplay();
    display.drawRect(0, 0, 128, 64, SH110X_WHITE);
    display.setTextColor(SH110X_WHITE);
    display.setTextSize(2);
    display.setCursor(8, 6);
    display.print("BPM");
    display.setTextSize(4);
    display.setCursor(8, 28);
    display.print(bpm);
    oledFlush(display);
    return;
  } else if (bpmFocusEndMs && nowMs >= bpmFocusEndMs){
    bpmFocusEndMs = 0;
  }

  // Channel-held focus: shows the channel's mute state and MIDI Out channel
  if (heldChannel >= 0 && heldChannel < (int)NUM_CHANNELS){
    display.clearDisplay();
    display.drawRect(0, 0, 128, 64, SH110X_WHITE);
    display.setTextColor(SH110X_WHITE);
    display.setTextSize(2);
    display.setCursor(8, 4);
    display.print("CH "); display.print(heldChannel + 1);
    display.setTextSize(1);
    display.setCursor(70, 4);
    display.print(muted[heldChannel] ? "MUTED" : "ON");
    display.setCursor(8, 28);
    display.print("MIDI OUT");
    display.setTextSize(3);
    display.setCursor(8, 40);
    display.print("ch ");
    display.print((int)outputMidiChannel(heldChannel) + 1);
    display.setTextSize(1);
    display.setCursor(78, 56);
    display.print("(Pot1)");
    oledFlush(display);
    return;
  }

  if (gestaltRadsPage() || gestaltPumpPage()){ drawGestaltView(display, false); return; }
  if (activeMenu == 1){ drawNotesView(); return; }
  if (activeMenu == 2){
    if(synthMachine(selectedChannel))drawSynthFxView();else drawEuclidView();
    return;
  }
  if (activeMenu == 3){ drawStepVisualiser(); return; }
  if (activeMenu == 4){ drawTrigMachineView(); return; }
  if (activeMenu == 6){ if(acidCompPage())drawAcidCompView();else if(synthMachine(selectedChannel))drawAcidView();else drawAnalogView(); return; }

  display.clearDisplay();

  uint32_t now = millis();
  bool focused = (focusEncoder != 0) && ((now - lastEncoderMoveTime) < focusTimeout);

  // Global visual for Encoder 3 held slide-all
  if (encoderSlideHold) {
    display.setTextSize(2);
    display.setTextColor(SH110X_WHITE);
    display.setCursor(16, 24);
    display.print("SLIDE ALL");
    oledFlush(display);
    updateLEDs();
    return;
  }


  const char* noteNames[] = {"C","C#","D","D#","E","F","F#","G","G#","A","A#","B"};
  const char* scaleNames[] = {"OFF", "LOC", "DIM", "ATO"};
  const char* ratchetNames[] = {"OFF", "1/16", "1/24", "1/32", "1/48", "1/96"};

  // ── DEBUG MODE ── (disabled: FN+FILL is now the slide-all performance modifier)
  bool debugHold = false;
  if (debugHold){
    drawDebugGrid();
    // Thin status line at top
    display.fillRect(0, 0, 128, 10, SH110X_BLACK);
    display.setTextSize(1);
    display.setTextColor(SH110X_WHITE);
    display.setCursor(2, 1);
    display.print("DEBUG  CH"); display.print(selectedChannel + 1);
    display.setCursor(80, 1);
    display.print("BPM "); display.print(bpm);
    oledFlush(display);
    updateLEDs();
    return;
  }

  // Global Fill indicator (small vertical bar at top-right)
  if (fillModeActive) {
    // Draw a compact white bar to indicate Fill is active without taking space
    display.fillRect(120, 2, 6, 10, SH110X_WHITE);
  }

  // ── FOCUSED ENCODER VIEWS ─────────────────────────────────────
  if (focused){
    uint8_t fe = focusEncoder - 1;

    // ── ENCODER 1 ────────────────────────────────────────────────
    if (fe == 0){
      if (heldStep >= 0){
        // P-LOCK: Full-screen retrig rate
        uint8_t r = stepRatchet[selectedChannel][heldStep];
        display.setTextSize(2);
        display.setTextColor(SH110X_WHITE);
        display.setCursor(4, 2);
        display.print("RETRIG");
        display.setTextSize(1);
        display.setCursor(90, 6);
        display.print("STP "); display.print(heldStep + 1);
        display.setTextSize(4);
        display.setCursor(4, 26);
        display.print(ratchetNames[r]);
      } else {
        // BPM — big
        display.setTextSize(2);
        display.setTextColor(SH110X_WHITE);
        display.setCursor(4, 2);
        display.print("BPM");
        display.setTextSize(4);
        display.setCursor(4, 26);
        display.print(bpm);
      }
      oledFlush(display);
      updateLEDs();
      return;
    }

    // ── ENCODER 2 ────────────────────────────────────────────────
    if (fe == 1){
      if (heldStep >= 0){
        bool startHeld = isStartHeld();
        if (startHeld) {
          // ACCENT UI
          uint8_t v = stepVelocity[selectedChannel][heldStep];
          if (v == 255) v = channelVelocity[selectedChannel];
          display.setTextSize(2); display.setTextColor(SH110X_WHITE);
          display.setCursor(4, 2); display.print("ACCENT");
          display.setTextSize(1); display.setCursor(90, 6);
          display.print("STP "); display.print(heldStep + 1);
          display.setTextSize(4); display.setCursor(4, 26);
          display.print(v);
        } else {
          // PITCH UI
          uint8_t p = pitch[selectedChannel][heldStep];
          if (p == 255) p = channelPitch[selectedChannel];
          display.setTextSize(2); display.setTextColor(SH110X_WHITE);
          display.setCursor(4, 2); display.print("NOTE");
          display.setTextSize(1); display.setCursor(90, 6);
          display.print("STP "); display.print(heldStep + 1);
          display.setTextSize(4); display.setCursor(4, 26);
          display.print(noteNames[p % 12]);
          display.print((p / 12) - 1);
        }
      } else if (euclidEnabled[selectedChannel]){
        // Euclid scale shift — show grid + shift info
        drawDebugGrid();
        display.fillRect(0, 0, 128, 12, SH110X_BLACK);
        display.setTextSize(1);
        display.setTextColor(SH110X_WHITE);
        display.setCursor(2, 2);
        display.print("SHIFT ");
        display.print(noteNames[channelPitch[selectedChannel] % 12]);
        display.print((channelPitch[selectedChannel] / 12) - 1);
        display.setCursor(80, 2);
        display.print("SCL:");
        display.print(scaleNames[euclidScaleMode[selectedChannel] % 4]);
      } else {
        // Channel note — big
        uint8_t cp = channelPitch[selectedChannel];
        display.setTextSize(2);
        display.setTextColor(SH110X_WHITE);
        display.setCursor(4, 2);
        display.print("NOTE");
        display.setTextSize(4);
        display.setCursor(4, 26);
        display.print(noteNames[cp % 12]);
        display.print((cp / 12) - 1);
      }
      oledFlush(display);
      updateLEDs();
      return;
    }

    // ── ENCODER 3 ────────────────────────────────────────────────
    if (fe == 2){
      if (heldStep >= 0){
        bool startHeld = isStartHeld();
        if (startHeld) {
          // SLIDE UI
          display.setTextSize(2); display.setTextColor(SH110X_WHITE);
          display.setCursor(4, 2); display.print("SLIDE");
          display.setTextSize(1); display.setCursor(90, 6);
          display.print("STP "); display.print(heldStep + 1);
          display.setTextSize(4); display.setCursor(4, 26);
          display.print(stepSlide[selectedChannel][heldStep] ? "ON" : "OFF");
        } else {
          // GATE UI
          uint8_t lenIdx = noteLen[selectedChannel][heldStep];
          if (lenIdx == 255) lenIdx = noteLenIdx[selectedChannel];
          display.setTextSize(2); display.setTextColor(SH110X_WHITE);
          display.setCursor(4, 2); display.print("GATE");
          display.setTextSize(1); display.setCursor(90, 6);
          display.print("STP "); display.print(heldStep + 1);
          display.setTextSize(4); display.setCursor(4, 26);
          display.print(noteLenNames[lenIdx]);
        }
      } else {
        // Channel default gate length — big
        display.setTextSize(2);
        display.setTextColor(SH110X_WHITE);
        display.setCursor(4, 2);
        display.print("GATE");
        display.setTextSize(4);
        display.setCursor(4, 26);
        display.print(noteLenNames[noteLenIdx[selectedChannel]]);
      }
      oledFlush(display);
      updateLEDs();
      return;
    }

    // ── ENCODER 4 ────────────────────────────────────────────────
    if (fe == 3){
      if (euclidEnabled[selectedChannel]){
        // Euclid active — show grid + params
        drawDebugGrid();
        display.fillRect(0, 0, 128, 12, SH110X_BLACK);
        display.setTextSize(1);
        display.setTextColor(SH110X_WHITE);
        display.setCursor(2, 2);
        display.print("EUCLID");
        display.setCursor(48, 2);
        display.print("H:"); display.print(pulses[selectedChannel]);
        display.setCursor(80, 2);
        display.print("O:"); display.print(euclidOffset[selectedChannel]);
      } else {
        // Euclid off
        display.setTextSize(2);
        display.setTextColor(SH110X_WHITE);
        display.setCursor(4, 2);
        display.print("EUCLID");
        display.setTextSize(3);
        display.setCursor(4, 28);
        display.print("OFF");
      }
      oledFlush(display);
      updateLEDs();
      return;
    }
  }

  // ── DEFAULT OVERVIEW ──────────────────────────────────────────
  display.setTextColor(SH110X_WHITE, SH110X_BLACK);

  // Row 1: Channel indicator boxes (mute state)
  for (uint8_t c = 0; c < NUM_CHANNELS; c++){
    // 7 channels across 128px: each tab is 17px wide with 1px gap = 125px total
    int bx = 2 + c * 17;
    if (c == selectedChannel){
      display.fillRect(bx, 0, 16, 11, SH110X_WHITE);
      display.setTextColor(SH110X_BLACK, SH110X_WHITE);
    } else {
      if (muted[c]){
        display.drawRect(bx, 0, 16, 11, SH110X_WHITE);
        display.drawLine(bx, 5, bx + 14, 5, SH110X_WHITE);
      } else {
        display.drawRect(bx, 0, 16, 11, SH110X_WHITE);
      }
      display.setTextColor(SH110X_WHITE, SH110X_BLACK);
    }
    display.setTextSize(1);
    display.setCursor(bx + 3, 2);
    display.print(c + 1);
  }
  display.setTextColor(SH110X_WHITE, SH110X_BLACK);

  // Row 2: Channel note + note length (note length slightly smaller)
  uint8_t cp = channelPitch[selectedChannel];
  display.setTextSize(3);
  display.setCursor(4, 16);
  display.print(noteNames[cp % 12]); display.print((cp / 12) - 1);
  // Note length: reduce font to avoid awkward overflow
  display.setTextSize(2);
  display.setCursor(76, 18);
  display.print(noteLenNames[noteLenIdx[selectedChannel]]);

  // Row 3: Euclid status (BPM tucked bottom-right)
  display.setTextSize(1);
  // Place BPM a bit more left to avoid wrapping/overlap
  display.setCursor(84, 44);
  display.print("BPM "); display.print(bpm);

  if (euclidEnabled[selectedChannel]){
    display.setCursor(52, 44);
    display.print("EUC H:"); display.print(pulses[selectedChannel]);
    display.print(" O:"); display.print(euclidOffset[selectedChannel]);
  }

  // Row 4: Scale + P-lock indicator (always show scale)
  display.setCursor(4, 55);
  display.print("SCL:"); display.print(scaleNames[euclidScaleMode[selectedChannel] % 4]);
  if (heldStep >= 0){
    display.setCursor(100, 55);
    display.print("P:"); display.print(heldStep + 1);
    // Show per-step P-Lock VEL and SLD
    uint8_t v = stepVelocity[selectedChannel][heldStep];
    if (v == 255) v = channelVelocity[selectedChannel];
    display.setCursor(4, 55);
    display.print("VEL:"); display.print(v);
    display.setCursor(52, 55);
    display.print("SLD:"); display.print(stepSlide[selectedChannel][heldStep] ? "ON" : "OFF");
  }

  oledFlush(display);
  updateLEDs();
}

// LEDs disabled: no-op implementation so calls are safe during bring-up
void SimpleSequencer::updateLEDs(){
  // LEDs keep following the playhead and edits while the transport runs,
  // as in v1.4.0 (the brief NeoPixel interrupt pause was fine there).

  // One LED per step. Show the active channel's pattern + playhead.
  // Per-channel hue distinguishes which channel is selected.
  // Hues spaced widely to be visually distinct on WS2812s.
  static const uint32_t channelColors[NUM_CHANNELS] = {
    0xFF0000, // CH1 red
    0xFF6000, // CH2 amber
    0xE0D000, // CH3 yellow
    0x00C040, // CH4 green
    0x00B0B0, // CH5 teal
    0x0060FF, // CH6 blue
    0xC000FF  // CH7 magenta
  };
  uint32_t chCol = channelColors[selectedChannel % NUM_CHANNELS];
  uint8_t cr = (chCol >> 16) & 0xFF;
  uint8_t cg = (chCol >> 8) & 0xFF;
  uint8_t cb = chCol & 0xFF;

  // Playhead lights up only when the playback page matches the page the
  // user is currently editing — so editing page 2 while page 1 is playing
  // shows page 2's pattern with no white light moving across.
  uint8_t selCh   = selectedChannel;
  uint8_t playPg  = (numPages[selCh] > 0) ? (uint8_t)(globalPage % numPages[selCh]) : 0;
  bool pageMatchesPlay = (playPg == editPage[selCh]);
  uint8_t lstep = localStep(selCh);

  for (uint8_t s = 0; s < LED_COUNT && s < NUM_STEPS; s++){
    bool active = isStepActive(selCh, editIdx(selCh, s));
    bool isPlayhead = isRunning && pageMatchesPlay && (s == lstep);

    if (isPlayhead){
      ledStrip.setPixelColor(s, ledStrip.Color(255, 255, 255));
    } else if (active){
      ledStrip.setPixelColor(s, ledStrip.Color(cr, cg, cb));
    } else {
      // Dim hint so the grid is visible even at rest
      ledStrip.setPixelColor(s, ledStrip.Color(cr / 16, cg / 16, cb / 16));
    }

    // Decorations for Menu 4 overlay state and fill marks — kept steady so the
    // grid doesn't flash/animate when Fill is held.
    uint16_t eI = editIdx(selCh, s);
    if (activeMenu == 4 && trigMachine[selCh] != TM_OFF){
      uint8_t ov = machineOverlay[selCh][eI];
      if (!isPlayhead){
        if (ov == 1){
          ledStrip.setPixelColor(s, ledStrip.Color(180, 180, 180));
        } else if (ov == 2){
          ledStrip.setPixelColor(s, ledStrip.Color(40, 0, 0));
        }
      }
    } else if (fillState[selCh][eI] == 1 && !isPlayhead){
      // Fill-only step: steady dim green so you can see fills exist.
      ledStrip.setPixelColor(s, ledStrip.Color(0, 70, 0));
    }
  }

  if(kickPadScope()){
    for(uint8_t key=0;key<16;++key){
      uint32_t colour=key<8?ledStrip.Color(0,12,30):ledStrip.Color(25,0,20);
      if(heldFxButtons.Held()&(1u<<key))colour=ledStrip.Color(100,40,0);
      if(heldFxButtons.Selected()==key+1)colour=ledStrip.Color(160,160,160);
      ledStrip.setPixelColor(key,colour);
    }
  }
  // These five pads control the fixed kick route from every page/channel.
  // Indexed like kickHeldButtonDown: mute, HPF, +1, level (step 11), decay (step 4).
  const uint8_t gestureKeys[5]={0,1,2,10,3};
  const bool gestureActive[5]={kickHeldMuteActive,kickHeldRandomHpfActive,
                               kickHeldPitchActive,kickHeldLevelActive,kickHeldDecayActive};
  const uint32_t gestureColours[5]={ledStrip.Color(255,30,0),ledStrip.Color(255,150,0),
                                    ledStrip.Color(0,120,255),ledStrip.Color(200,0,255),
                                    ledStrip.Color(80,255,30)};
  for(uint8_t g=0;g<5;++g)
    if(kickHeldButtonDown[g]||gestureActive[g])ledStrip.setPixelColor(gestureKeys[g],gestureColours[g]);

  // Page splash (Page tap, Function + Page, Function + step 1..4): steps 1..4
  // briefly show the channel's page map — edit page white, other enabled
  // pages in the channel hue, disabled pages dark.
  if (pageAnimEndMs && (int32_t)(millis() - pageAnimEndMs) < 0 && pageAnimCh == selCh){
    for (uint8_t pg = 0; pg < MAX_PAGES; pg++){
      uint32_t col = 0;
      if (pg == editPage[selCh])      col = ledStrip.Color(255, 255, 255);
      else if (pg < numPages[selCh])  col = ledStrip.Color(cr, cg, cb);
      ledStrip.setPixelColor(pg, col);
    }
  }

  // ── Channel LEDs (idx 23..29 on the shared chain) ───────────────
  // Selected channel: GREEN if unmuted, YELLOW if muted.
  // Every other channel: RED if unmuted, OFF if muted.
  for (uint8_t c = 0; c < NUM_CHANNELS; c++){
    uint32_t col;
    if (c == selectedChannel){
      col = muted[c] ? ledStrip.Color(255, 180, 0)   // yellow
                     : ledStrip.Color(0, 255, 0);     // green
    } else {
      col = muted[c] ? ledStrip.Color(0, 0, 0)        // off
                     : ledStrip.Color(255, 0, 0);     // red
    }
    ledStrip.setPixelColor(ledForChannel(c), col);
  }

  // ── Menu / modifier indicator LEDs (idx 16..22) ─────────────────
  // Clear the UI band, then light the active menu plus any held modifiers.
  for (uint8_t idx = LED_PAGE_INDEX; idx <= LED_FUNCTION_INDEX; idx++)
    ledStrip.setPixelColor(idx, 0);
  // Physical button -> activeMenu: Notes=MENU1(18), Step=MENU2(19),
  // Euclid=MENU3(20), TrigMachines=MENU4(21).
  uint8_t menuLed = 255;
  switch (activeMenu){
    case 1: menuLed = LED_MENU_BASE + 0; break; // Notes
    case 6: menuLed = LED_MENU_BASE + 1; break; // Analog Outs (MENU2 button)
    case 2: menuLed = LED_MENU_BASE + 2; break; // Euclid
    case 4: menuLed = LED_MENU_BASE + 3; break; // Trigger Machines
    default: break;
  }
  if (menuLed != 255) ledStrip.setPixelColor(menuLed, ledStrip.Color(120, 120, 120));
  // Page LED: dark on a one-page channel; otherwise its colour names the page
  // being edited (1 white, 2 cyan, 3 amber, 4 magenta).
  if (numPages[selCh] > 1){
    static const uint32_t pageColours[MAX_PAGES] = {0x787878, 0x00788C, 0xA05A00, 0x8C008C};
    ledStrip.setPixelColor(LED_PAGE_INDEX, pageColours[editPage[selCh] % MAX_PAGES]);
  }
  // Modifier LEDs light while held.
  if (fillModeActive)   ledStrip.setPixelColor(LED_FILL_INDEX,     ledStrip.Color(0, 180, 40));
  if (isFunctionHeld()) ledStrip.setPixelColor(LED_FUNCTION_INDEX, ledStrip.Color(200, 120, 0));

  // When paused, slow-pulse Function + Menu 4 white to hint the play combo.
  if (!isRunning){
    float s = sinf((float)millis() * 0.004f) * 0.5f + 0.5f;
    uint8_t pw = (uint8_t)(s * 200.0f);
    ledStrip.setPixelColor(LED_FUNCTION_INDEX,  ledStrip.Color(pw, pw, pw));
    ledStrip.setPixelColor(LED_MENU_BASE + 3,   ledStrip.Color(pw, pw, pw));
  }

  // Slide-all performance overlay takes over the whole strip.
  if (slideAllHold){
    // All LEDs ripple as a dark-purple wave.
    uint32_t t = millis();
    for (uint8_t i = 0; i < LED_COUNT; i++){
      float ph = sinf((float)i * 0.6f - (float)t * 0.012f) * 0.5f + 0.5f;
      uint8_t b = (uint8_t)(ph * 120.0f);
      ledStrip.setPixelColor(i, ledStrip.Color((uint8_t)(b * 0.55f), 0, b));
    }
  }

  ledStrip.show();
}

void SimpleSequencer::drawDebugGrid(){
  // replicate previous grid drawing for debugging
  const int stepW = 12, stepH = 12, startX = 6, startY = 16, spacingX = 3, spacingY = 4;
  for (uint8_t i = 0; i < NUM_STEPS; i++){
    int col = i % 8; int row = i / 8;
    int x = startX + col * (stepW + spacingX);
    int y = startY + row * (stepH + spacingY);
    bool stepActive = euclidEnabled[selectedChannel] ? euclidPattern[selectedChannel][i] : steps[selectedChannel][i];
    if (stepActive){ 
      display.fillRect(x, y, stepW, stepH, SH110X_WHITE);
      uint8_t fs = fillState[selectedChannel][i];
      if (fs == 1) display.fillRect(x+3, y+3, stepW-6, stepH-6, SH110X_BLACK);
      else if (fs == 2){ display.drawRect(x+2, y+2, stepW-4, stepH-4, SH110X_WHITE); display.fillRect(x+4, y+4, 4, 4, SH110X_WHITE); }
    }
    else display.drawRect(x, y, stepW, stepH, SH110X_WHITE);
    if (i == currentStep){ display.drawFastHLine(x, y + stepH + 2, stepW, SH110X_WHITE); display.drawFastHLine(x, y + stepH + 3, stepW, SH110X_WHITE); }
  }
}

void SimpleSequencer::runSwitchTest(uint32_t ms){
  Serial.print("Starting switch test for "); Serial.print(ms); Serial.println(" ms");
  Serial.println("Press buttons to see state changes. Press 'e' to jump to pot test, or any other key to cancel.");
  // drop any stale queued chars before starting
  while (Serial.available()) Serial.read();
  // Build initial snapshot by scanning entire matrix
  bool lastState[MATRIX_KEYS];
  for (uint8_t k=0;k<MATRIX_KEYS;k++) lastState[k] = false;
    for (uint8_t c=0;c<MATRIX_COLS;c++){
      digitalWrite(MATRIX_COL_PINS[c], MATRIX_COL_ACTIVE);
      delayMicroseconds(30);
      for (uint8_t r=0;r<MATRIX_ROWS;r++){
        uint8_t idx = matrixIndex(r,c);
        lastState[idx] = (digitalRead(MATRIX_ROW_PINS[r]) == HIGH);
      }
      digitalWrite(MATRIX_COL_PINS[c], MATRIX_COL_IDLE);
    }
  bool lastStart = isStartHeld();
  uint32_t start = millis();
  while (millis() - start < ms){
    if (Serial.available()){
      char cmd = Serial.read();
      if (cmd == 'e' || cmd == 'E'){
        Serial.println("Switch test interrupted -> pot-button test");
        while (Serial.available()) Serial.read();
        runEncoderSwitchTest(10000);
        return;
      }
      Serial.println("Switch test cancelled");
      while (Serial.available()) Serial.read();
      return;
    }
    // full matrix scan (blocking) for test
    for (uint8_t c=0;c<MATRIX_COLS;c++){
      digitalWrite(MATRIX_COL_PINS[c], MATRIX_COL_ACTIVE);
      delayMicroseconds(30);
      for (uint8_t r=0;r<MATRIX_ROWS;r++){
        uint8_t idx = matrixIndex(r,c);
        bool s = (digitalRead(MATRIX_ROW_PINS[r]) == HIGH);
        if (s != lastState[idx]){
          Serial.print("Button "); Serial.print(idx); Serial.print(s?" pressed":" released"); Serial.println();
          digitalWrite(LED_BUILTIN, HIGH);
          delay(30);
          digitalWrite(LED_BUILTIN, LOW);
          lastState[idx] = s;
        }
      }
      digitalWrite(MATRIX_COL_PINS[c], MATRIX_COL_IDLE);
    }
    // start/stop button (matrix-mapped)
    bool sr = isStartHeld();
    if (sr != lastStart){
      Serial.print("Start button "); Serial.print(sr?"pressed":"released"); Serial.println();
      digitalWrite(LED_BUILTIN, HIGH);
      delay(40);
      digitalWrite(LED_BUILTIN, LOW);
      lastStart = sr;
    }
    delay(8); // poll interval ~8ms
  }
  Serial.println("Switch test finished");
}

void SimpleSequencer::runEncoderSwitchTest(uint32_t ms){
  // Legacy name kept for compatibility; now uses exact teensi.ino debounce logic.
  Serial.print("Starting pot-button test for "); Serial.print(ms); Serial.println(" ms");
  Serial.println("Press pot buttons to see state changes.");

  const uint8_t POT_BTN_COUNT = sizeof(POT_BTN_PINS)/sizeof(POT_BTN_PINS[0]);
  bool potBtnState[6] = {0};
  bool lastPotBtnState[6] = {0};
  unsigned long lastPotBtnChange[6] = {0};
  const unsigned long POT_BTN_DEBOUNCE_MS = 10;

  // initialize last raw states
  for (uint8_t i = 0; i < POT_BTN_COUNT; i++) {
    bool pressed = (digitalRead(POT_BTN_PINS[i]) == LOW);
    lastPotBtnState[i] = pressed;
    potBtnState[i] = pressed;
    lastPotBtnChange[i] = millis();
  }

  uint32_t start = millis();
  while (millis() - start < ms){
    for (uint8_t i = 0; i < POT_BTN_COUNT; i++) {
      bool pressed = (digitalRead(POT_BTN_PINS[i]) == LOW); // Active LOW
      if (pressed != lastPotBtnState[i]) {
        lastPotBtnChange[i] = millis();
        lastPotBtnState[i] = pressed;
      } else if (pressed != potBtnState[i]) {
        if (millis() - lastPotBtnChange[i] >= POT_BTN_DEBOUNCE_MS) {
          potBtnState[i] = pressed;
          if (pressed) {
            Serial.print("Potentiometer Button ");
            Serial.print(i + 1);
            Serial.println(" pressed");
          } else {
            Serial.print("Potentiometer Button ");
            Serial.print(i + 1);
            Serial.println(" released");
          }
        }
      }
    }
    delay(1);
  }
  Serial.println("Pot-button test finished");
}

void SimpleSequencer::printEncoderRaw(){
  // Legacy name kept for compatibility; print raw potentiometer readings.
  Serial.println("Pot raw states (A B BTN):");
  const uint8_t potCount = sizeof(POT_A_PINS)/sizeof(POT_A_PINS[0]);
  for (uint8_t e=0;e<potCount;e++){
    int a = analogRead(POT_A_PINS[e]);
    int b = analogRead(POT_B_PINS[e]);
    int sw = digitalRead(POT_BTN_PINS[e]);
    Serial.print("Pot"); Serial.print(e+1); Serial.print(": ");
    Serial.print(a); Serial.print(" "); Serial.print(b); Serial.print(" "); Serial.println(sw==LOW?"PRESSED":"RELEASED");
  }
}

void SimpleSequencer::runMidiPinMonitor(uint32_t ms){
  Serial.print("Monitoring MIDI RX pin for "); Serial.print(ms); Serial.println(" ms");
  unsigned long start = millis();
  int last = digitalRead(MIDI_RX_PIN);
  while (millis() - start < ms){
    int v = digitalRead(MIDI_RX_PIN);
    if (v != last){
      Serial.print("MIDI_RX changed: "); Serial.println(v);
      digitalWrite(LED_BUILTIN, HIGH);
      delay(20);
      digitalWrite(LED_BUILTIN, LOW);
      last = v;
    }
    delay(1);
  }
  Serial.println("Monitor finished");
}

// MIDI input handlers removed — processing consolidated in runEngine() to avoid concurrent Serial reads.

void SimpleSequencer::bootAnimation() {
  // Spiral boot animation — restored from the original design.
  // Screen 1 draws a fractal spiral in white-on-black; screen 2 mirrors it
  // horizontally and inverts the colours (black-on-white).
  // LEDs pulse out from the centre in red or blue at max brightness.
  display.clearDisplay();
  if (display2Present){
    display2.clearDisplay();
    display2.fillRect(0, 0, 128, 64, SH110X_WHITE); // white background
  }
  ledStrip.clear();
  ledStrip.setBrightness(255); // max brightness for boot
  randomSeed(analogRead(0));

  // --- LED zones (mirror around the centre of the 16-LED strip) ---
  bool useRed = (random(0, 2) == 0);
  const uint8_t spread[4][4] = {
    {3, 4, 11, 12}, // Zone 0: centre
    {2, 5, 10, 13}, // Zone 1: mid-inner
    {1, 6, 9, 14},  // Zone 2: mid-outer
    {0, 7, 8, 15}   // Zone 3: outer edges
  };

  // --- Spiral DNA: random each boot for a unique look ---
  const int cx = 64, cy = 32;
  int branches = random(2, 6);
  float angleStep    = random(5, 20) / 100.0f;
  float radiusStep   = random(10, 50) / 100.0f;
  float fractalTwist = random(10, 50) / 10.0f;
  float angle = 0, radius = 0;

  // ── MAIN LOOP: 150 frames at ~12ms each (~1.8s) ─────────────────
  for (int frame = 0; frame < 150; frame++){
    // 1) LED pulse: a peak sweeps from centre (d=0) to edge (d=3) and back.
    float peak = 1.5f - 1.5f * cosf(frame * (TWO_PI / 150.0f));
    float globalFade = 1.0f;
    if (frame > 120) globalFade = 1.0f - ((frame - 120) / 30.0f);
    for (int d = 0; d < 4; d++){
      float dist = fabsf(peak - (float)d);
      float intensity = constrain(1.0f - (dist * 0.7f), 0.0f, 1.0f);
      int val = (int)(255.0f * intensity * intensity * intensity * globalFade);
      uint8_t r = useRed ? (uint8_t)val : (uint8_t)((val * 180) / 255);
      uint8_t b = useRed ? 0 : (uint8_t)val;
      for (int i = 0; i < 4; i++){
        ledStrip.setPixelColor(spread[d][i], ledStrip.Color(r, 0, b));
      }
    }
    ledStrip.show();

    // 2) Spiral geometry — two iterations per frame for density.
    for (int iter = 0; iter < 2; iter++){
      angle  += angleStep;
      radius += radiusStep;
      for (int b_idx = 0; b_idx < branches; b_idx++){
        float armAngle = angle + (b_idx * (TWO_PI / branches));
        int x  = cx + (int)(radius * cosf(armAngle));
        int y  = cy + (int)(radius * sinf(armAngle));
        int fx = x + (int)((radius * 0.3f) * cosf(armAngle * fractalTwist));
        int fy = y + (int)((radius * 0.3f) * sinf(armAngle * fractalTwist));
        // Screen 1: white on black
        display.drawPixel(x,  y,  SH110X_WHITE);
        display.drawPixel(fx, fy, SH110X_WHITE);
        // Screen 2: mirrored horizontally, black on white
        if (display2Present){
          display2.drawPixel(127 - x,  y,  SH110X_BLACK);
          display2.drawPixel(127 - fx, fy, SH110X_BLACK);
        }
      }
    }

    // Push frames every other tick to avoid choking the I2C buses.
    if (frame % 2 == 0){
      oledFlush(display);
      if (display2Present) oledFlush(display2);
    }
    delay(12);
  }

  delay(400);

  // ── FINALE: clear and show a small boot card on both screens ──────
  display.clearDisplay();
  if (display2Present) display2.clearDisplay();
  ledStrip.clear();
  ledStrip.show();

  // Centred boot card (size-1, 6px per char): "made by Bob and Zak" is 19
  // chars = 114px, so x=7 keeps it on-screen.
  display.setTextSize(1);
  display.setTextColor(SH110X_WHITE);
  display.setCursor(46, 20); display.print("seq-23");
  display.setCursor(7,  34); display.print("made by Bob and Zak");
  // Size-2 (12px per char): "v1.6.0" is 72px, so x=28 centres it on the card.
  display.setTextSize(2);
  display.setCursor(28, 48); display.print("v1.6.0");
  display.setTextSize(1);
  oledFlush(display);

  if (display2Present){
    display2.fillRect(0, 0, 128, 64, SH110X_WHITE);
    display2.setTextColor(SH110X_BLACK);
    display2.setTextSize(1);
    display2.setCursor(46, 20); display2.print("seq-23");
    display2.setCursor(7,  34); display2.print("made by Bob and Zak");
    display2.setTextSize(2);
    display2.setCursor(28, 48); display2.print("v1.6.0");
    display2.setTextSize(1);
    oledFlush(display2);
  }
  delay(300); // hold the boot card up for 0.3 seconds

  // Restore normal LED brightness for runtime
  ledStrip.setBrightness(LED_BRIGHTNESS);
  ledStrip.clear();
  ledStrip.show();
  display.clearDisplay();
  oledFlush(display);
  if (display2Present){
    display2.clearDisplay();
    oledFlush(display2);
  }
}


// Serial 'v': bring-up check for the MAX11300 CV outputs. First sets each out
// to a distinct voltage (0 / 2.5 / 5 / 10V) so you can confirm which jack is
// which, then sweeps all outs together through those levels. Measure with a
// multimeter; blocking is fine for a bench test.
void SimpleSequencer::cvSelfTest(){
  ensurePixi();
  if (!pixiPresent){ Serial.println("CV self-test: PIXI not present"); return; }
  Serial.println("--- CV SELF-TEST (0-10V DACs) ---");
  const float levels[4] = {0.0f, 2.5f, 5.0f, 10.0f};

  Serial.println("Distinct: out0=0V out1=2.5V out2=5V out3=10V (extra outs=0)");
  for (uint8_t i = 0; i < NUM_CV_OUTS; i++){
    pixi.setVoltage0to10(CV_PORTS[i], (i < 4) ? levels[i] : 0.0f);
  }
  delay(3000);

  for (uint8_t L = 0; L < 4; L++){
    for (uint8_t i = 0; i < NUM_CV_OUTS; i++) pixi.setVoltage0to10(CV_PORTS[i], levels[L]);
    Serial.print("All CV outs = "); Serial.print(levels[L], 3); Serial.println(" V");
    delay(1500);
  }

  for (uint8_t i = 0; i < NUM_CV_OUTS; i++) pixi.setVoltage0to10(CV_PORTS[i], 0.0f);
  Serial.println("CV self-test done (outputs at 0V)");
}

// Serial 'x': read PIXI registers back over SPI to tell whether the bus is
// working at all. If the write/readback of port_cfg matches, SPI read+write is
// good and any "no voltage" problem is power/range/wiring on the analog side
// (e.g. AVDDIO/AVSSIO rails). If it mismatches or dev_id is 0x0000/0xFFFF, SPI
// itself isn't talking to the chip (MOSI/MISO/SCK/CS wiring or chip power).
void SimpleSequencer::pixiDiag(){
  // Full re-init every time: soft reset + reference + port config. This also
  // serves as a recovery path if a port latched up (e.g. after an output short).
  pixiInit = false;
  ensurePixi();
  Serial.println("--- PIXI DIAG ---");
  Serial.print("dev_id         = 0x"); Serial.println(pixi.readReg(Max11300::REG_DEVICE_ID), HEX);
  Serial.print("device_control = 0x"); Serial.println(pixi.readReg(Max11300::REG_DEVICE_CONTROL), HEX);
  // Fault status: interrupt flags (0x01) + DAC over-current status (0x04/0x05).
  // interrupt_flag bit 0x0020 = DACOI (a DAC hit its current limit at some point).
  Serial.print("interrupt_flag = 0x"); Serial.println(pixi.readReg(0x01), HEX);
  Serial.print("dac_oi_15_0    = 0x"); Serial.println(pixi.readReg(0x04), HEX);
  Serial.print("dac_oi_19_16   = 0x"); Serial.println(pixi.readReg(0x05), HEX);
  for (uint8_t i = 0; i < NUM_CV_OUTS; i++){
    uint8_t p = CV_PORTS[i];
    Serial.print("port_cfg[");  Serial.print(p); Serial.print("] = 0x");
    Serial.print(pixi.readReg(Max11300::REG_PORT_CFG_BASE + p), HEX);
    Serial.print("  dac_data[");  Serial.print(p); Serial.print("] = 0x");
    Serial.println(pixi.readReg(Max11300::REG_DAC_DATA_BASE + p), HEX);
  }
  // Write/readback test on the first port's config register.
  uint8_t p0 = CV_PORTS[0];
  pixi.writeReg(Max11300::REG_PORT_CFG_BASE + p0, 0x5100); // DAC, 0-10V range
  uint16_t rb = pixi.readReg(Max11300::REG_PORT_CFG_BASE + p0);
  Serial.print("port_cfg writeback 0x5100 -> 0x"); Serial.println(rb, HEX);
  Serial.println(rb == 0x5100 ? "SPI WRITE/READ OK"
                              : "SPI MISMATCH -> check MOSI/MISO/SCK/CS wiring + chip power");
  // Distinct voltages so each jack can be identified on a meter.
  pixi.configDac(p0, Max11300::RANGE_0_TO_10);
  setCvOut(0, 5.0f);
  if (NUM_CV_OUTS > 1) setCvOut(1, 2.5f);
  Serial.println("set out0=5.00V out1=2.50V (measure now)");
}

// Serial 'y': continuity/level test with just a multimeter. Drives CS/SCK/MOSI
// as plain GPIO (HIGH for 6s, then LOW for 6s) so you can probe those pins at
// the MAX11300 end and confirm the wire actually carries the level. Then reads
// MISO with a pull-up: reads 1 = line can go high (OK-ish); reads 0 = MISO is
// held low (shorted to GND, unpowered chip, or not connected to a driver).
void SimpleSequencer::pixiPinTest(){
  Serial.println("--- PIXI PIN TEST ---");
  pinMode(MAX_CS, OUTPUT);
  pinMode(MAX_SCK, OUTPUT);
  pinMode(MAX_MOSI, OUTPUT);
  Serial.println("CS(37) SCK(13) MOSI(11) = HIGH for 6s (should read ~3.3V at the chip)");
  digitalWrite(MAX_CS, HIGH); digitalWrite(MAX_SCK, HIGH); digitalWrite(MAX_MOSI, HIGH);
  delay(6000);
  Serial.println("CS(37) SCK(13) MOSI(11) = LOW for 6s (should read ~0V at the chip)");
  digitalWrite(MAX_CS, LOW); digitalWrite(MAX_SCK, LOW); digitalWrite(MAX_MOSI, LOW);
  delay(6000);

  pinMode(MAX_MISO, INPUT_PULLUP);
  delay(2);
  int misoPU = digitalRead(MAX_MISO);
  pinMode(MAX_MISO, INPUT);
  delay(2);
  int misoZ = digitalRead(MAX_MISO);
  Serial.print("MISO(12): with pull-up="); Serial.print(misoPU);
  Serial.print("  floating="); Serial.println(misoZ);
  Serial.println("  (pull-up=0 => MISO held low: chip unpowered / not driving / shorted)");

  // Restore SPI mux and allow ensurePixi to run again on the next 'x'.
  SPI.begin();
  pixiInit = false;
  pixiPresent = false;
  Serial.println("PIN TEST done. Re-run 'x' to retry SPI.");
}

// Reset ONE CV output after a latch-up (e.g. the jack got shorted): drop the
// port to high-impedance, reconfigure it as a 0-10V DAC, and rewrite its last
// voltage. Leaves every other output untouched.
void SimpleSequencer::resetCvOut(uint8_t idx){
  if (idx >= NUM_CV_OUTS) return;
  ensurePixi();
  if (!pixiPresent){ Serial.println("CV reset: PIXI not present"); return; }
  uint8_t p = CV_PORTS[idx];
  pixi.writeReg((uint8_t)(Max11300::REG_PORT_CFG_BASE + p), 0x0000); // HI-Z
  delay(2);
  pixi.configDac(p, Max11300::RANGE_0_TO_10);
  pixi.setVoltage0to10(p, cvVolts[idx]);
  Serial.print("CV"); Serial.print(idx + 1);
  Serial.print(" (P"); Serial.print(p); Serial.print(") reset, re-set to ");
  Serial.print(cvVolts[idx], 2); Serial.println("V");
}

// Full-chip recovery: soft-reset the MAX11300, reconfigure every CV port, and
// reapply the stored voltages. The big hammer when a single-port reset fails.
void SimpleSequencer::resetPixiAll(){
  pixiInit = false;
  ensurePixi();
  if (!pixiPresent){ Serial.println("PIXI reset: not present"); return; }
  for (uint8_t i = 0; i < NUM_CV_OUTS; i++){
    pixi.setVoltage0to10(CV_PORTS[i], cvVolts[i]);
  }
  Serial.println("PIXI full reset, all CV outs reapplied");
}

// Serial 'w': READ-ONLY register dump — no reset, no writes — so a fault can be
// inspected in place. If dac_data holds the expected code but the jack is at
// 0V, the analog side (supplies/output driver/jack) is at fault. If port_cfg
// no longer reads 0x5100, the chip lost its config (reset/brown-out).
void SimpleSequencer::pixiDump(){
  if (!pixiInit){ Serial.println("PIXI dump: not initialised yet (enter Menu 2 or run 'x')"); return; }
  Serial.println("--- PIXI DUMP (read-only) ---");
  Serial.print("dev_id         = 0x"); Serial.println(pixi.readReg(Max11300::REG_DEVICE_ID), HEX);
  Serial.print("device_control = 0x"); Serial.println(pixi.readReg(Max11300::REG_DEVICE_CONTROL), HEX);
  Serial.print("interrupt_flag = 0x"); Serial.println(pixi.readReg(0x01), HEX);
  Serial.print("dac_oi_15_0    = 0x"); Serial.println(pixi.readReg(0x04), HEX);
  Serial.print("dac_oi_19_16   = 0x"); Serial.println(pixi.readReg(0x05), HEX);
  for (uint8_t i = 0; i < NUM_CV_OUTS; i++){
    uint8_t p = CV_PORTS[i];
    Serial.print("CV"); Serial.print(i + 1);
    Serial.print(": mode="); Serial.print(CV_MODE_NAMES[cvMode[i]]);
    Serial.print(" lvl="); Serial.print(cvVolts[i], 2);
    Serial.print("V  port_cfg[");  Serial.print(p); Serial.print("]=0x");
    Serial.print(pixi.readReg(Max11300::REG_PORT_CFG_BASE + p), HEX);
    Serial.print(" dac_data=0x");
    Serial.print(pixi.readReg(Max11300::REG_DAC_DATA_BASE + p), HEX);
    Serial.print(" lastCode=0x"); Serial.println(cvLastCode[i], HEX);
  }
}

// Serial 'z': staged bring-up to find WHICH step kills the chip. The failure
// pattern seen on the bench: chip answers right after power-up, then goes deaf
// the moment the DAC ports are configured -> an output pin is being dragged
// down/up externally as soon as its driver turns on. This enables one thing at
// a time and re-checks the chip is alive after each step.
void SimpleSequencer::pixiStaged(){
  Serial.println("--- PIXI STAGED BRING-UP ---");
  Serial.println("(run with ALL patch cables unplugged, freshly power-cycled)");
  pixiInit = true;      // take over bring-up; keep cvService quiet until success
  pixiPresent = false;
  for (uint8_t i = 0; i < NUM_CV_OUTS; i++) cvOutEnabled[i] = true; // full retest
  if (!pixi.begin()){
    Serial.println("DEAD after reset -> chip already latched: power-cycle again");
    return;
  }
  // Supply check while the chip is alive and idle: the MAX11300 monitors its
  // own high-voltage supply (AVDDIO/AVSSIO) — VMON is bit 15 of interrupt_flag.
  {
    uint16_t irq = pixi.readReg(0x01);
    Serial.print("interrupt_flag (idle) = 0x"); Serial.println(irq, HEX);
    Serial.print("  VMON (HV supply fault) = ");
    Serial.println((irq & 0x8000) ? "SET -> AVDDIO/AVSSIO out of range!" : "clear");
  }
  struct { const char* name; uint8_t port; bool config; float volts; } steps[] = {
    {"cfg P0 as DAC",  CV_PORTS[0], true,  -1.0f},
    {"5.0V on P0",     CV_PORTS[0], false,  5.0f},
    {"cfg P19 as DAC", CV_PORTS[1], true,  -1.0f},
    {"2.5V on P19",    CV_PORTS[1], false,  2.5f},
  };
  for (auto &s : steps){
    if (s.config) pixi.configDac(s.port, Max11300::RANGE_0_TO_10);
    else          pixi.setVoltage0to10(s.port, s.volts);
    delay(10);
    uint16_t id = pixi.readReg(Max11300::REG_DEVICE_ID);
    Serial.print("after "); Serial.print(s.name);
    Serial.print(": dev_id=0x"); Serial.println(id, HEX);
    if (id == 0x0000 || id == 0xFFFF){
      Serial.print("-> CHIP DIED at this step. Port P");
      Serial.print(s.port);
      Serial.println(" is being shorted/back-driven at the jack (or is damaged).");
      Serial.println("   Unplug that jack / check its wiring, power-cycle, re-run 'z'.");
      return;
    }
  }
  pixiPresent = true;
  cvVolts[0] = 5.0f; cvVolts[1] = 2.5f;
  for (uint8_t i = 0; i < NUM_CV_OUTS; i++) cvLastCode[i] = 0xFFFF;
  Serial.println("ALL STEPS OK — chip alive, out0=5.00V out1=2.50V (measure now)");
}

// Effective LFO period in ms: quantised to the BPM grid when synced, otherwise
// the free-run ms setting. Clamped so phase math never divides by ~0.
float SimpleSequencer::lfoPeriodEff(uint8_t idx){
  float per;
  if (lfoSyncBpm[idx]){
    per = LFO_DIV_BEATS[lfoDivIdx[idx]] * 60000.0f / (float)(bpm > 0 ? bpm : 120);
  } else {
    per = (float)lfoPeriodMs[idx];
  }
  return per < 20.0f ? 20.0f : per;
}

// CV engine, run every loop() pass regardless of menu. Computes each out's
// voltage from its mode + source channel and writes the DAC only when the
// 12-bit code actually changes (keeps SPI traffic minimal). Trigger/gate
// events are stamped in the 1ms engine ISR (chTrigMs / lastNotePlaying) and
// consumed here, so no SPI ever runs in interrupt context.
void SimpleSequencer::cvService(){
  if (!pixiInit || !pixiPresent) return;
  uint32_t nowMs = millis();

  // Watchdog (every 500ms): jack insertion can short the tip to ground and
  // brown-out / reset the chip, silently dropping every port back to HI-Z.
  // Verify one port's config; if it changed, reconfigure everything. Either
  // way force a rewrite of all codes so a glitched dac_data self-heals.
  // Only enabled outs are configured/driven — a quarantined port (its driver
  // latches the chip) must never be touched, including by the watchdog.
  int wdRef = -1;
  for (uint8_t i = 0; i < NUM_CV_OUTS; i++){
    if (cvOutEnabled[i]){ wdRef = CV_PORTS[i]; break; }
  }
  if (wdRef < 0) return; // nothing enabled

  static uint32_t lastWdMs = 0;
  static uint8_t wdFails = 0;
  if (nowMs - lastWdMs >= 500){
    lastWdMs = nowMs;
    uint16_t cfg = pixi.readReg((uint8_t)(Max11300::REG_PORT_CFG_BASE + wdRef));
    if (cfg != 0x5100){
      wdFails++;
      Serial.print("CV watchdog: port_cfg=0x"); Serial.print(cfg, HEX);
      Serial.println(" -> chip lost config, reconfiguring");
      // Three straight failures = the chip isn't taking writes at all (full
      // latch-up). Stop hammering the bus; a power cycle + 'z' is needed.
      if (wdFails >= 3){
        pixiPresent = false;
        Serial.println("CV watchdog: chip unresponsive, giving up (power-cycle + 'z' to recover)");
        return;
      }
      for (uint8_t i = 0; i < NUM_CV_OUTS; i++){
        if (cvOutEnabled[i]) pixi.configDac(CV_PORTS[i], Max11300::RANGE_0_TO_10);
      }
    } else {
      wdFails = 0;
    }
    for (uint8_t i = 0; i < NUM_CV_OUTS; i++) cvLastCode[i] = 0xFFFF;
  }

  for (uint8_t i = 0; i < NUM_CV_OUTS; i++){
    if (!cvOutEnabled[i]) continue;
    uint8_t ch = cvChannel[i];
    float v = 0.0f;
    switch (cvMode[i]){
      case CV_FIX:
        v = cvVolts[i];
        break;
      case CV_GATE: // high while the source channel has a note sounding
        v = (lastNotePlaying[ch] < 128) ? cvVolts[i] : 0.0f;
        break;
      case CV_TRIG: // pulse for trigLenMs after each source-channel trigger
        v = (nowMs - chTrigMs[ch] < trigLenMs[i]) ? cvVolts[i] : 0.0f;
        break;
      case CV_LFO: {
        float per = lfoPeriodEff(i);
        float ph = (float)(nowMs % (uint32_t)per) / per; // 0..1
        float s;
        if (lfoShape[i] == 0)      s = ph;                                  // saw
        else if (lfoShape[i] == 1) s = 0.5f * (1.0f - cosf(TWO_PI * ph));   // sine
        else                       s = (ph < 0.5f) ? 1.0f : 0.0f;           // square
        v = s * cvVolts[i];
        break;
      }
      default: break;
    }
    if (v < 0.0f) v = 0.0f;
    if (v > 10.0f) v = 10.0f;
    uint16_t code = (uint16_t)(v / 10.0f * 4095.0f + 0.5f);
    if (code != cvLastCode[i]){
      cvLastCode[i] = code;
      pixi.writeDacCode(CV_PORTS[i], code);
    }
  }
}

// Store + push a manual voltage to one CV output (0..10V). Safe to call when no
// PIXI is attached — it just keeps the stored value for the display.
void SimpleSequencer::setCvOut(uint8_t idx, float volts){
  if (idx >= NUM_CV_OUTS) return;
  if (volts < 0.0f) volts = 0.0f;
  if (volts > 10.0f) volts = 10.0f;
  cvVolts[idx] = volts;
  if (pixiPresent) pixi.setVoltage0to10(CV_PORTS[idx], volts);
}

// Menu 2 (MENU2 button): analog CV outputs. First version is a manual control
// surface — pots 1..NUM_CV_OUTS set each output's voltage (0..10V). Doubles as
// a no-serial bring-up test. Assignment modes (follow pitch/gate/etc.) TBD.
void SimpleSequencer::drawAnalogView(){
  // FN held with the mode submenu open takes over the whole screen.
  if (cvSubmenu && isFunctionHeld()){ drawAnalogSubmenu(); return; }

  display.clearDisplay();
  display.setTextColor(SH110X_WHITE);

  // Header: title + PIXI presence chip.
  display.setTextSize(1);
  display.setCursor(2, 1);
  display.print("ANALOG OUT");
  if (pixiPresent){
    display.fillRect(100, 0, 24, 9, SH110X_WHITE);
    display.setTextColor(SH110X_BLACK);
    display.setCursor(106, 1); display.print("OK");
    display.setTextColor(SH110X_WHITE);
  } else {
    display.drawRect(100, 0, 24, 9, SH110X_WHITE);
    display.setCursor(104, 1); display.print("--");
  }
  display.drawFastHLine(0, 12, 128, SH110X_WHITE);

  // Up to 6 outs in two rows of three, aligned to the pots. Three lines per
  // out: name+port / mode+source channel / level.
  const int colX[3] = {2, 45, 88};
  for (uint8_t i = 0; i < NUM_CV_OUTS && i < 6; i++){
    int x = colX[i % 3];
    int y = (i >= 3) ? 40 : 16;
    display.setCursor(x, y);
    display.print("CV"); display.print(i + 1);
    display.print(" P"); display.print(CV_PORTS[i]);
    display.setCursor(x, y + 9);
    display.print(CV_MODE_NAMES[cvMode[i]]);
    display.print(" C"); display.print(cvChannel[i] + 1);
    display.setCursor(x, y + 18);
    display.print(cvVolts[i], 2); display.print("V");
  }

  // Footer hint (only when row 2 is free).
  if (NUM_CV_OUTS <= 3){
    display.setCursor(2, 56);
    display.print("FN+ROT MODE FN+PSH CH");
  }

  oledFlush(display);
}

// FN-held submenu: mode selector for the focused out + the pot assignments for
// the current mode. Shown on screen 1 while Function stays down; releasing FN
// drops back to the normal Analog view.
void SimpleSequencer::drawAnalogSubmenu(){
  display.clearDisplay();
  display.setTextColor(SH110X_WHITE);
  uint8_t o = cvFocus;

  // Header: which out + port + source channel.
  display.setTextSize(1);
  display.setCursor(2, 1);
  display.print("CV"); display.print(o + 1);
  display.print("  P"); display.print(CV_PORTS[o]);
  display.print("  CH"); display.print(cvChannel[o] + 1);
  display.drawFastHLine(0, 11, 128, SH110X_WHITE);

  // Mode strip: 4 chips, current inverted. FN + pot N keeps cycling.
  for (uint8_t m = 0; m < CV_MODE_COUNT; m++){
    int bx = 2 + m * 32;
    if (m == cvMode[o]){
      display.fillRect(bx, 14, 30, 11, SH110X_WHITE);
      display.setTextColor(SH110X_BLACK);
    } else {
      display.drawRect(bx, 14, 30, 11, SH110X_WHITE);
    }
    display.setCursor(bx + 4, 16);
    display.print(CV_MODE_NAMES[m]);
    display.setTextColor(SH110X_WHITE);
  }

  // Param lines with the pot that edits each.
  int y = 30;
  display.setCursor(2, y);
  display.print("P3 LVL "); display.print(cvVolts[o], 2); display.print("V");
  y += 10;
  if (cvMode[o] == CV_TRIG){
    display.setCursor(2, y);
    display.print("P4 LEN "); display.print(trigLenMs[o]); display.print("ms");
    y += 10;
  } else if (cvMode[o] == CV_LFO){
    display.setCursor(2, y);
    display.print("P4 SHP "); display.print(LFO_SHAPE_NAMES[lfoShape[o]]);
    y += 10;
    display.setCursor(2, y);
    display.print("P5 RATE ");
    if (lfoSyncBpm[o]) display.print(LFO_DIV_NAMES[lfoDivIdx[o]]);
    else { display.print(lfoPeriodMs[o]); display.print("ms"); }
    y += 10;
    display.setCursor(2, y);
    display.print("P6 SYNC "); display.print(lfoSyncBpm[o] ? "BPM" : "MS");
    y += 10;
  }
  display.setCursor(2, 56);
  display.print("RELEASE FN TO EXIT");

  oledFlush(display);
}

void SimpleSequencer::clearTrack(uint8_t ch) {
  // Pattern length has no knob since the Pages menu went; a cleared track
  // always returns to the full 16 steps (old saves may hold a shorter one).
  numSteps[ch] = NUM_STEPS;
  // Clear every page slot for this channel
  for (uint16_t s = 0; s < TOTAL_STEPS; s++) {
    steps[ch][s] = false;
    pitch[ch][s] = 255;
    noteLen[ch][s] = 255;
    fillState[ch][s] = 0;
    stepRatchet[ch][s] = 0;
    stepVelocity[ch][s] = 255;
    stepSlide[ch][s] = false;
    euclidPattern[ch][s] = false;
    machineOverlay[ch][s] = 0;
  }
  for (uint8_t s = 0; s < NUM_STEPS; s++){
    machinePattern[ch][s] = false;
    machineRatchet[ch][s] = 0;
    machineKickBpf[ch][s] = 255;
  }
  numPages[ch] = 1;
  editPage[ch] = 0;
  euclidEnabled[ch] = false;
  euclidScaleMode[ch] = 0;
  pulses[ch] = 4;
  euclidOffset[ch] = 0;
  trigMachine[ch] = TM_OFF;
  trigDensity[ch] = 50;
  trigShift[ch] = 0;
  kickNoteSpread[ch] = 0;
  kickRatchetProb[ch] = 0;
  kickExtrasAreFills[ch] = 0;
  machineExtraCount[ch] = 0;
  // Silence any sustaining note on this channel
  if (lastNotePlaying[ch] < 128){
    midiSendNoteOff(outputMidiChannel(ch), lastNotePlaying[ch], 0);
    lastNotePlaying[ch] = 255;
  }
  noteOffTick[ch] = 0;
  ratchetIntervalTicks[ch] = 0;
  // Splash for visual feedback
  clearAnimCh = ch;
  clearAnimEndMs = millis() + 700;
}

void SimpleSequencer::drawNotesView(){
  // Menu 1: Generative performance page for the selected channel.
  // Channel select/mute state now lives on the channel LEDs (see updateLEDs),
  // so the top of the screen is freed up for a bigger key/scale header and a
  // 2x3 parameter grid that lines up with the 6 physical pots.
  display.clearDisplay();
  const char* noteNames[]   = {"C","C#","D","D#","E","F","F#","G","G#","A","A#","B"};
  const char* scaleNames[]  = {"OFF","MAJOR","MINOR","PENTA","LOCR","DIM","ATONL"};
  uint8_t ch  = selectedChannel;
  uint8_t sm  = euclidScaleMode[ch];
  if (sm > 6) sm = 6;
  bool genOn = (sm != 0);

  display.setTextColor(SH110X_WHITE);

  // ── HEADER: big root note + scale + GEN/OFF chip ────────────────
  // Channel/mute state now shows on the channel LEDs, so no CH number here.
  uint8_t p = channelPitch[ch];
  display.setTextSize(2);
  display.setCursor(2, 0);
  display.print(noteNames[p % 12]); display.print((int)(p / 12) - 1);

  display.setTextSize(1);
  display.setCursor(50, 4);
  display.print(scaleNames[sm]);

  // GEN / OFF chip (top right) — stops at x=124
  if (genOn){
    display.fillRect(102, 0, 22, 11, SH110X_WHITE);
    display.setTextColor(SH110X_BLACK);
    display.setCursor(105, 2);
    display.print("GEN");
    display.setTextColor(SH110X_WHITE);
  } else {
    display.drawRect(102, 0, 22, 11, SH110X_WHITE);
    display.setCursor(105, 2);
    display.print("OFF");
  }
  display.drawFastHLine(0, 16, 128, SH110X_WHITE);

  // ── 2x3 PARAM GRID (columns line up with the 6 pots) ────────────
  // Row 1 = pots 1-3 (KEY / SCALE / SPREAD), Row 2 = pots 4-6 (SLIDE / GATE / VEL).
  // Kick keeps KEY and uses BPF MIX / SPREAD / PUMP / TMOD / TUNE.
  const int colX[3] = {2, 45, 88};
  const int lblY1 = 21, valY1 = 31; // row 1
  const int lblY2 = 44, valY2 = 54; // row 2 (54..60 fits under 64)
  display.setTextSize(1);

  // Row 1 labels
  display.setCursor(colX[0], lblY1); display.print("KEY");
  bool kick = isKickChannel(ch);
  display.setCursor(colX[1], lblY1); display.print(kick ? "BPFMIX" : "SCALE");
  display.setCursor(colX[2], lblY1); display.print("SPRD");
  // Row 1 values
  display.setCursor(colX[0], valY1);
  display.print(noteNames[p % 12]); display.print((int)(p / 12) - 1);
  display.setCursor(colX[1], valY1);
  if (kick){
    // 100% is the default level (4x on the Seed); the knob reaches 200%.
    if (kickBpfMix[ch]) { display.print((uint16_t)kickBpfMix[ch] * 200 / 127); display.print('%'); }
    else display.print("OFF");
  }
  else display.print(scaleNames[sm]);
  display.setCursor(colX[2], valY1);
  display.print(octaveSpread[ch]);

  // Row 2 labels
  display.setCursor(colX[0], lblY2);
  display.print(kick ? (kickMenu1ReverbSelected[ch] ? "REV INT" : "PUMP") : "SLD");
  display.setCursor(colX[1], lblY2); display.print(kick ? "TMOD" : "GATE");
  display.setCursor(colX[2], lblY2); display.print(kick ? "TUNE" : "VEL");
  // Row 2 values
  display.setCursor(colX[0], valY2);
  if (kick) display.print(kickPerformance.parameterValue(kickMenu1ReverbSelected[ch]
                    ? KickPerformance::REVERB : KickPerformance::PUMP));
  else { display.print(randomSlideProb[ch]); display.print("%"); }
  display.setCursor(colX[1], valY2);
  if (kick){
    char rate[8];
    if(kickTailMod[ch]) snprintf(rate,sizeof(rate),"%.2fH",kickdaisy::tailModHz(kickTailMod[ch]));
    else snprintf(rate,sizeof(rate),"OFF");
    display.print(rate);
  } else {
    display.print(noteLenNames[noteLenIdx[ch]]);
    if (randomGateEnabled[ch]) display.print(" R"); // random-gate indicator
  }
  display.setCursor(colX[2], valY2);
  if(kick){ char tune[8]; snprintf(tune,sizeof(tune),"%+.2f",kickdaisy::tailPitchSemitones(channelVelocity[ch])); display.print(tune); }
  else display.print(channelVelocity[ch]);
  if (randomVelEnabled[ch]) display.print("R"); // random-velocity indicator

  oledFlush(display);
}

void SimpleSequencer::drawEuclidView(){
  // Menu 3 (Euclid): formatted like the Notes page — a header (pattern grid +
  // ON/OFF chip) over a 2x3 parameter grid whose columns line up with the 6
  // pots: P1 PULSE  P2 OFST  P3 SCALE / P4 VEL  P5 GATE  P6 SLD.
  display.clearDisplay();
  uint32_t now = millis();
  display.setTextColor(SH110X_WHITE);
  const char* scaleNames[] = {"OFF","MAJ","MIN","PEN","LOC","DIM","ATO"};
  uint8_t ch = selectedChannel;
  bool en = euclidEnabled[ch];
  uint8_t sm = euclidScaleMode[ch]; if (sm > 6) sm = 6;

  // ── HEADER: 16-step pattern (left) + ON/OFF chip (right) ─────────
  const uint8_t sq = 5, gap = 1, sx = 2, sy = 1;
  uint8_t lstep = localStep(ch);
  for (uint8_t s = 0; s < NUM_STEPS; s++){
    int x = sx + s * (sq + gap);
    uint16_t eI = editIdx(ch, s);
    bool active = en ? euclidPattern[ch][eI] : steps[ch][eI];
    bool isHead = isRunning && (s == lstep);
    if (isHead){
      display.fillRect(x, sy, sq, sq, SH110X_WHITE);
      if ((now / 125) % 2 == 0) display.fillRect(x+1, sy+1, 3, 3, SH110X_BLACK);
    } else if (active){
      display.fillRect(x, sy, sq, sq, SH110X_WHITE);
    } else {
      display.drawRect(x, sy, sq, sq, SH110X_WHITE);
    }
  }
  if (en){
    display.fillRect(100, 0, 24, 9, SH110X_WHITE);
    display.setTextColor(SH110X_BLACK);
    display.setCursor(105, 1); display.print("ON");
    display.setTextColor(SH110X_WHITE);
  } else {
    display.drawRect(100, 0, 24, 9, SH110X_WHITE);
    display.setCursor(103, 1); display.print("OFF");
  }
  display.drawFastHLine(0, 12, 128, SH110X_WHITE);

  // ── 2x3 PARAM GRID (columns line up with the 6 pots) ────────────
  const int colX[3] = {2, 45, 88};
  const int lblY1 = 16, valY1 = 26; // row 1 (pots 1-3)
  const int lblY2 = 42, valY2 = 52; // row 2 (pots 4-6)
  display.setTextSize(1);

  // Row 1 labels
  display.setCursor(colX[0], lblY1); display.print("PULS");
  display.setCursor(colX[1], lblY1); display.print("OFST");
  display.setCursor(colX[2], lblY1); display.print("SCALE");
  // Row 1 values
  display.setCursor(colX[0], valY1); display.print(pulses[ch]);
  display.setCursor(colX[1], valY1); display.print(euclidOffset[ch]);
  display.setCursor(colX[2], valY1); display.print(scaleNames[sm]);

  // Row 2 labels
  display.setCursor(colX[0], lblY2); display.print("VEL");
  display.setCursor(colX[1], lblY2); display.print("GATE");
  display.setCursor(colX[2], lblY2); display.print("SLD");
  // Row 2 values
  display.setCursor(colX[0], valY2); display.print(channelVelocity[ch]);
  display.setCursor(colX[1], valY2); display.print(noteLenNames[noteLenIdx[ch]]);
  display.setCursor(colX[2], valY2); display.print(randomSlideProb[ch]); display.print("%");

  oledFlush(display);
}

void SimpleSequencer::drawAcidView(){
  static const char* acidLabels[6]={"CUT","RES","ENV","DEC","ACC","WAV"};
  static const char* hooverLabels[6]={"BODY","SWARM","CHO","BAND","MOTION","BRUTAL"};
  bool h=audioMachine[selectedChannel]==AM_HOOVER;
  bool sc=audioMachine[selectedChannel]==AM_SCREECH;
  static const char* screechLabels[6]={"LENGTH","SWEEP","METAL","VOWEL","ERROR","BURN"};
  uint8_t *params=sc?screechParam[selectedChannel]:h?hooverParam[selectedChannel]:acidParam[selectedChannel];
  display.clearDisplay();display.setTextSize(1);display.setTextColor(SH110X_WHITE);
  display.setCursor(2,1);display.print(sc?"SCREECH ":h?"HOOVER ":"ACID ");
  display.print("CH");display.print(outputMidiChannel(selectedChannel)+1);display.print(" ");
  if(h){uint8_t t=hooverPeriod[selectedChannel];display.print(t==0?"OFF":t==1?"4 BAR":"8 BAR");}
  else if(sc)display.print(softsynth::SCREECH_STYLES[screechStyle[selectedChannel]]);
  else display.print(acidModded[selectedChannel]?"MODDED":"SMOOTH");
  if(skitterEnabled[selectedChannel]){display.setCursor(116,1);display.print("SK");}
  for(uint8_t i=0;i<6;++i){
    int x=2+(i%3)*43,y=i<3?15:39;
    display.setCursor(x,y);display.print(sc?screechLabels[i]:h?hooverLabels[i]:acidLabels[i]);
    display.setCursor(x,y+9);display.print(params[i]);
    display.drawRect(x,y+18,36,4,SH110X_WHITE);
    display.fillRect(x+1,y+19,(params[i]*34)/127,2,SH110X_WHITE);
  }
  oledFlush(display);
}

void SimpleSequencer::drawSynthFxView(){
  static const char* labels[6]={"BPF","TUBE","HPF","DLY","VERB","EROS"};
  display.clearDisplay();display.setTextSize(1);display.setTextColor(SH110X_WHITE);
  display.setCursor(2,1);display.print("FX CH");display.print(outputMidiChannel(selectedChannel)+1);
  if(audioMachine[selectedChannel]==AM_ACID){
    static const char* rates[5]={"OFF","1 BAR","2 BAR","4 BAR","8 BAR"};
    display.setCursor(52,1);display.print("BPF ");display.print(rates[acidBpfPeriod[selectedChannel]%5]);
  }
  for(uint8_t i=0;i<6;++i){
    int x=2+(i%3)*43,y=i<3?15:39;
    display.setCursor(x,y);display.print(i==0&&audioMachine[selectedChannel]==AM_ACID?"DEPTH":i==1?(synthDistModel[selectedChannel]?"RAT":"OFF"):labels[i]);
    display.setCursor(x,y+9);display.print(synthFx[selectedChannel][i]);
    display.drawRect(x,y+18,36,4,SH110X_WHITE);
    display.fillRect(x+1,y+19,(synthFx[selectedChannel][i]*34)/127,2,SH110X_WHITE);
  }
  oledFlush(display);
}

void SimpleSequencer::drawAcidCompView(){
  const uint8_t ch=selectedChannel;
  display.clearDisplay();display.setTextSize(1);display.setTextColor(SH110X_WHITE);
  display.setCursor(2,0);display.print("ACID BACK CH");display.print(outputMidiChannel(ch)+1);
  display.setTextSize(2);display.setCursor(8,9);display.print(acidCompAmount[ch]);
  display.setCursor(75,9);display.print(acidOutputLevel[ch]);
  display.setTextSize(1);display.setCursor(10,26);display.print("COMP ");display.print(acidCompEnabled[ch]?"ON":"BYPASS");
  display.setCursor(78,26);display.print("LEVEL");
  display.drawRect(8,35,52,4,SH110X_WHITE);display.fillRect(9,36,(acidCompAmount[ch]*50)/127,2,SH110X_WHITE);
  display.drawRect(72,35,52,4,SH110X_WHITE);display.fillRect(73,36,(acidOutputLevel[ch]*50)/127,2,SH110X_WHITE);
  char time[8];microtiming::Format(microTimeUi[TG_ACID],time);
  display.setCursor(0,42);display.print("K3 ACID TIME ");display.print(time);
  // K4 push: what the 16 step buttons do, inverted while they are kick pads.
  if(stepKickMode){
    display.fillRect(0,52,128,12,SH110X_WHITE);display.setTextColor(SH110X_BLACK);
    display.setCursor(2,54);display.print("K4 STEPS: KICK MODE");
    display.setTextColor(SH110X_WHITE);
  }else{display.setCursor(2,54);display.print("K4 STEPS: LIVE STEPS");}
  oledFlush(display);
}

void SimpleSequencer::drawStepVisualiser(){
  // Original single-channel grid layout, restored.
  display.clearDisplay();
  uint32_t now = millis();

  // Channel + mute state now shown on the channel LEDs, so no tab strip here.
  display.setTextColor(SH110X_WHITE);

  // ── STEP GRID: 16 steps in 2 rows of 8 ───────────────────────
  // Each cell is 14px wide x 16px tall with 2px gap. gridX=1 to fit cleanly.
  const uint8_t cellW = 14, cellH = 16, gapX = 2, gapY = 3;
  const uint8_t gridX = 1, gridY = 6;

  for (uint8_t s = 0; s < NUM_STEPS; s++){
    uint8_t col = s % 8;
    uint8_t row = s / 8;
    int x = gridX + col * (cellW + gapX);
    int y = gridY + row * (cellH + gapY);

    bool active = isStepActive(selectedChannel, editIdx(selectedChannel, s));
    bool isPlayhead = isRunning && (s == currentStep);

    if (isPlayhead){
      display.fillRect(x, y, cellW, cellH, SH110X_WHITE);
      if ((now / 125) % 2 == 0){
        display.fillRect(x+4, y+5, 6, 6, SH110X_BLACK);
      }
    } else if (active){
      display.fillRect(x, y, cellW, cellH, SH110X_WHITE);
      uint16_t eI = editIdx(selectedChannel, s);
      uint8_t fs = fillState[selectedChannel][eI];
      if (fs == 1){
        display.setTextColor(SH110X_BLACK);
        display.setTextSize(1);
        display.setCursor(x + 4, y + 4);
        display.print('F');
      } else if (fs == 2){
        display.drawLine(x+2, y+3, x+cellW-3, y+cellH-4, SH110X_BLACK);
        display.drawLine(x+cellW-3, y+3, x+2, y+cellH-4, SH110X_BLACK);
      }
      if (stepSlide[selectedChannel][eI]){
        display.fillTriangle(x+cellW-4, y+cellH-1,
                             x+cellW-1, y+cellH-4,
                             x+cellW-1, y+cellH-1, SH110X_BLACK);
      }
    } else {
      display.drawRect(x, y, cellW, cellH, SH110X_WHITE);
    }

    uint16_t eIr = editIdx(selectedChannel, s);
    uint8_t rIdx = stepRatchet[selectedChannel][eIr];
    if (rIdx == 0 && trigMachine[selectedChannel] != TM_OFF) rIdx = machineRatchet[selectedChannel][s];
    if (rIdx > 0){
      display.fillRect(x+1, y+1, 2, 2, active ? SH110X_BLACK : SH110X_WHITE);
    }
  }

  // ── BOTTOM BAR ───────────────────────────────────────────────
  display.setTextSize(1);
  display.setTextColor(SH110X_WHITE);
  const char spinFrames[] = {'-','\\','|','/'};
  uint8_t spinFrame = (now / 120) % 4;
  display.setCursor(2, 57);
  display.print(isRunning ? spinFrames[spinFrame] : '.');
  display.setCursor(34, 57);
  display.print("BPM:");
  display.print(bpm);
  if (fillModeActive && ((now / 250) % 2 == 0)){
    display.setCursor(98, 57);
    display.print("FILL");
  } else if (isRunning){
    display.setCursor(98, 57);
    display.print(currentStep + 1);
    display.print("/");
    display.print(NUM_STEPS);
  }

  oledFlush(display);
}

void SimpleSequencer::drawTrigMachineView(){
  display.clearDisplay();
  static const char* machineNames[TM_COUNT] = {
    "OFF", "KICK", "HIHAT", "SNARE", "ANTIK", "PERC", "EUCL"
  };

  // Channel + mute state now shown on the channel LEDs, so no tab strip here.
  display.setTextColor(SH110X_WHITE);

  // Param row: machine | density | shift  (+ kick extras when KICK is active)
  uint8_t ch = selectedChannel;
  uint8_t m = trigMachine[ch];
  if (m >= TM_COUNT) m = 0;
  uint8_t poolMax = machinePoolMax(m);
  display.setTextSize(1);
  if (m == TM_KICK){
    // Compact kick layout — fits all six in 120 px. Density shows as N/max.
    display.setCursor(2, 2);
    display.print("KCK D"); display.print(trigDensity[ch]); display.print("/"); display.print(poolMax);
    display.print(" S"); display.print(trigShift[ch]);
    display.print(" P"); display.print(kickNoteSpread[ch]);
    display.print(" R"); display.print(kickRatchetProb[ch]);
    display.print(kickExtrasAreFills[ch] ? " F" : "");
  } else {
    display.setCursor(2, 2);
    display.print("M:"); display.print(machineNames[m]);
    display.setCursor(56, 2);
    display.print("D:"); display.print(trigDensity[ch]);
    if (poolMax > 0){ display.print("/"); display.print(poolMax); }
    display.setCursor(104, 2);
    display.print("S:"); display.print(trigShift[ch]);
  }

  // Step grid: 2 rows x 8 cols, showing machine + overlay state
  // Empty box = machine off, no override
  // Filled box = machine on, no override (auto-on)
  // Box with X = forced on by overlay
  // Box with - through it = forced off by overlay
  // Cell width 13 + 2px gap = 15 per step. 8 cells = 118 px starting at x=4
  // → last cell ends at x=122, inside the safe area.
  const uint8_t cellW = 13, cellH = 16, gapX = 2, gapY = 3;
  const uint8_t startX = 4, startY = 16;
  for (uint8_t s = 0; s < NUM_STEPS; s++){
    uint8_t col = s % 8;
    uint8_t row = s / 8;
    int x = startX + col * (cellW + gapX);
    int y = startY + row * (cellH + gapY);
    uint16_t eIdx = editIdx(ch, s);
    bool autoOn = (m != TM_OFF) ? machinePattern[ch][s] : steps[ch][eIdx];
    uint8_t ov = machineOverlay[ch][eIdx];
    bool finalOn = isStepActive(ch, eIdx);

    if (finalOn){
      display.fillRect(x, y, cellW, cellH, SH110X_WHITE);
      if (ov == 1){
        // Force-on marker: small black plus inside
        display.drawLine(x+5, y+5, x+5, y+10, SH110X_BLACK);
        display.drawLine(x+3, y+7, x+9, y+7, SH110X_BLACK);
      }
    } else {
      display.drawRect(x, y, cellW, cellH, SH110X_WHITE);
      if (ov == 2){
        // Force-off marker: line through it
        display.drawLine(x+1, y+cellH/2, x+cellW-2, y+cellH/2, SH110X_WHITE);
      } else if (autoOn){
        // Hint: machine wanted this on but overlay turned it off
        display.drawPixel(x + cellW/2, y + cellH/2, SH110X_WHITE);
      }
    }
    // Current step playhead
    if (s == currentStep){
      display.drawFastHLine(x, y + cellH + 1, cellW, SH110X_WHITE);
    }
  }

  display.setCursor(2,55);display.print("A:");
  display.print(gestaltRow(ch)?"EXT RADS":audioMachine[ch]==AM_SCREECH?"SCREECH":audioMachine[ch]==AM_ACID?"ACID":audioMachine[ch]==AM_HOOVER?"HOOVER":"NONE");
  display.setCursor(63,55);display.print("K1:PRESS");
  oledFlush(display);
}

// --- Secondary OLED: global overview dashboard ------------------------------
// Layout (128x64):
//   Top bar  (y=0..11):  ▶/■ transport, BPM, step counter
//   Playhead arrow at y=12 above the grid
//   Channel grid (y=14..48): 7 rows × 16 steps, channel number on left, mute marker right
//   Footer (y=52..63):  active menu name + held channel
// Draw a stylised machine icon centred at (cx, cy). Used for Menu 4 screen 2.
static void drawMachineIcon(Adafruit_SH1106G& d, int cx, int cy, uint8_t machine){
  // Icons shrunk to a 22x22 bounding box so the layout never clips the top
  // of the screen and there is breathing room above the machine title.
  switch (machine){
    case SimpleSequencer::TM_KICK: {
      d.fillCircle(cx, cy, 11, SH110X_WHITE);
      break;
    }
    case SimpleSequencer::TM_HIHAT: {
      for (int o = -1; o <= 1; o++){
        d.drawLine(cx - 10 + o, cy - 10, cx + 10 + o, cy + 10, SH110X_WHITE);
        d.drawLine(cx + 10 + o, cy - 10, cx - 10 + o, cy + 10, SH110X_WHITE);
      }
      break;
    }
    case SimpleSequencer::TM_SNARE: {
      d.fillTriangle(cx, cy - 11, cx - 11, cy + 9, cx + 11, cy + 9, SH110X_WHITE);
      break;
    }
    case SimpleSequencer::TM_ANTIKICK: {
      d.drawCircle(cx, cy, 11, SH110X_WHITE);
      d.drawCircle(cx, cy, 10, SH110X_WHITE);
      d.fillCircle(cx, cy, 3, SH110X_WHITE);
      break;
    }
    case SimpleSequencer::TM_PERC: {
      d.fillCircle(cx - 6, cy - 6, 3, SH110X_WHITE);
      d.fillCircle(cx + 6, cy - 6, 3, SH110X_WHITE);
      d.fillCircle(cx - 6, cy + 6, 3, SH110X_WHITE);
      d.fillCircle(cx + 6, cy + 6, 3, SH110X_WHITE);
      d.fillCircle(cx, cy, 2, SH110X_WHITE);
      break;
    }
    case SimpleSequencer::TM_EUCLID: {
      d.drawCircle(cx, cy, 11, SH110X_WHITE);
      d.drawCircle(cx, cy, 7, SH110X_WHITE);
      d.drawCircle(cx, cy, 3, SH110X_WHITE);
      break;
    }
    default: { // TM_OFF — two thick horizontal lines (mute mark)
      d.fillRect(cx - 10, cy - 2, 20, 4, SH110X_WHITE);
      break;
    }
  }
}

// Menu 1, screen 2, on a KICK channel: the kick the Daisy will play, drawn
// by KickShapeModel from the same formulas the Daisy uses (and previewable on
// the desktop with test/kick_view/run.sh).
void SimpleSequencer::drawKickShapeView(){
  uint8_t ch = (heldChannel >= 0) ? (uint8_t)heldChannel : selectedChannel;
  const KickPerformance::ControllerState& ks = kickPerformance.state();
  KickShapeInputs in;
  in.note = channelPitch[ch];
  in.shape = ks.kickShape;
  in.sweepTime = kickSweepTime[ch];
  in.velocity = channelVelocity[ch];
  in.wave = 0; // the oscillator is always the sine
  in.decay = ks.decay;
  in.tailOn = ks.tailDelayEnabled;
  in.tailAmount = ks.tailDelayAmount;
  in.punch = kickMixer.punch();
  in.sub = kickMixer.sub();
  in.tmod = kickTailMod[ch];
  in.belly = kickMixer.belly();
  in.bpm = bpm;
  // The cursor runs across while this channel's last hit is sounding.
  uint32_t since = millis() - chTrigMs[ch];
  in.elapsedMs = (isRunning && chTrigMs[ch] != 0 && since < 1000) ? (int32_t)since : -1;
  drawKickShape(display2, in, SH110X_WHITE, SH110X_INVERSE);
  oledFlush(display2);
}

// ── Momentary kick pads (6 REVERSE, 8 DRIVE, 13 BPF LFO) ──────────────────
// Sent from the foreground on change; the Seed applies reverse at its next
// kick, the BPF LFO at its next kick or quarter, drive immediately
// (smoothed). Unsent changes retry on the next loop pass when the MIDI queue
// has room.
void SimpleSequencer::serviceKickPadOverrides(){
  const uint8_t status=0xB0|softsynth::KICK_CHANNEL;
  const KickPerformance::ControllerState& ks=kickPerformance.state();

  // Step 6: reverse while held, otherwise the Menu 2 reverse setting.
  const bool reverse=kickPadReverseHeld||ks.reverseEnabled;
  if(reverse!=kickPadReverseSent && midiSendMessage(status,41,reverse?127:0,true))
    kickPadReverseSent=reverse;

  // Step 8: the selected Mackie/Tube amount flips while held: up to maximum
  // when it is below halfway, down to clean when it is at halfway or above.
  const uint8_t model=ks.selectedCharacterModel;
  const uint8_t cc=model==1?49:model==2?73:48;
  const KickPerformance::Parameter param=model==1?KickPerformance::TUBE:model==2?KickPerformance::RAT:KickPerformance::MACKIE;
  const uint8_t user=kickPerformance.parameterValue(param);
  if(kickPadDriveHeld){
    // A knob turn (sent by KickPerformance) or a model switch while held
    // overrides the flip, so re-apply it.
    if(user!=kickPadDriveUserSeen || cc!=kickPadDriveCC){kickPadDriveSent=255;kickPadDriveUserSeen=user;}
    kickPadDriveCC=cc;
    const uint8_t flipped=user>=64?0:127;
    if(kickPadDriveSent!=flipped && midiSendMessage(status,cc,flipped,true))kickPadDriveSent=flipped;
  }else if(kickPadDriveSent!=255){
    // Released: restore the knob's own value once.
    if(midiSendMessage(status,kickPadDriveCC,user,true)){kickPadDriveSent=255;kickPadDriveUserSeen=255;}
  }

  // Step 13: BPF LFO while held.
  if(kickBpfLfoHeld!=kickBpfLfoSent &&
     midiSendMessage(status,heldfx::KICK_BPF_LFO,kickBpfLfoHeld?127:0,true))
    kickBpfLfoSent=kickBpfLfoHeld;
}

// ── Kick pad feedback on screen 2 ─────────────────────────────────────────
// While KICK is selected, pressing a step pad shows what it does (and live
// values where there are any) for as long as it is held plus a short linger.
// Pads 5, 9 and 10 keep their own held-FX screen (renderHeldFx).
void SimpleSequencer::noteKickPad(uint8_t i,bool down){
  if(i>=NUM_STEPS || i==4 || i==8 || i==9)return;
  const uint16_t bit=(uint16_t)(1u<<i);
  if(down){kickPadsDown|=bit;kickPadShown=(uint8_t)(i+1);}
  else{
    if(!(kickPadsDown&bit))return;
    kickPadsDown&=(uint16_t)~bit;
  }
  kickPadShownMs=millis();
  kickPadFrameMs=0; // draw on the next pass
}

bool SimpleSequencer::kickPadOverlayActive(uint32_t now) const{
  if(!kickPadShown || !kickPadScope() || heldFxButtons.Selected())return false;
  return kickPadsDown!=0 || (uint32_t)(now-kickPadShownMs)<900u;
}

void SimpleSequencer::drawKickPadOverlay(uint32_t now){
  static const char* const NOTE[12]={"C","C#","D","D#","E","F","F#","G","G#","A","A#","B"};
  struct PadText{const char* name; const char* what;};
  static const PadText PADS[16]={
    {"MUTE","new hits muted"},        {"RANDOM HPF","140-800 Hz per hold"},
    {"PITCH +1","up one semitone"},   {"PUNCH END","hits cut at PUNCH END"},
    {"",""},                          {"REVERSE","kicks play reversed"},
    {"RANDOM CUE","new cue rolled"},  {"DRIVE","distortion flips"},
    {"",""},                          {"",""},
    {"LEVEL DOWN","fades out over 2 s"},{"DUB ECHO","echo builds while held"},
    {"BPF LFO","sweeps once per bar"},{"PREVIOUS","back to previous kick"},
    {"AUDITION","hear the cue while held"},{"KEEP CUE","cue becomes the kick"}};
  const uint8_t pad=kickPadShown;            // 1..16
  if(!pad)return;
  const PadText& t=PADS[pad-1];
  const bool held=(kickPadsDown>>(pad-1))&1u;
  auto preset=[&](const KickPreset& k,char* out,size_t n){
    snprintf(out,n,"%s%d D%u S%u",NOTE[k.note%12],(int)(k.note/12)-1,
             (unsigned)(k.decay*100u/127u),(unsigned)(k.shape*100u/127u));
  };

  display2.clearDisplay();
  display2.setTextColor(SH110X_WHITE);
  display2.setTextSize(1);
  char line[32];
  snprintf(line,sizeof(line),"KICK PAD %u",(unsigned)pad);
  display2.setCursor(2,0);display2.print(line);
  const char* state=held?"HELD":"OFF";
  display2.setCursor(126-6*(int)strlen(state),0);display2.print(state);

  display2.setTextSize(2);
  display2.setCursor(2,11);display2.print(t.name);
  display2.setTextSize(1);
  display2.setCursor(2,30);display2.print(t.what);

  // Live value / consequence line.
  line[0]=0;
  switch(pad){
    case 2:
      if(held && kickHeldRandomHpfValue){
        const float hz=140.f*powf(800.f/140.f,float(kickHeldRandomHpfValue-1)/126.f);
        snprintf(line,sizeof(line),"HPF %.0f Hz",hz);
      } else snprintf(line,sizeof(line),"%s",held?"rolls on next kick":"");
      break;
    case 3:{
      const uint8_t n=(uint8_t)constrain((int)kickCurrentPreset.note+1,0,127);
      snprintf(line,sizeof(line),"plays %s%d",NOTE[n%12],(int)(n/12)-1);
      break;}
    case 7: case 15:{
      char p[20];preset(kickCuePreset,p,sizeof(p));
      snprintf(line,sizeof(line),"CUE %s",p);
      break;}
    case 14:{
      char p[20];preset(kickPreviousPreset,p,sizeof(p));
      snprintf(line,sizeof(line),"PREV %s",p);
      break;}
    case 16:{
      char p[20];preset(kickCuePreset,p,sizeof(p));
      snprintf(line,sizeof(line),"NEW %s",p);
      break;}
    case 6:
      snprintf(line,sizeof(line),"%s",held?"from the next kick":"back to your setting");
      break;
    case 8:{
      const uint8_t model=kickPerformance.state().selectedCharacterModel;
      const KickPerformance::Parameter param=model==1?KickPerformance::TUBE:model==2?KickPerformance::RAT:KickPerformance::MACKIE;
      const uint8_t user=kickPerformance.parameterValue(param);
      const unsigned from=(unsigned)(user*100u/127u), to=user>=64?0u:100u;
      const char* name=model==1?"TUBE":model==2?"RAT":"MACKIE";
      if(held)snprintf(line,sizeof(line),"%s %u%% > %u%%",name,from,to);
      else snprintf(line,sizeof(line),"%s back to %u%%",name,from);
      break;}
    case 13:
      snprintf(line,sizeof(line),"%s",held?"starts on next kick":"fades on next kick");
      break;
    case 1: case 4: case 11: case 12:
      snprintf(line,sizeof(line),"%s",held?"from the next kick":"released");
      break;
    default: break;
  }
  display2.setCursor(2,41);display2.print(line);

  // All 16 pads: held pads filled, the shown pad underlined.
  for(uint8_t k=0;k<16;++k){
    const int x=1+k*8;
    if((kickPadsDown>>k)&1u)display2.fillRect(x,52,6,6,SH110X_WHITE);
    else display2.drawRect(x,52,6,6,SH110X_WHITE);
    if(k==pad-1)display2.drawFastHLine(x,60,6,SH110X_WHITE);
  }
  (void)now;
  oledFlush(display2);
}

void SimpleSequencer::drawNotesKeyboard(){
  // Secondary OLED for Menu 1: piano-roll of the selected channel's notes.
  // X = steps (only the channel's active pattern length), Y = pitch (higher =
  // nearer the top), block width = note length (clipped to the next note so
  // bars don't overlap). When running it follows the page that's PLAYING, so a
  // multi-page channel scrolls through its pages; when stopped it shows the
  // edit page. Only steps that actually trigger are drawn (isStepActive).
  if (isKickChannel((heldChannel >= 0) ? (uint8_t)heldChannel : selectedChannel)){
    drawKickShapeView();
    return;
  }
  display2.clearDisplay();
  display2.setTextColor(SH110X_WHITE);
  static const char* noteNames[]  = {"C","C#","D","D#","E","F","F#","G","G#","A","A#","B"};
  static const char* scaleNames[] = {"OFF","MAJOR","MINOR","PENTA","LOCR","DIM","ATONL"};
  uint8_t ch = (heldChannel >= 0) ? (uint8_t)heldChannel : selectedChannel;
  uint8_t sm = euclidScaleMode[ch]; if (sm > 6) sm = 6;

  // Page to show: the playing page while running, otherwise the edit page.
  uint8_t playPg = (numPages[ch] > 0) ? (uint8_t)(globalPage % numPages[ch]) : 0;
  uint8_t dispPg = isRunning ? playPg : editPage[ch];
  uint16_t base  = (uint16_t)dispPg * NUM_STEPS;
  uint8_t nSteps = numSteps[ch]; if (nSteps < 1) nSteps = 1; if (nSteps > NUM_STEPS) nSteps = NUM_STEPS;

  // Header: root note, scale, page (channel shown on the LEDs now).
  display2.setTextSize(1);
  uint8_t rootN = channelPitch[ch];
  display2.setCursor(2, 1);
  display2.print(noteNames[rootN % 12]); display2.print((int)(rootN / 12) - 1);
  display2.setCursor(44, 1);
  display2.print(scaleNames[sm]);
  display2.setCursor(98, 1);
  display2.print("P"); display2.print(dispPg + 1); display2.print("/"); display2.print(numPages[ch]);
  display2.drawFastHLine(0, 10, 128, SH110X_WHITE);

  const int plotTop = 13, plotBot = 62; // 1px bottom margin
  const int plotH = plotBot - plotTop;
  // Column width scales to the pattern length so all steps fill the width.
  // Reserve a strip on the right for the contour-bias arrow.
  const int x0 = 1;
  const int plotW = 116;

  // ── Contour-bias arrow (Function + encoder 3) ───────────────────
  // Grows upward for an ascending bias, downward for descending.
  {
    int cb = contourBias[ch];
    int axc = 123;
    int midY = (plotTop + plotBot) / 2;
    int maxLen = (plotH / 2) - 1;
    int len = (abs(cb) * maxLen) / 100;
    if (cb == 0){
      display2.drawFastHLine(axc - 2, midY, 5, SH110X_WHITE);
    } else if (cb > 0){
      display2.drawFastVLine(axc, midY - len, len, SH110X_WHITE);
      display2.drawLine(axc, midY - len, axc - 2, midY - len + 3, SH110X_WHITE);
      display2.drawLine(axc, midY - len, axc + 2, midY - len + 3, SH110X_WHITE);
    } else {
      display2.drawFastVLine(axc, midY, len, SH110X_WHITE);
      display2.drawLine(axc, midY + len, axc - 2, midY + len - 3, SH110X_WHITE);
      display2.drawLine(axc, midY + len, axc + 2, midY + len - 3, SH110X_WHITE);
    }
  }

  // Collect the triggered notes on the display page and find the pitch span.
  uint8_t pv[NUM_STEPS], wd[NUM_STEPS];
  bool act[NUM_STEPS];
  int loP = 127, hiP = 0; bool any = false;
  for (uint8_t s = 0; s < nSteps; s++){
    uint16_t eI = base + s;
    act[s] = isStepActive(ch, eI);
    if (!act[s]) continue;
    uint8_t pitchV = (pitch[ch][eI] == 255) ? channelPitch[ch] : pitch[ch][eI];
    uint8_t li     = (noteLen[ch][eI] == 255) ? noteLenIdx[ch] : noteLen[ch][eI];
    if (li >= NOTE_LEN_COUNT) li = noteLenIdx[ch];
    uint8_t w = noteLenTicks[li] / 6; // 6 ticks == one 1/16 step
    if (w < 1) w = 1;
    if (w > nSteps) w = nSteps;
    pv[s] = pitchV; wd[s] = w;
    if (pitchV < loP) loP = pitchV;
    if (pitchV > hiP) hiP = pitchV;
    any = true;
  }

  if (!any){
    display2.setCursor(16, 34);
    display2.print("(no active notes)");
    oledFlush(display2);
    return;
  }

  // Pad the range a touch and enforce a minimum span so single-note patterns
  // don't draw a giant block across the whole screen.
  loP -= 1; hiP += 1; if (loP < 0) loP = 0;
  int range = hiP - loP;
  if (range < 4){ int c = (hiP + loP) / 2; loP = c - 2; hiP = c + 2; if (loP < 0){ hiP -= loP; loP = 0; } range = hiP - loP; }
  if (range < 1) range = 1;

  // Helper: x pixel for the start of step s (columns scaled to nSteps).
  auto colX = [&](int s){ return x0 + (s * plotW) / nSteps; };

  // Playhead column.
  if (isRunning){
    int px = colX(localStep(ch));
    display2.drawFastVLine(px, plotTop, plotH, SH110X_WHITE);
  }

  // Draw the note blocks. Width is the note length but clipped to the next
  // active step so adjacent bars read as separate notes.
  const int bh = 3;
  for (uint8_t s = 0; s < nSteps; s++){
    if (!act[s]) continue;
    // distance to the next active step (cap the bar there)
    int span = wd[s];
    for (int d = 1; d < (int)nSteps; d++){
      if (act[(s + d) % nSteps]){ if (d < span) span = d; break; }
    }
    int x = colX(s) + 1;
    int xEnd = colX(s + span); // start of the step after this note ends
    int w = xEnd - x - 1; if (w < 2) w = 2; if (x + w > x0 + plotW) w = x0 + plotW - x;
    int y = plotBot - (int)((long)(pv[s] - loP) * (plotH - bh) / range);
    if (y < plotTop) y = plotTop;
    if (y > plotBot - bh) y = plotBot - bh;
    display2.fillRect(x, y, w, bh, SH110X_WHITE);
  }

  oledFlush(display2);
}

void SimpleSequencer::drawOverview(){
  display2.clearDisplay();
  display2.setTextColor(SH110X_WHITE);
  uint32_t now = millis();
  uint8_t ch = (heldChannel >= 0) ? (uint8_t)heldChannel : selectedChannel;

  if(heldChannel < 0 && (gestaltRadsPage() || gestaltPumpPage())){ drawGestaltView(display2, true); return; }
  if(activeMenu==2 && synthMachine(ch)){
    static const char* names[6]={"BAND-PASS","TUBE SEND","HIGH-PASS","CLOCK DELAY","REVERB","TRACK EROSION"};
    uint8_t focus=lastTouchedPot>=0?uint8_t(lastTouchedPot):0;
    uint8_t value=synthFx[ch][focus];
    display2.setTextSize(1);display2.setCursor(2,1);
    display2.print(focus==0&&audioMachine[ch]==AM_ACID?"DUAL INVERTED BPF":focus==1&&synthDistModel[ch]?"RAT DISTORTION":names[focus]);
    display2.setTextSize(2);display2.setCursor(2,14);display2.print(value);
    display2.setTextSize(1);display2.setCursor(2,53);
    if(focus==0&&audioMachine[ch]==AM_ACID){
      static const char* rates[5]={"OFF","1 BAR","2 BAR","4 BAR","8 BAR"};
      display2.print("K1 PUSH: ");display2.print(rates[acidBpfPeriod[ch]%5]);
    }else if(focus==5)display2.print("FREQ FOLLOWS NOTE");
    else if(focus==3)display2.print("1/8 CLOCKED + HPF");
    else if(focus==4)display2.print("AUTO HP SEND/RETURN");
    else if(focus==1)display2.print("CLICK: TUBE / MACK");
    else display2.print("DRY AT ZERO");
    for(int x=1;x<126;++x){
      float t=x/125.f,shape=focus==0?expf(-18.f*(t-.2f-value/180.f)*(t-.2f-value/180.f)):
        focus==2?t*t:focus==4?(1-t)*sinf(t*30.f)*.7f:sinf(t*6.283185f*(1+value/24.f))*(1-t*.35f);
      display2.drawPixel(x,38-int(shape*9),SH110X_WHITE);
    }
    oledFlush(display2);return;
  }

  if(activeMenu==4 && (synthMachine(ch) || gestaltRow(ch))){
    static const char* patterns[TM_COUNT]={"OFF","KICK","HIHAT","SNARE","ANTIKICK","PERC","EUCLID"};
    display2.setTextSize(1);display2.setCursor(2,1);display2.print(gestaltRow(ch)?"STEPS SEND NO MIDI":"AUDIO MACHINE");
    display2.setTextSize(2);display2.setCursor(2,12);display2.print(gestaltRow(ch)?"EXT RADS":audioMachine[ch]==AM_SCREECH?"SCREECH":audioMachine[ch]==AM_ACID?"ACID":"HOOVER");
    display2.setTextSize(1);display2.setCursor(2,31);display2.print("PAT:");display2.print(patterns[trigMachine[ch]]);
    display2.setCursor(2,43);display2.print("K1 TURN: PATTERN");
    display2.setCursor(2,55);display2.print("K1 PRESS: AUDIO");oledFlush(display2);return;
  }
  if(activeMenu==6 && synthMachine(ch) && acidCompMode){
    display2.setTextSize(1);display2.setCursor(2,1);display2.print("COMP ");display2.print(acidCompEnabled[ch]?"ON":"BYPASS");
    display2.setCursor(70,1);display2.print("VOL ");display2.print(acidOutputLevel[ch]);
    display2.drawRect(2,15,124,6,SH110X_WHITE);display2.fillRect(3,16,(acidCompAmount[ch]*122)/127,4,SH110X_WHITE);
    display2.drawRect(2,30,124,6,SH110X_WHITE);display2.fillRect(3,31,(acidOutputLevel[ch]*122)/127,4,SH110X_WHITE);
    display2.setCursor(2,40);display2.print("K1 AMOUNT / PRESS=ON-OFF");
    display2.setCursor(2,48);display2.print("K2 LEVEL K3 TIME");
    display2.setCursor(2,56);display2.print(stepKickMode?"K4 PUSH: LIVE STEPS":"K4 PUSH: KICK MODE");
    oledFlush(display2);return;
  }
  if(activeMenu==6 && synthMachine(ch)){
    bool h=audioMachine[ch]==AM_HOOVER;
    bool sc=audioMachine[ch]==AM_SCREECH;
    static const char* screechNames[6]={"SHOT LENGTH","PITCH SWEEP","FM METAL","VOWEL / FORMANT","SEEDED ERRORS","BURN / DRIVE"};
    static const char* names[6]={"BODY / TAIL","PWM / SWARM","ENSEMBLE","BAND / SCREAM","STEREO MOTION","BRUTAL"};
    static const char* acidNames[6]={"CUTOFF","RESONANCE","ENV MOD","DECAY","ACCENT","SAW / SQUARE"};
    uint8_t focus=lastTouchedPot>=0?uint8_t(lastTouchedPot):0;
    uint8_t value=sc?screechParam[ch][focus]:h?hooverParam[ch][focus]:acidParam[ch][focus];
    if(h && isFunctionHeld() && focus==3)value=hooverMix[ch];
    if(h && isFunctionHeld() && focus==5)value=hooverLevel[ch];
    if(!h && isFunctionHeld() && focus==5)value=sc?screechLevel[ch]:acidLevel[ch];
    display2.setTextSize(1);display2.setCursor(2,1);
    display2.print(h && isFunctionHeld() && focus==3?"PARALLEL MIX":(isFunctionHeld() && focus==5)?"OUTPUT TRIM":sc?screechNames[focus]:h?names[focus]:acidNames[focus]);
    display2.setTextSize(2);display2.setCursor(2,14);display2.print(value);
    display2.setTextSize(1);display2.setCursor(2,54);
    if(focus==3){
      display2.print(skitterEnabled[ch]?"SK ON ":"SK OFF ");
      display2.print(softsynth::SKITTER_TIMING[skitterTiming[ch]]);
      display2.print(" FN");
    }else if(focus==1){display2.print("CLICK: ");display2.print(synthDistModel[ch]?"RAT ON":"RAT OFF");}
    else if(h){display2.print(focus==4?"CLICK: OFF/4/8":focus==3?"FN: BAND MIX":focus==5?"FN: TRIM":"DCO > ENSEMBLE");}
    else if(sc){
      if(focus==2){display2.print("CLICK: ");display2.print(softsynth::SCREECH_STYLES[screechStyle[ch]]);}
      else display2.print(focus==5?"FN: TRIM":"RESET ON EVERY SHOT");
    }
    else if(focus==0){display2.print("CLICK: ");display2.print(acidModded[ch]?"MODDED":"SMOOTH");}
    else display2.print("SLIDE + ACC FROM SEQ");
    for(int x=1;x<126;++x){
      float t=x/125.f;
      float shape=sc?sin(t*6.283185f*(2+value/12.f))*sin(t*3.141593f):h?sin(t*6.283185f*(1+value/32.f))*(1-t*.4f):exp(-t*(1+value/20.f));
      int y=39-int(shape*9);display2.drawPixel(x,y,SH110X_WHITE);
    }
    oledFlush(display2);return;
  }

  // ── Menu 2: Analog CV outputs — focused out's mode view ─────────
  // FIX: big voltage + bar. GATE: filled block while the source channel's note
  // sounds. TRIG: flash on each trigger. LFO: one waveform cycle with a moving
  // phase dot + rate readout.
  if (activeMenu == 6){
    uint8_t o = cvFocus;
    uint8_t sc = cvChannel[o];
    display2.setTextSize(1);
    display2.setCursor(2, 1);
    display2.print("CV"); display2.print(o + 1);
    display2.print(" "); display2.print(CV_MODE_NAMES[cvMode[o]]);
    display2.print(" CH"); display2.print(sc + 1);
    display2.setCursor(96, 1);
    display2.print(pixiPresent ? "OK" : "--");
    display2.drawFastHLine(0, 11, 128, SH110X_WHITE);

    const int top = 16, bot = 60, h = bot - top;
    switch (cvMode[o]){
      case CV_FIX: {
        display2.setTextSize(2);
        display2.setCursor(8, 26);
        display2.print(cvVolts[o], 2); display2.print("V");
        display2.setTextSize(1);
        display2.drawRect(8, 48, 112, 8, SH110X_WHITE);
        int fw = (int)(cvVolts[o] / 10.0f * 110.0f);
        if (fw > 0) display2.fillRect(9, 49, fw, 6, SH110X_WHITE);
        break;
      }
      case CV_GATE: {
        bool high = (lastNotePlaying[sc] < 128);
        if (high) display2.fillRect(34, top, 60, h - 10, SH110X_WHITE);
        else      display2.drawRect(34, top, 60, h - 10, SH110X_WHITE);
        display2.setCursor(46, bot - 6);
        display2.print(high ? "HIGH" : "LOW");
        break;
      }
      case CV_TRIG: {
        bool flash = (now - chTrigMs[sc] < 150);
        if (flash) display2.fillCircle(64, top + (h - 12) / 2, 14, SH110X_WHITE);
        else       display2.drawCircle(64, top + (h - 12) / 2, 14, SH110X_WHITE);
        display2.setCursor(2, bot - 6);
        display2.print("LEN "); display2.print(trigLenMs[o]); display2.print("ms");
        display2.setCursor(80, bot - 6);
        display2.print(cvVolts[o], 1); display2.print("V");
        break;
      }
      case CV_LFO: {
        // One cycle of the waveform across the plot, phase dot riding it.
        const int px0 = 4, pw = 120, wTop = top, wBot = bot - 10, wH = wBot - wTop;
        float per = lfoPeriodEff(o);
        float ph = (float)(now % (uint32_t)per) / per;
        int prevY = 0;
        for (int x = 0; x < pw; x++){
          float p = (float)x / (float)pw;
          float s;
          if (lfoShape[o] == 0)      s = p;
          else if (lfoShape[o] == 1) s = 0.5f * (1.0f - cosf(TWO_PI * p));
          else                       s = (p < 0.5f) ? 1.0f : 0.0f;
          int y = wBot - (int)(s * (float)wH);
          if (x > 0 && lfoShape[o] != 2 && abs(y - prevY) > 1){
            display2.drawLine(px0 + x - 1, prevY, px0 + x, y, SH110X_WHITE);
          } else {
            display2.drawPixel(px0 + x, y, SH110X_WHITE);
          }
          prevY = y;
        }
        // Phase dot.
        {
          float s;
          if (lfoShape[o] == 0)      s = ph;
          else if (lfoShape[o] == 1) s = 0.5f * (1.0f - cosf(TWO_PI * ph));
          else                       s = (ph < 0.5f) ? 1.0f : 0.0f;
          int dx = px0 + (int)(ph * (float)pw);
          int dy = wBot - (int)(s * (float)wH);
          display2.fillCircle(dx, dy, 2, SH110X_WHITE);
        }
        display2.setCursor(2, bot - 6);
        display2.print(LFO_SHAPE_NAMES[lfoShape[o]]);
        display2.setCursor(40, bot - 6);
        if (lfoSyncBpm[o]) display2.print(LFO_DIV_NAMES[lfoDivIdx[o]]);
        else { display2.print(lfoPeriodMs[o]); display2.print("ms"); }
        display2.setCursor(96, bot - 6);
        display2.print(cvVolts[o], 1); display2.print("V");
        break;
      }
      default: break;
    }
    oledFlush(display2);
    return;
  }

  // ── Menu 4: Trigger Machines — stripped-down focus view ─────────
  if (activeMenu == 4){
    uint8_t m = trigMachine[ch];
    if (m >= TM_COUNT) m = 0;
    static const char* names[TM_COUNT] = {
      "OFF", "KICK", "HIHAT", "SNARE", "ANTIKICK", "PERC", "EUCLID"
    };
    // Layout (KICK shown to scale, 64x64):
    //   y0..23   icon (centred at 64,12, radius 11 — small enough not to
    //            overlap the title below).
    //   y26..40  machine name in size-2 text, centred.
    //   y43..51  KICK live-params row (Spread / Ratchet / Fill chip).
    //   y54..62  density fill bar (Digitone-style segments).
    // Non-KICK layouts skip the kick row and let the density bar sit at the
    // same bottom slot.

    // KICK gives up the icon for the summed response of its three BPF bands.
    if (m == TM_KICK){
      static const char* const RND_NAMES[KICK_BPF_RANDOM_LEVELS] =
        {"OFF", "+/-1", "WIDE", "ALL"};
      const KickPerformance::ControllerState& ks = kickPerformance.state();
      uint8_t level = kickBpfRandom[ch] % KICK_BPF_RANDOM_LEVELS;
      uint8_t count = ks.bpfLayerCount & 3;

      const int base = 50, top = 23;
      // Value 0..127 maps linearly to x because this axis is logarithmic
      // from 85 Hz to 3.2 kHz; each resonant band is symmetric here.
      auto bandX = [](uint8_t v){ return 8.0f + (float)v * 112.0f / 127.0f; };

      display2.setTextSize(1);
      display2.setCursor(2, 0);
      display2.print("KICK");
      display2.setCursor(34, 0);
      display2.print("RND "); display2.print(RND_NAMES[level]);
      // Brief invert so a press that lands on OFF still reads as a press.
      if (now < bpfRandomFocusEndMs){
        display2.fillRect(32, -1, 58, 10, SH110X_INVERSE);
      }
      // Filled pips are active layers; hollow pips show dialled-in layers.
      for (uint8_t i = 0; i < 3; i++){
        int px = 100 + i * 9;
        if (i < count) display2.fillRect(px, 2, 6, 6, SH110X_WHITE);
        else           display2.drawRect(px, 2, 6, 6, SH110X_WHITE);

        // Always expose the center frequency for every peak. Three compact
        // readouts sit above the response plot; inactive bands stay visible.
        float hz = kickdaisy::bpfHz(ks.bpfFrequencyValue[i]);
        char bandText[9];
        if (hz < 1000.f) snprintf(bandText,sizeof(bandText),"%u:%.0f",i+1,hz);
        else snprintf(bandText,sizeof(bandText),"%u:%.1fk",i+1,hz/1000.f);
        display2.setCursor(2 + i * 42, 12);
        if (i < count) display2.setTextColor(SH110X_WHITE);
        else display2.setTextColor(SH110X_WHITE);
        display2.print(bandText);
      }
      display2.setTextColor(SH110X_WHITE);
      display2.drawFastHLine(0, 10, 128, SH110X_WHITE);

      // Summed response of active bands, clipped to the display height.
      for (int x = 2; x < 126; x++){
        float response = 0.0f;
        for (uint8_t i = 0; i < count && i < 3; ++i){
          float d = ((float)x - bandX(ks.bpfFrequencyValue[i])) / 0.9f;
          response += 1.0f / (1.0f + d * d);
        }
        if (response > 1.0f) response = 1.0f;
        int h = (int)(response * (float)(base - top) + 0.5f);
        if (h > 0) display2.drawFastVLine(x, base - h, h, SH110X_WHITE);
      }

      // Dotted shorter peaks show stored bands above the current layer count.
      for (uint8_t i = count; i < 3; ++i){
        float centre = bandX(ks.bpfFrequencyValue[i]);
        for (int x = 2; x < 126; x += 2){
          float d = ((float)x - centre) / 0.9f;
          float response = 1.0f / (1.0f + d * d);
          if (response < 0.08f) continue;
          display2.drawPixel(x, base - (int)(response * (base-top) * 0.55f), SH110X_WHITE);
        }
      }

      // Center ticks make the plotted labels unambiguous, including when
      // neighboring responses overlap into one summed curve.
      for (uint8_t i = 0; i < 3; ++i){
        int centre = (int)(bandX(ks.bpfFrequencyValue[i]) + 0.5f);
        if (i < count) display2.drawFastVLine(centre, top, base-top, SH110X_WHITE);
        else for (int y = top; y < base; y += 3) display2.drawPixel(centre,y,SH110X_WHITE);
      }

      display2.drawFastHLine(2, base, 124, SH110X_WHITE);
      // Decade marks at 200 Hz, 500 Hz, 1 k and 2 k on the same log mapping,
      // which now spans 85 Hz to 3.2 kHz.
      static const uint8_t TICK_V[4] = {30, 62, 86, 111};
      for (uint8_t t = 0; t < 4; t++){
        display2.drawFastVLine((int)bandX(TICK_V[t]), base + 1, 2, SH110X_WHITE);
      }
    } else {
      drawMachineIcon(display2, 64, 12, m);

      const char* nm = names[m];
      int textW = (int)strlen(nm) * 12;
      int tx = (128 - textW) / 2; if (tx < 0) tx = 0;
      display2.setTextSize(2);
      display2.setCursor(tx, 26);
      display2.print(nm);
    }

    // Density fill bar — one segment per slot in the machine's extra pool, so
    // the bar fills one notch per added trigger.
    const int barX = 8, barY = 54, barW = 112, barH = 8;
    display2.drawRect(barX, barY, barW, barH, SH110X_WHITE);
    int dens = trigDensity[ch];
    int maxD = machinePoolMax(m); if (maxD < 1) maxD = 1;
    int segs = maxD;
    int fillW = ((dens * (barW - 2)) + maxD/2) / maxD;
    if (fillW > barW - 2) fillW = barW - 2;
    if (fillW > 0){
      display2.fillRect(barX + 1, barY + 1, fillW, barH - 2, SH110X_WHITE);
      for (int i = 1; i < segs; i++){
        int sx = barX + 1 + (i * (barW - 2)) / segs;
        if (sx < barX + 1 + fillW){
          display2.drawFastVLine(sx, barY + 1, barH - 2, SH110X_BLACK);
        }
      }
      int pulsePos = barX + 1 + fillW - 1;
      if ((now / 100) % 2 == 0){
        display2.drawFastVLine(pulsePos, barY, barH, SH110X_WHITE);
      }
    }

    oledFlush(display2);
    return;
  }

  // ── Menu 3 (activeMenu==2): Euclid extension ────────────────────
  if (activeMenu == 2){
    bool enabled = euclidEnabled[ch];

    // 16 dot positions on a circle of radius 18 around centre (64, 22).
    // Precomputed to avoid sin/cos in the inner loop.
    static const int8_t offsX[16] = { 0,  7, 13, 17, 18, 17, 13,  7,  0, -7,-13,-17,-18,-17,-13, -7};
    static const int8_t offsY[16] = {-18,-17,-13, -7,  0,  7, 13, 17, 18, 17, 13,  7,  0, -7,-13,-17};
    const int cx = 64, cy = 22;

    // Pass 1: draw "slide chains" UNDER the dots. For each active sliding
    // step, draw a line from it to the next active step's dot so the user
    // can see exactly which notes glide into which.
    if (enabled){
      for (uint8_t s = 0; s < NUM_STEPS; s++){
        uint16_t eI = editIdx(ch, s);
        if (!euclidPattern[ch][eI]) continue;
        if (!stepSlide[ch][eI]) continue;
        uint8_t next = s;
        for (uint8_t i = 1; i <= NUM_STEPS; i++){
          uint8_t cand = (s + i) % NUM_STEPS;
          if (euclidPattern[ch][editIdx(ch, cand)]){ next = cand; break; }
        }
        if (next == s) continue;
        int x1 = cx + offsX[s];
        int y1 = cy + offsY[s];
        int x2 = cx + offsX[next];
        int y2 = cy + offsY[next];
        display2.drawLine(x1, y1, x2, y2, SH110X_WHITE);
      }
    }

    // Pass 2: dots + playhead on top of the chains
    for (uint8_t s = 0; s < NUM_STEPS; s++){
      int dx = cx + offsX[s];
      int dy = cy + offsY[s];
      bool active = enabled ? euclidPattern[ch][editIdx(ch, s)] : false;

      if (active){
        display2.fillCircle(dx, dy, 2, SH110X_WHITE);
      } else {
        display2.drawPixel(dx, dy, SH110X_WHITE);
      }

      // Playhead: ring around the current step
      if (enabled && isRunning && s == currentStep){
        display2.drawCircle(dx, dy, 4, SH110X_WHITE);
      }
    }

    // Centre dot tinted by enabled state — quick visual on/off cue
    if (enabled){
      display2.fillCircle(cx, cy, 1, SH110X_WHITE);
    }

    // When Euclid is off the dotted ring already reads as "off", so skip the
    // redundant OFF label and the empty pulses bar. Only show the status line
    // and the fill bar while it's enabled.
    if (enabled){
      // "P 6/16  O 2" status line
      display2.setTextColor(SH110X_WHITE);
      char buf[16];
      snprintf(buf, sizeof(buf), "P %u/16  O %u",
               (unsigned)pulses[ch], (unsigned)euclidOffset[ch]);
      int tw = (int)strlen(buf) * 6;
      display2.setTextSize(1);
      display2.setCursor((128 - tw) / 2, 46);
      display2.print(buf);

      // Pulses fill bar at the bottom (Digitone-style 16 segments)
      const int barX = 4, barY = 56, barW = 120, barH = 7;
      display2.drawRect(barX, barY, barW, barH, SH110X_WHITE);
      int p = pulses[ch];
      if (p > NUM_STEPS) p = NUM_STEPS;
      int fillW = (p * (barW - 2)) / NUM_STEPS;
      if (fillW > 0){
        display2.fillRect(barX + 1, barY + 1, fillW, barH - 2, SH110X_WHITE);
        for (int i = 1; i < NUM_STEPS; i++){
          int sx = barX + 1 + (i * (barW - 2)) / NUM_STEPS;
          if (sx < barX + 1 + fillW){
            display2.drawFastVLine(sx, barY + 1, barH - 2, SH110X_BLACK);
          }
        }
        // Pulsing leading edge to give a "filling" feel when sweeping Pot 1
        int pulsePos = barX + 1 + fillW - 1;
        if ((now / 100) % 2 == 0){
          display2.drawFastVLine(pulsePos, barY, barH, SH110X_WHITE);
        }
      }
    }

    oledFlush(display2);
    return;
  }

  // ── Menu 1: Notes — piano-roll of the channel's notes on the edit page ──
  if (activeMenu == 1){
    drawNotesKeyboard();
    return;
  }

  // ── Menu 2 (activeMenu==3): Step Visualizer — full 7-channel overview ──
  if (activeMenu == 3){
    // Layout
    //   y0..9   : header (step number + a few markers)
    //   y12..60 : 7 rows of 6px cell + 1px gap = 7*7 = 49 px
    //   y62..63 : reserved for future indicators
    display2.setTextColor(SH110X_WHITE);
    display2.setTextSize(1);

    // ── Header ───────────────────────────────────────────────────
    if (isRunning){
      char buf[12];
      snprintf(buf, sizeof(buf), "STEP %02u/%02u",
               (unsigned)(currentStep + 1), (unsigned)NUM_STEPS);
      display2.setCursor(2, 1);
      display2.print(buf);
    } else {
      display2.setCursor(2, 1);
      display2.print("STOPPED");
    }
    // Right side: fill indicator
    if (fillModeActive && ((now / 250) % 2 == 0)){
      display2.fillRect(108, 0, 18, 9, SH110X_WHITE);
      display2.setTextColor(SH110X_BLACK);
      display2.setCursor(110, 1);
      display2.print("FILL");
      display2.setTextColor(SH110X_WHITE);
    }
    display2.drawFastHLine(2, 10, 124, SH110X_WHITE);

    // ── Multi-channel grid ───────────────────────────────────────
    const int gridX = 10;   // step cells start here (channel digit lives in x=0..7)
    const int gridY = 13;
    const int cellW = 6, cellH = 6, gapX = 1, gapY = 1;

    // Playhead column emphasis — bright vertical guide across all rows
    if (isRunning){
      int phX = gridX + currentStep * (cellW + gapX);
      // 2 px wide soft guide around the cell column for high contrast
      display2.drawFastVLine(phX - 1, gridY, 7 * (cellH + gapY) - gapY, SH110X_WHITE);
      display2.drawFastVLine(phX + cellW, gridY, 7 * (cellH + gapY) - gapY, SH110X_WHITE);
    }

    for (uint8_t c = 0; c < NUM_CHANNELS; c++){
      int y = gridY + c * (cellH + gapY);
      bool isSelected = (c == selectedChannel);

      // Channel digit / mute marker on the left
      if (isSelected){
        display2.fillRect(0, y, 8, cellH, SH110X_WHITE);
        display2.setTextColor(SH110X_BLACK);
      } else {
        display2.setTextColor(SH110X_WHITE);
      }
      display2.setCursor(2, y);
      display2.print(c + 1);
      if (muted[c]){
        display2.drawLine(0, y + cellH/2, 7, y + cellH/2,
                          isSelected ? SH110X_BLACK : SH110X_WHITE);
      }
      display2.setTextColor(SH110X_WHITE);

      // Step cells for this channel
      for (uint8_t s = 0; s < NUM_STEPS; s++){
        int x = gridX + s * (cellW + gapX);
        bool active = isStepActive(c, editIdx(c, s));
        bool isPhCol = isRunning && (s == currentStep);

        if (isPhCol && active){
          // Playhead + active = full bright (the cell stands out clearly inside
          // the bracketed playhead guide drawn above)
          display2.fillRect(x, y, cellW, cellH, SH110X_WHITE);
        } else if (isPhCol){
          // Playhead but inactive: light an outline so the column still reads
          display2.drawRect(x, y, cellW, cellH, SH110X_WHITE);
        } else if (active){
          display2.fillRect(x, y, cellW, cellH, SH110X_WHITE);
          // Fill-only marker = small dark dot
          if (fillState[c][editIdx(c, s)] == 1){
            display2.drawPixel(x + cellW/2, y + cellH/2, SH110X_BLACK);
          }
        } else {
          // Inactive: 4 corner dots for grid readability
          display2.drawPixel(x, y, SH110X_WHITE);
          display2.drawPixel(x + cellW - 1, y, SH110X_WHITE);
          display2.drawPixel(x, y + cellH - 1, SH110X_WHITE);
          display2.drawPixel(x + cellW - 1, y + cellH - 1, SH110X_WHITE);
        }

        // Ratchet pip in the top-left corner of any cell that has ratchets
        uint8_t rIdx = stepRatchet[c][editIdx(c, s)];
        if (rIdx == 0 && trigMachine[c] != TM_OFF) rIdx = machineRatchet[c][s];
        if (rIdx > 0){
          display2.drawPixel(x + 1, y + 1,
                             (active || isPhCol) ? SH110X_BLACK : SH110X_WHITE);
        }
      }
    }
    oledFlush(display2);
    return;
  }

  // ── Other menus: placeholder until we redesign each ─────────────
  display2.setTextSize(1);
  display2.setCursor(2, 2);
  display2.print("MENU ");
  display2.print((int)activeMenu);
  oledFlush(display2);
}

bool SimpleSequencer::kickFxPage() const {
  // Kick Menu 3 is the Euclid page again. FX remain on the kick performance
  // controller's Menu 2 layout; Menu 3 no longer hijacks its controls.
  return false;
}

bool SimpleSequencer::kickCCPage() const {
  return activeMenu == 6 && isKickChannel(selectedChannel) && !kickMixMode && !gestaltPumpPage();
}

bool SimpleSequencer::acidCompPage() const {
  return activeMenu==6 && synthMachine(selectedChannel) && acidCompMode;
}

// Function + MENU2 on the same KICK machine: the Daisy's output/mix stage.
bool SimpleSequencer::kickMixPage() const {
  return activeMenu == 6 && isKickChannel(selectedChannel) && kickMixMode && !gestaltPumpPage();
}

// Called from triggerChannel(), i.e. from the 1 ms engine ISR as well as the
// foreground. Never waits for the UART: the latest value stays in its slot for
// flushFillCC() to retry, so a refused CC is late rather than blocking.
// Resolve the BPF layer count for one kick step and queue it if changed.
// Fill steps use their baked random value; every other step reasserts the
// dialled-in count, because CC47 is global on the Daisy and would otherwise
// keep whatever the last fill left behind.
void SimpleSequencer::updateKickFillCC(uint8_t ch, uint8_t step){
  if (step >= NUM_STEPS || gestaltRow(ch)) return; // EXT RADS row: no step CCs
  uint8_t bpf = machineKickBpf[ch][step];
  uint8_t wantCount =
    (bpf < 4) ? KICK_COUNT_VALUES[bpf]
              : KICK_COUNT_VALUES[kickPerformance.state().bpfLayerCount & 3];
  if (wantCount == fillCCLastSent[0]) return;
  fillCCLastSent[0] = wantCount;
  queueFillCC(0, wantCount);
}

bool SimpleSequencer::isKickChannel(uint8_t ch) const {
  return ch < NUM_CHANNELS && trigMachine[ch] == TM_KICK;
}

bool SimpleSequencer::kickSeedRow(uint8_t ch) const {
  // Row 7 in EXT RADS plays nothing, so it never stands in as the kick row
  // (pad-10 roll hits, kick lane timing).
  return isKickChannel(ch) && outputMidiChannel(ch) == softsynth::KICK_CHANNEL && !gestaltRow(ch);
}

// CC78 SWEEP TIME, CC79 TMOD and CC64 WAVE for the hit about to fire. SWEEP TIME follows
// its notes lane (pot 3 recorded under Function), so it can move per step.
// ISR-safe for the same reason updateKickFillCC is.
void SimpleSequencer::updateKickShapeCC(uint8_t ch,uint8_t stepOverride){
  int sweepBase = (ch == kickRow && kickSweepSel < 128) ? (int)kickSweepSel : (int)kickSweepTime[ch];
  uint8_t knob = (uint8_t)constrain(sweepBase + notesLaneOffset(ch, NL_GATE,stepOverride), 0, 127);
  uint8_t sweep = kickdaisy::sweepTimeCC(knob);
  if (sweep != fillCCLastSent[1]){ fillCCLastSent[1] = sweep; queueFillCC(1, sweep); }
  uint8_t curve = kickTailMod[ch] & 0x7F;
  if (curve != fillCCLastSent[2]){ fillCCLastSent[2] = curve; queueFillCC(2, curve); }
  uint8_t bpfMix = kickBpfMix[ch] & 0x7F;
  if (bpfMix != fillCCLastSent[3]){ fillCCLastSent[3] = bpfMix; queueFillCC(3, bpfMix); }
}

void SimpleSequencer::queueFillCC(uint8_t slot, uint8_t value){
  if (slot >= FILL_CC_COUNT) return;
  fillCCValue[slot] = value;
  fillCCPending[slot] = true;
  // PRIMASK is saved and restored rather than blindly re-enabled, because an
  // ISR caller must not leave interrupts enabled behind it.
  uint32_t primask;
  __asm__ volatile ("mrs %0, primask" : "=r" (primask) :: "memory");
  __disable_irq();
  if (midiSendMessage(0xBE,FILL_CC[slot],value,true)){
    fillCCPending[slot] = false;
  }
  __asm__ volatile ("msr primask, %0" :: "r" (primask) : "memory");
}

void SimpleSequencer::flushFillCC(){
  for (uint8_t i = 0; i < FILL_CC_COUNT; ++i){
    if (!fillCCPending[i]) continue;
    if (!sendPerformanceCC(this, FILL_CC[i], fillCCValue[i])) return;
    fillCCPending[i] = false;
  }
}

bool SimpleSequencer::sendPerformanceCC(void* context,uint8_t cc,uint8_t value){
  auto* self=static_cast<SimpleSequencer*>(context);
  // KICK TIME (64 = 0 ms) is a Teensy scheduler setting, never sent on.
  if(cc==74){self->microTimeUi[TG_KICK]=value>127?127:value;return true;}
  if(cc==42)self->kickPerformance.syncParameterValue(KickPerformance::TAIL,value);
  if(cc==36)self->kickPerformance.syncParameterValue(KickPerformance::REVERB,value);
  if(cc==108){
    bool found=false;
    for(uint8_t ch=0;ch<NUM_CHANNELS;++ch)
      if(self->audioMachine[ch]==AM_ACID){self->sendAcidCC(ch,cc,value);found=true;}
    return found;
  }
  return self->midiSendMessage(0xBE,cc,value,true);
}

#ifndef SIMPLESEQUENCER_H
#define SIMPLESEQUENCER_H

#include <Adafruit_NeoPixel.h>
#include <Arduino.h>
#include "SeqConfig.h"
#include "Max11300.h"
#include "KickPerformance.h"
#include "HeldFxButtons.h"
#include "KickMixer.h"
#include "SoftSynthProtocol.h"
#include "MotifPages.h"
#include "MicroTiming.h"
#include "ExtInProtocol.h"
#include <EEPROM.h>
// OLED
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>

class SimpleSequencer {
  public:
    // step division relative to quarter note (musical denominations)
    enum Division { DIV_WHOLE = 0, DIV_HALF, DIV_QUARTER, DIV_EIGHTH, DIV_SIXTEENTH };
    enum TrigMachine : uint8_t {
      TM_OFF = 0, TM_KICK, TM_HIHAT, TM_SNARE, TM_ANTIKICK, TM_PERC, TM_EUCLID, TM_COUNT
    };
    SimpleSequencer();
    void begin();
    void loop();
    void runSwitchTest(uint32_t ms);
    void runEncoderSwitchTest(uint32_t ms);
    void printEncoderRaw();
    void runMidiPinMonitor(uint32_t ms);
    // MIDI input handlers (moved into `runEngine()` to avoid concurrent Serial reads)
    // MIDI output
    void midiSendByte(uint8_t b);
    bool midiSendMessage(uint8_t status,uint8_t a,uint8_t b,bool control=false);
    void retryMidiNoteOffs();
    uint32_t pendingMidiOff[16][4]={};
    volatile uint32_t midiRealtimeOverflows=0,midiNoteOverflows=0;
    volatile uint32_t midiEngineMaxCycles=0,midiEngineOverruns=0;
    void midiSendNoteOn(uint8_t channel, uint8_t note, uint8_t vel);
    void midiSendNoteOff(uint8_t channel, uint8_t note, uint8_t vel);
    // ISR access
    static SimpleSequencer* instancePtr;
    void handleButtonIRQ(uint8_t idx);
    // Engine runs on a 250 us hardware timer for bounded MIDI RX/step latency.
    void runEngine();
    // stampMicros/external feed the microtiming clock model.
    void internalClockTick(uint32_t stampMicros=0,bool external=false);

  private:
    KickPerformance kickPerformance;
    HeldFxButtons heldFxButtons;
    bool heldFxTransportWasRunning=false;
    uint8_t heldFxDisplaySelection=0;
    KickMixer kickMixer;
    bool kickMixMode = false; // Function + MENU2 selects the mix stage instead.
    bool acidCompMode = false; // Function + MENU2 selects the Acid compressor.
    bool kickCCPage() const;
    bool acidCompPage() const;
    bool kickFxPage() const;
    volatile uint32_t fxBarCounter=0;
    bool kickMixPage() const;
    static bool sendPerformanceCC(void* context, uint8_t cc, uint8_t value);
    // Kick fill steps emit CC47 from triggerChannel(), which runs in the 1 ms
    // engine ISR. A latest-value slot drained in the foreground like
    // KickPerformance's pending array, so a full UART is never spun on.
    // Slot 0 is CC47 (one BPF send amount); 1..3 are the per-hit kick shape CCs,
    // CC78 SWEEP TIME, CC79 TMOD and CC64 WAVE, sent just before each
    // note-on.
    static const uint8_t FILL_CC_COUNT = 5;
    volatile bool fillCCPending[FILL_CC_COUNT] = {};
    volatile uint8_t fillCCValue[FILL_CC_COUNT] = {};
    // Last value actually pushed, so unchanged steps send nothing. 255 is not
    // a legal CC value, so the first kick always transmits.
    uint8_t fillCCLastSent[FILL_CC_COUNT] = {255, 255, 255, 255, 255};
    void queueFillCC(uint8_t slot, uint8_t value);
    void updateKickFillCC(uint8_t ch, uint8_t step);
    void updateKickShapeCC(uint8_t ch, uint8_t stepOverride=255);
    void flushFillCC();
    bool steps[NUM_CHANNELS][TOTAL_STEPS];
    bool pendingToggle[NUM_STEPS]; // tracks pending toggle state for each step (p-lock override)
    bool euclidPattern[NUM_CHANNELS][TOTAL_STEPS];
    uint8_t pulses[NUM_CHANNELS];
    uint8_t euclidOffset[NUM_CHANNELS];
    uint8_t retrig[NUM_CHANNELS];
    // --- Per-step parameter arrays (now per-page across all NUM_STEPS*MAX_PAGES slots) ---
    uint8_t pitch[NUM_CHANNELS][TOTAL_STEPS];
    uint8_t noteLen[NUM_CHANNELS][TOTAL_STEPS];
    uint8_t stepRatchet[NUM_CHANNELS][TOTAL_STEPS];
    uint8_t stepVelocity[NUM_CHANNELS][TOTAL_STEPS];
    bool stepSlide[NUM_CHANNELS][TOTAL_STEPS];
    // --- Pages mode (Digitakt-style 1..MAX_PAGES pages per track) ---
    uint8_t numPages[NUM_CHANNELS]; // 1..MAX_PAGES per channel
    uint8_t editPage[NUM_CHANNELS]; // 0..(numPages-1) which page the user is editing
    // Shared bar counter, advanced on every 16-step wrap. Wraps at
    // motifpages::PAGE_CYCLE_BARS (12 = lcm of 1..4), so globalPage %
    // numPages[ch] plays each channel's own pages in order.
    uint8_t globalPage;
    uint8_t numSteps[NUM_CHANNELS]; // 1..NUM_STEPS — per-channel pattern length (no UI; loaded from saves)
    // --- Rate multiplier (no UI since the Pages menu went; stays at 1x) ---
    // Rate index: 0=0.25x 1=0.5x 2=1x 3=2x 4=4x. Default 2.
    static const uint8_t RATE_COUNT = 5;
    static const float RATE_VALUES[RATE_COUNT];
    uint8_t rateIdx = 2;            // target rate slot
    float rateCurrent = 1.0f;       // smoothed actual rate currently applied
    float rateTarget  = 1.0f;       // where rateCurrent is heading
    float rateRampFrom = 1.0f;      // value at ramp start
    uint32_t rateRampStartMs = 0;   // when ramp began
    uint32_t rateRampDurMs   = 500; // ramp duration
    bool rateRamping = false;       // ramp in progress?
    // --- Page button: tap steps the edit page, Function + Page cycles the
    // selected channel's page count 1..4 (on release, unless Fill joined in,
    // which makes it the clear-track combo instead).
    uint32_t lastPageBtnMs = 0;     // for diagnostic/feedback
    bool pageCyclePending = false;
    uint32_t pageAnimEndMs = 0;     // page splash: channel + page map
    uint8_t pageAnimCh = 0;
    bool pageAnimCount = false;     // true after a page-count change
    void cyclePageCount(uint8_t ch);
    void showPageOverlay(uint8_t ch, bool countChanged);
    inline uint16_t editIdx(uint8_t ch, uint8_t s) const {
      return (uint16_t)editPage[ch] * (uint16_t)NUM_STEPS + s;
    }
    inline uint16_t playIdx(uint8_t ch, uint8_t s) const {
      uint8_t pg = numPages[ch] > 0 ? (globalPage % numPages[ch]) : 0;
      return (uint16_t)pg * (uint16_t)NUM_STEPS + s;
    }
    // Local channel step taking numSteps into account.
    inline uint8_t localStep(uint8_t ch) const {
      uint8_t n = numSteps[ch];
      if (n == 0) n = 1;
      return (uint8_t)(currentStep % n);
    }
    int8_t heldStep = -1; // Tracks which button is currently held down (-1 means none)
    bool euclidEnabled[NUM_CHANNELS];
    
    // --- MUTE & MODIFIER STATE ---
    bool muted[NUM_CHANNELS]; 
    bool startStopModifierFlag = false; 
    uint8_t noteLenIdx[NUM_CHANNELS]; // per-channel default length index when no step is held
    // --- CHANNEL DEFAULT PITCHES ---
    uint8_t channelPitch[NUM_CHANNELS]; // per-channel base pitch (used when per-step pitch == 255)
    uint8_t lastNotePlaying[NUM_CHANNELS]; // last note sent per channel (for proper NoteOff)
    uint8_t channelVelocity[NUM_CHANNELS]; // default velocity per channel (0-127)
    uint8_t midiChannel[NUM_CHANNELS];     // per-channel MIDI Out channel (0..15 = MIDI ch 1..16)
    // --- GENERATIVE PARAMETERS (Menu 1: Notes Page) ---
    uint8_t randomSlideProb[NUM_CHANNELS]; // Probability 0-100 a generated step has Slide
    uint8_t octaveSpread[NUM_CHANNELS];    // 0..60 = max semitones above root for random per-step picks
    uint8_t lastScaleMode[NUM_CHANNELS];   // remembered scale to restore on Pot 1 toggle
    // Pot 6 press toggles per-channel random velocity: each triggered note that
    // uses the channel default velocity is jittered by +/- RANDOM_VEL_RANGE.
    bool randomVelEnabled[NUM_CHANNELS];
    static const uint8_t RANDOM_VEL_RANGE = 27;
    // Pot 5 (encoder 5) press toggles per-channel random gate length: each note
    // that uses the channel default gate gets a random length across the full
    // 1/32..1 range.
    bool randomGateEnabled[NUM_CHANNELS];
    // Function + encoder 3 sets a -100..+100 melodic contour bias per channel:
    // positive favours ascending motion when a pattern is generated, negative
    // descending, 0 = unbiased. Shown as an arrow on the Menu 1 screen 2.
    int8_t contourBias[NUM_CHANNELS];
    void rerollSlides(uint8_t ch);
    void transposeChannelNotes(uint8_t ch, int semitones);
    // Mutate several random active steps across every enabled page (uniform,
    // never a disabled page): toggle slide,
    // toggle accent, change note length, or change note value. Used as an
    // "evolve" alternative to a full regenerate.
    void mutatePattern(uint8_t ch);
    void applyOneMutation(uint8_t ch, uint16_t idx, uint8_t pickStep);
    // Mutate held past MUTATE_REPEAT_DELAY_MS keeps evolving the pattern.
    // Holding Function when the press starts makes the whole burst an
    // audition: the pre-press state is restored when mutate is released.
    void serviceMutateHold(uint32_t now);
    // Copy one full 16-step page worth of per-step state (steps, pitches,
    // velocities, slides, ratchets, gates, fill marks, machine overlays)
    // from srcPg to dstPg on channel ch. Used to seed newly-allocated pages
    // with the contents of page 0 so growing pattern length doesn't reveal
    // empty pages.
    void duplicatePageContent(uint8_t ch, uint8_t srcPg, uint8_t dstPg);
    // Grow numPages[ch] to at least 'target', duplicating page 0 into each
    // newly-allocated slot. No-op if target <= current numPages.
    void growPagesAndDuplicate(uint8_t ch, uint8_t target);
    uint8_t rollKickBpf(uint8_t ch, bool isBase);
    void rerollKickBpf(uint8_t ch);

    // --- TRIGGER MACHINES (Menu 4) ---
    uint8_t trigMachine[NUM_CHANNELS];           // active machine type per channel
    uint8_t trigDensity[NUM_CHANNELS];           // 0..100 density / threshold
    uint8_t trigShift[NUM_CHANNELS];             // 0..15 step shift
    uint8_t machineOverlay[NUM_CHANNELS][TOTAL_STEPS]; // 0=auto, 1=force-on, 2=force-off (per-page)
    bool machinePattern[NUM_CHANNELS][NUM_STEPS];      // cached pattern for the current play page
    uint8_t machineRatchet[NUM_CHANNELS][NUM_STEPS];   // cached ratchet for the current play page
    // Per-KICK-fill-step sound, rolled once with the extras and then held so a
    // repeated fill step keeps its own character instead of shimmering.
    // 255 = not a kick fill step, so no CC is sent when it fires.
    uint8_t machineKickBpf[NUM_CHANNELS][NUM_STEPS];   // 0..3 single BPF send level
    // Random BPF per kick channel. 0 off, 1 fills +/-1 send level, 2 fills across
    // the full range, 3 every triggered step across the full range. A live
    // performance toggle, so deliberately not persisted.
    uint8_t kickBpfRandom[NUM_CHANNELS] = {};
    static const uint8_t KICK_BPF_RANDOM_LEVELS = 4;
    uint32_t bpfRandomFocusEndMs = 0;
    // Kick-specific live-performance params (per channel)
    uint8_t kickNoteSpread[NUM_CHANNELS];     // 0..5 semitones added to non-base kicks
    // On Menu 1 a KICK channel's pots 2, 3 and 5 drive the Daisy's BPF MIX,
    // sweep curve and sweep time instead of scale, spread and gate, and its
    // velocity is TUNE, a bipolar tail excursion with neutral 64.
    uint8_t kickBpfMix[NUM_CHANNELS];         // CC75: 0 off, 64 = 4x (default), 127 = 8x
    bool kickMenu1ReverbSelected[NUM_CHANNELS]; // Menu 1 knob 4 selects Pump or Reverb
    uint8_t kickSweepTime[NUM_CHANNELS];      // CC78 via sweepTimeCC: 64 = 1.00x, 0.65x..1.55x
    uint8_t kickTailMod[NUM_CHANNELS];          // CC79: 0 off; 1..127 resettable .125..16 Hz LFO
    // Cache actual MIDI-15 kick hits on steps 1/5/9/13, then play one octave
    // above the settled tail key on steps 3/7/11/15. Fill suppresses playback.
    uint8_t kickOffbassNote[4]={};
    float kickOffbassDepth[4]={};
    uint8_t kickOffbassTmod[4]={};
    bool kickOffbassValid[4]={};
    uint8_t kickOffbassPlaying=255;
    uint32_t kickOffbassOffTick=0;
    bool kickOffbassJustTriggered=false;
    volatile bool kickHeldButtonDown[5]={}; // mute, random HPF, +1 pitch, volume drop, 40 ms decay
    volatile bool kickDubButtonHeld=false;
    volatile uint8_t kickDubGestureMask=0; // step 12 and 13 can share the dub gesture
    bool kickDubActive=false;
    volatile bool acidTriggerBlockHeld=false;
    volatile bool acidDubButtonHeld=false;
    bool kickHeldMuteActive=false,kickHeldLevelActive=false,kickHeldRandomHpfActive=false,kickHeldDecayActive=false;
    bool kickHeldPitchActive=false,kickHeldSweepActive=false;
    uint8_t kickHeldRandomHpfValue=0,kickHeldSweepHpfValue=0,kickHeldLastHpfValue=255;
    uint32_t kickHeldRng=0x6d2b79f5u;
    struct KickPreset { uint8_t note=33, decay=64, shape=64, sweep=64; };
    KickPreset kickCurrentPreset{}, kickPreviousPreset{}, kickCuePreset{};
    bool kickPresetInitialized=false, kickPresetCommitted=false;
    bool kickCueSwapHeld=false, kickPreviousLayerHeld=false, kickCueLayerHeld=false;
    uint16_t kickProgressionOwnedMask=0;
    uint8_t kickPresetPending=0; // 0 none, 1 restore previous, 2 commit cue
    uint32_t kickPresetRng=0x91e10da5u;
    uint8_t kickOverlaySentMode=255, kickOverlaySentNote=255;
    uint8_t kickOverlaySentDecay=255, kickOverlaySentShape=255, kickOverlaySentSweep=255;
    void clearKickOffbassSlot(uint8_t step);
    void triggerKickOffbass(uint8_t step);
    void randomizeKickCue();
    void applyKickProgression(uint8_t& note);
    void sendKickOverlay(uint8_t mode,const KickPreset& preset);
    bool isKickChannel(uint8_t ch) const;
    // A row that plays the Kick Seed: KICK machine routed to MIDI 15. Any row
    // can be the kick again (as before the "row 4 is the kick" change); the
    // per-hit packet and kick presets follow whichever row last triggered.
    bool kickSeedRow(uint8_t ch) const;
    volatile uint8_t kickRow=3;
    // Screen 2 feedback for the kick performance pads while KICK is selected.
    uint8_t kickPadShown=0;        // 1..16; 0 = nothing pressed yet
    uint16_t kickPadsDown=0;       // pads physically held
    uint32_t kickPadShownMs=0;     // last press/release (overlay lingers after)
    uint32_t kickPadFrameMs=0;
    bool kickPadOverlayWasOn=false;
    // Momentary kick pads on the KICK row: 6 REVERSE, 8 DRIVE; step 13
    // BPF LFO from any normal row. Sent from loop() on change.
    bool kickPadReverseHeld=false, kickPadReverseSent=false;
    bool kickPadDriveHeld=false;
    uint8_t kickPadDriveSent=255, kickPadDriveCC=48, kickPadDriveUserSeen=255;
    bool kickBpfLfoHeld=false, kickBpfLfoSent=false;
    void serviceKickPadOverrides();
    uint16_t kickPadClaimMask=0;   // steps claimed as kick pads on press (1-4, 11-13)
    void noteKickPad(uint8_t i,bool down);
    bool kickPadOverlayActive(uint32_t now) const;
    void drawKickPadOverlay(uint32_t now);
    uint8_t kickRatchetProb[NUM_CHANNELS];    // 0..100 % chance an extra step is a ratchet
    uint8_t kickExtrasAreFills[NUM_CHANNELS]; // 0=always play, 1=non-base kicks fire only when Fill held
    bool skitterEnabled[NUM_CHANNELS]={};
    uint8_t skitterTiming[NUM_CHANNELS]={};
    bool acidModded[NUM_CHANNELS]={};
    uint8_t acidParam[NUM_CHANNELS][6]; // cutoff, resonance, env mod, decay, accent, waveform
    uint8_t hooverParam[NUM_CHANNELS][6];
    uint8_t screechParam[NUM_CHANNELS][6]={},screechLevel[NUM_CHANNELS]={},screechStyle[NUM_CHANNELS]={};
    uint8_t synthFx[NUM_CHANNELS][6]={}; // BPF, tube, HPF, delay, reverb, erosion
    uint8_t synthDistModel[NUM_CHANNELS]={}; // 0=off, 1=RAT (Acid Seed)
    uint8_t acidCompAmount[NUM_CHANNELS]={};
    bool acidCompEnabled[NUM_CHANNELS]={};
    uint8_t acidOutputLevel[NUM_CHANNELS];
    uint8_t acidBpfPeriod[NUM_CHANNELS]={}; // 0=off, 1=1 bar, 2=2 bars, 3=4 bars, 4=8 bars
    uint8_t hooverPeriod[NUM_CHANNELS]={},hooverMix[NUM_CHANNELS]={},hooverLevel[NUM_CHANNELS]={};
    uint8_t acidLevel[NUM_CHANNELS]={};
    enum AudioMachine : uint8_t { AM_NONE=0, AM_ACID, AM_HOOVER, AM_SCREECH, AM_COUNT };
    uint8_t audioMachine[NUM_CHANNELS]={};
    uint8_t synthMidiChannel[NUM_CHANNELS]; // synth routing; Teensy row 5 is fixed to MIDI 12
    bool audioCyclePending[NUM_CHANNELS]={};
    bool synthMachine(uint8_t ch) const { return ch<NUM_CHANNELS && audioMachine[ch]!=AM_NONE; }
    uint8_t outputMidiChannel(uint8_t ch) const {
      if(ch>=NUM_CHANNELS)return 0;
      // A Kick trigger pattern always stays on the Kick Seed channel. Selecting
      // an Acid voice on the same row must not steal its pattern's MIDI route.
      if(trigMachine[ch]==TM_KICK)return softsynth::KICK_CHANNEL;
      // Otherwise, an enabled Open303 voice uses its assigned synth channel.
      return synthMachine(ch)?(synthMidiChannel[ch]&15):(midiChannel[ch]&15);
    }
    bool synthMidiChannelInUse(uint8_t midiCh,uint8_t except) const;
    bool assignSynthMidiChannel(uint8_t ch);
    void cycleAudioMachine(uint8_t ch);
    // EXT IN (ExtInProtocol.h): channel 7 can become the page of the Kick
    // Seed's audio input, which the kick ducks through a sidechain compressor.
    // Its steps then send no MIDI at all, and MENU 1 (and MENU 2) show the
    // compressor's knobs. K1 press on MENU 4 enters it, the first stop of
    // channel 7's audio cycle (NONE -> EXT IN -> ACID -> HOOVER -> SCREECH).
    static const uint8_t EXTIN_ROW = 6;
    static const uint16_t EXTIN_ALL = 0x1FF;   // every CC, ENABLE first
    static const uint16_t EXTIN_OFF = 0x1A1;   // ENABLE, LEVEL, ROUTE and HPF
    static const uint16_t EXTIN_ROUTE = 0x80;  // ROUTE alone
    static const uint16_t EXTIN_HPF = 0x100;   // HPF alone
    volatile bool extInMode = false;
    bool extInOn = true;                     // K1 press: the compressor itself
    bool extInBypass = false;                // K6 press: the inputs straight to the mix
    bool extInHpf = false;                   // K5 press: 90 Hz high-pass on the input
    // CC12..17: DEPTH, RATIO, ATTACK, RELEASE, LEVEL, SC HPF.
    uint8_t extInValue[6] = {extin::DEFAULT_DEPTH, extin::DEFAULT_RATIO, extin::DEFAULT_ATTACK,
                             extin::DEFAULT_RELEASE, extin::DEFAULT_LEVEL, extin::DEFAULT_SC_HPF};
    uint16_t extInPending = 0; // bit i: CC ENABLE+i still owed to the Seed
    bool extInRow(uint8_t ch) const { return ch == EXTIN_ROW && extInMode; }
    bool extInPage() const { return (activeMenu == 1 || activeMenu == 6) && extInRow(selectedChannel); }
    uint8_t extInWireValue(uint8_t i) const;
    void queueExtInCC(uint16_t mask);
    void flushExtInCC();
    void adjustExtIn(uint8_t pot, int ticks);
    void extInText(uint8_t row, char* name, char* value, char* note) const;
    void drawExtInView(Adafruit_SH1106G& d, bool focus);
    void syncKickHeldControls(uint8_t ch);
    void syncAudioMachine(uint8_t ch);
    volatile uint8_t synthCCValue[NUM_CHANNELS][128]={};
    volatile bool synthCCPending[NUM_CHANNELS][128]={};
    void sendAcidCC(uint8_t ch,uint8_t cc,uint8_t value);
    // Accumulating ordered list of extra (non-skeleton) source positions per
    // channel. Density adds one new weighted-random spot at a time and the
    // previously-placed ones stay put; dropping density to 0 clears the list so
    // it re-seeds fresh on the way back up. Used by every machine, not just kick.
    uint8_t machineExtraSeq[NUM_CHANNELS][NUM_STEPS];
    uint8_t machineExtraCount[NUM_CHANNELS];
    void regenerateMachinePattern(uint8_t ch);
    bool isStepActive(uint8_t ch, uint16_t absStep);
    void drawTrigMachineView();
    void drawAcidView();
    void drawAcidCompView();
    void drawSynthFxView();

    // runtime
    uint32_t bpm;
    uint32_t lastStepMillis;
    uint16_t currentStep;
    uint8_t selectedChannel;
    // high-resolution MIDI clock reference moved to file-scope static variable
    Division stepDivision = DIV_SIXTEENTH; // default to 1/16 (16 steps per 4/4 bar)
    // --- TICK-BASED NOTE LENGTH ENGINE ---
    uint32_t noteOffTick[NUM_CHANNELS];
    uint32_t absoluteTickCounter = 0;
    // --- MICROTIMING (KICK TIME / ACID TIME, include/MicroTiming.h) ---
    // A group with a non-zero offset (or the kick while the pad-10 roll is
    // held) is played by its lane: the lane replays the master ticks shifted
    // in time and owns that group's note-offs, ratchets and step triggers.
    // With no lane active the engine runs exactly the unshifted path.
    enum TimingGroup : uint8_t { TG_KICK=0, TG_ACID=1, TG_COUNT=2, TG_NONE=255 };
    struct PlayPos { uint16_t step=0; uint8_t page=0; };
    microtiming::Clock microClock;
    microtiming::Lane microLane[TG_COUNT];
    PlayPos microPosCur{}, microPosPrev{}, microLanePos[TG_COUNT]{};
    volatile uint8_t microTimeUi[TG_COUNT]={microtiming::UI_CENTRE,microtiming::UI_CENTRE};
    int8_t microServicingGroup=-1;  // lane being replayed (tick base for triggers)
    uint32_t microServicingTick=0;
    bool triggerFired=false;        // set when triggerChannel() sends its note
    bool kickRollTrigger=false;     // the trigger in flight is a pad-10 roll hit
    volatile bool kickRollHeld=false;
    microtiming::Roll kickRoll;
    uint8_t timingGroup(uint8_t ch) const;
    bool laneOwns(uint8_t ch) const {
      if(!microLane[TG_KICK].active && !microLane[TG_ACID].active)return false;
      const uint8_t g=timingGroup(ch);
      return g<TG_COUNT && microLane[g].active;
    }
    bool laneWanted(uint8_t g) const;
    PlayPos nextPlayPos(PlayPos p) const;
    void microStart(uint32_t nowMicros,bool external,bool resume);
    void microStop();
    void serviceMicroLanes(uint32_t nowMicros);
    void microLaneTick(uint8_t g,uint32_t tick);
    bool microLaneStep(uint8_t g,const PlayPos& pos);
    void fireKickRollHit();
    // --- STEP BUTTON MODE (acid back menu, K4 push) ---
    // false = LIVE STEPS (steps edit; kick pads only on a KICK channel),
    // true  = KICK MODE (the 16 step buttons are kick pads on every channel).
    bool stepKickMode = false;
    bool kickPadScope() const { return stepKickMode || isKickChannel(selectedChannel); }
    // --- FILL / PERFORMANCE MODES ---
    bool fillModeActive = false; // live hold modifier (CHANNEL_BTN_PIN)
    // per-step Fill memory: 0 = normal, 1 = fill (plays only when Fill held), 2 = anti-fill (never plays)
    uint8_t fillState[NUM_CHANNELS][TOTAL_STEPS];
    uint8_t euclidScaleMode[NUM_CHANNELS];
    // UI focus helpers
    uint8_t focusEncoder = 0;        // 0 = none, 1-4 = encoder focused
    uint32_t lastEncoderMoveTime = 0;
    const uint32_t focusTimeout = 1500; // ms to keep focus visible

    // --- RATCHET / RETRIG ENGINE ---
    uint8_t ratchetIntervalTicks[NUM_CHANNELS];
    uint32_t ratchetNextTick[NUM_CHANNELS];
    uint32_t ratchetEndTick[NUM_CHANNELS];
    uint8_t ratchetPitch[NUM_CHANNELS];
    // UI menu state
    bool menuMode = false;
    uint8_t activeMenu = 0;
    // Transport play/stop OLED splash
    uint32_t transportAnimEndMs = 0;
    bool transportAnimIsPlay = false;
    // Fill-mark feedback splash
    uint32_t fillAnimEndMs = 0;
    uint8_t fillAnimStep = 0;
    bool fillAnimSet = false;
    // Mute toggle feedback splash
    uint32_t muteAnimEndMs = 0;
    uint8_t muteAnimCh = 0;
    bool muteAnimMuted = false;
    // Function + Pot1 BPM editing splash
    uint32_t bpmFocusEndMs = 0;
    // Clear-track feedback splash
    uint32_t clearAnimEndMs = 0;
    uint8_t clearAnimCh = 0;
    // Channel-button held: when >= 0, OLED shows that channel's params (mute, MIDI out)
    int8_t heldChannel = -1;
    bool fillBtnLastState = false; // for transition logging
    // Last-rotated pot tracking (for screen 2 focused-parameter view on Menu 1)
    int8_t lastTouchedPot = -1;
    uint32_t lastPotTouchMs = 0;
    const uint32_t potFocusTimeout = 2500; // ms before focus view fades back to default
    // display (use concrete SH1106G implementation)
    Adafruit_SH1106G display{128, 64, &Wire};
    // secondary OLED on Wire1 (Teensy 4.1: SDA1=17, SCL1=16) — global overview screen
    Adafruit_SH1106G display2{128, 64, &Wire1};
    bool displayPresent = false;
    bool display2Present = false;
    // --- ANALOG CV OUTPUTS (MAX11300 PIXI over SPI) ---
    Max11300 pixi{MAX_CS, MAX11300_SPI_HZ};
    bool pixiPresent = false;
    bool pixiInit = false;     // SPI/PIXI brought up lazily on first use
    void ensurePixi();         // init the PIXI once (kept out of boot)
    void cvSelfTest(); // serial 'v': step the CV outs through 0/2.5/5/10V
    void pixiDiag();   // serial 'x': dump PIXI regs + SPI write/readback test
    void pixiDump();   // serial 'w': read-only register dump (no reset)
    void pixiStaged(); // serial 'z': staged bring-up, finds which port kills the chip
    void pixiPinTest(); // serial 'y': drive CS/SCK/MOSI as GPIO + read MISO (multimeter)
    // Manual per-output voltage (0..10V), set from the Analog Outs menu (Menu 2).
    // In GATE/TRIG modes this is the high level; in LFO mode the amplitude.
    float cvVolts[NUM_CV_OUTS];
    void setCvOut(uint8_t idx, float volts); // clamp, store, write to the PIXI
    // Recovery: a shorted jack (e.g. probe tip) can wedge a DAC port. Pot-button
    // N in Menu 2 resets just that output; pot 6 soft-resets the whole chip.
    void resetCvOut(uint8_t idx);
    void resetPixiAll();

    // --- CV OUT MODES (Menu 2) ---
    // Each jack out runs one of four functions, fed by an assignable source
    // channel. FN + rotate pot N cycles the mode (opens the submenu while FN is
    // held); FN + click pot N cycles the source channel 1..7.
    enum CvMode : uint8_t { CV_FIX = 0, CV_GATE, CV_LFO, CV_TRIG, CV_MODE_COUNT };
    uint8_t  cvMode[NUM_CV_OUTS];
    uint8_t  cvChannel[NUM_CV_OUTS];    // source sequencer channel 0..6
    uint8_t  lfoShape[NUM_CV_OUTS];     // 0 saw, 1 sine, 2 square
    bool     lfoSyncBpm[NUM_CV_OUTS];   // true = rate quantised to BPM, false = ms
    uint8_t  lfoDivIdx[NUM_CV_OUTS];    // index into the BPM division table
    uint16_t lfoPeriodMs[NUM_CV_OUTS];  // free-run period when not synced
    uint16_t trigLenMs[NUM_CV_OUTS];    // TRIG pulse length
    uint16_t cvLastCode[NUM_CV_OUTS];   // last DAC code written (skip no-op SPI)
    bool     cvOutEnabled[NUM_CV_OUTS]; // false = quarantined (driver latches the chip)
    bool     cvSubmenu = false;         // FN-held submenu open on screen 1
    uint8_t  cvFocus = 0;               // out being edited / shown on screen 2
    volatile uint32_t chTrigMs[NUM_CHANNELS]; // last trigger time per channel (ms)
    void  cvService();                  // per-loop engine: gate/lfo/trig -> DAC
    float lfoPeriodEff(uint8_t idx);    // effective LFO period in ms
    void  drawAnalogSubmenu();          // screen 1 while FN held

    // --- HARDWARE LED GRID ---
    Adafruit_NeoPixel ledStrip;
    void updateLEDs();
    uint32_t lastDisplayMillis;
    // Full-frame OLED transfers are synchronous I2C writes. 25 FPS keeps the
    // UI responsive while leaving the foreground loop time between frames.
    const uint32_t displayRefreshMs = 40;
    void drawDisplay();
    void drawOverview(); // secondary OLED: global state dashboard
    void drawDebugGrid();
    void drawNotesView();
    // Secondary OLED piano-roll: the selected channel's notes for the current
    // edit page drawn as blocks (height = pitch, width = note length).
    void drawNotesKeyboard();
    void drawKickShapeView();
    void drawEuclidView();
    void drawAnalogView(); // Menu 2: analog CV outputs
    void drawStepVisualiser();
    void bootAnimation();

    // button debounce parameters (Arduino example)
    const unsigned long debounceMs = 10;
    // --- Matrix keyboard state (5x6) ---
    // Use global MATRIX_ROWS / MATRIX_COLS from SeqConfig.h
    uint8_t matrixScanCol = 0; // which column to scan next
    uint8_t matrixRawState[MATRIX_KEYS]; // raw last reading (0/1)
    bool matrixState[MATRIX_KEYS]; // debounced stable state (true = pressed)
    unsigned long matrixLastDebounce[MATRIX_KEYS];
    uint8_t matrixPendingEdges[MATRIX_KEYS]; // key index, high bit set = press
    uint8_t matrixPendingEdgeCount = 0;

    static const uint32_t MUTATE_REPEAT_DELAY_MS = 500;
    static const uint32_t MUTATE_REPEAT_INTERVAL_MS = 160;
    bool mutateHeld = false;
    bool mutateRevertOnRelease = false;
    uint32_t mutateNextRepeatMs = 0;

    // Everything mutate and the Notes-page knobs can touch on one channel.
    // Whole channel rather than the edit page, so changing page mid-gesture
    // cannot strand half of it.
    struct ChannelSnapshot {
      uint8_t pitch[TOTAL_STEPS];
      uint8_t noteLen[TOTAL_STEPS];
      uint8_t velocity[TOTAL_STEPS];
      bool    slide[TOTAL_STEPS];
      uint8_t channelPitch = 0, channelVelocity = 0;
      uint8_t noteLenIdx = 0, randomSlideProb = 0;
      uint8_t kickSweepTime = 64, kickTailMod = 0, kickBpfMix = 64;
      uint8_t ch = 0;
      bool    valid = false;
    };
    ChannelSnapshot mutateSnap;
    ChannelSnapshot snapBack;
    void captureChannel(ChannelSnapshot& out, uint8_t ch);
    // Page growth inside a held snapshot: seed the snapshot's new pages too,
    // so a revert cannot leave stale notes under duplicated steps.
    void growSnapshotPages(ChannelSnapshot& snap, uint8_t ch, uint8_t oldPages, uint8_t newPages);
    void restoreChannel(ChannelSnapshot& in);

    // Function-held edits are provisional: released without a commit they
    // revert. Function + step 1 commits, step 3 clears p-locks.
    bool fnHeldPrev = false;
    bool snapArmed = false;
    bool snapCommitted = false;
    KickPerformance::ControllerState snapKickPerf;
    KickPerformance::FxState snapKickFx;
    uint8_t snapKickBitcrush = 0, snapKickPitch=64;
    uint8_t snapKickRat=0;
    uint8_t snapKickErosion=0,snapKickErosionFreq=64;
    KickMixer::SavedState snapKickMix;
    uint8_t snapKind = 0; // 0 none, 1 notes channel, 2 kick CC, 3 kick mix
    void onFunctionPressed();
    void onFunctionReleased();
    void clearPageLocks(uint8_t ch);

    // Function + step 2 turns the knob gesture recorded while Function was
    // held into a looping per-step modulation of that kick parameter. The
    // engine ISR only flags the step; loop() does the sending, so the kick
    // controller's MIDI queue is never re-entered from interrupt context.
    // One lane per parameter, so repeated commits stack instead of replacing
    // each other. Committing re-arms, so several parameters can be layered
    // without releasing Function.
    struct KickMotionLane {
      bool active = false;
      uint8_t slot[NUM_STEPS];
    };
    KickMotionLane kickLanes[KickPerformance::PARAM_COUNT];
    bool laneRecording = false;
    uint8_t laneRecordParam = 0xFF;
    bool laneRecordWritten[NUM_STEPS];
    uint8_t laneRecordSlot[NUM_STEPS];

    // Notes-page lanes. Only the three channel defaults that playback reads
    // back are modulatable: pitch, gate and velocity. Scale, spread and slide
    // probability are consumed at generation time, so driving them per step
    // would change nothing until the next regenerate.
    //
    // Playback writes the channel value only. The knobs themselves apply a
    // DELTA and then offset every per-step value to match, which replayed
    // once a step would compound away the pattern; steps carrying their own
    // p-lock keep it and simply ignore the channel value.
    enum NotesLaneParam : uint8_t { NL_PITCH, NL_GATE, NL_VELOCITY, NL_COUNT };
    struct NotesMotionLane {
      bool active = false;
      uint8_t base = 0; // value the gesture started from; slots offset from it
      uint8_t slot[NUM_STEPS];
    };
    NotesMotionLane notesLanes[NUM_CHANNELS][NL_COUNT];
    int8_t notesRecordParam = -1;
    uint8_t notesRecordCh = 0;
    bool notesRecordWritten[NUM_STEPS];
    uint8_t notesRecordSlot[NUM_STEPS];
    int8_t notesLaneParamForPot(uint8_t pot);
    uint8_t notesLaneValue(uint8_t ch, uint8_t param) const;
    int notesLaneOffset(uint8_t ch, uint8_t param, uint8_t stepOverride=255) const;
    // Random velocity and slide are generated once per pattern and held, the
    // way the trigger machines bake their placements, rather than re-rolled
    // on every note. Offsets rather than absolutes, so moving the channel
    // velocity (or looping it) carries the whole shape with it.
    int8_t bakedVelOffset[NUM_CHANNELS][TOTAL_STEPS];
    bool randomSlideEnabled[NUM_CHANNELS] = {};
    void rollBakedVelocity(uint8_t ch);
    bool commitNotesLane();
    void clearNotesLanes(uint8_t ch);
    void releaseNotesLaneForPot(uint8_t ch, uint8_t pot);
    volatile uint8_t laneStepPending = 0;
    volatile bool laneStepDirty = false;
    uint8_t laneSendStep = 0;
    uint8_t laneSendCursor = KickPerformance::PARAM_COUNT; // idle when at end
    void serviceKickLane();
    bool commitKickLane();
    void clearKickLanes();
    void armLaneRecording();

    // --- LIVE PERFORMANCE MODIFIERS (held combos) ---
    bool slideAllHold = false;   // Function + Fill: slide every note on the active channel
    uint32_t clearComboStartMs = 0; // Function + Page + Fill held: clear after 1s
    bool clearComboFired = false;

    // --- MODIFIER ACCESSORS ---
    bool isFunctionHeld();
    bool isFillHeld();
    // keep these as aliases so runEngine() compiles unchanged:
    bool isStartHeld();
    bool isChannelHeld();
    // run state + start/stop button debounce state
    bool isRunning = false;
    bool startLastReading = false;
    bool startState = false;
    unsigned long startLastDebounceTime = 0;
    // debug LED for ISR activity
    volatile bool debugLedFlag;
    uint32_t debugLedOffTime;
    // Encoder 3 (index 2) held slide modifier
    bool encoderSlideHold = false;

    void setupPins();
    void readButtons();
    void scanMatrixStep();
    void onKeyPress(uint8_t row, uint8_t col);
    void onKeyRelease(uint8_t row, uint8_t col);
    void updateEuclid(uint8_t ch);
    void randomizeEuclidMelody(uint8_t ch);
    void readEncoders();
    void shiftEuclidNotes(uint8_t ch, int steps);
    void triggerChannel(uint8_t ch, uint8_t stepOverride=255, uint8_t pageOffset=0);
    void clearTrack(uint8_t ch);
    // --- CONTEXTUAL POT INPUT HANDLERS ---
    void onPotButtonPress(uint8_t pot);
    void onPotButtonRelease(uint8_t pot);
    void handlePotRotation(uint8_t pot, int ticks);
    // --- EEPROM SAVE SYSTEM ---
    struct SaveData {
      uint32_t magicNumber;
      uint32_t savedBpm;
      uint8_t savedNoteLenIdx[NUM_CHANNELS];
      uint8_t savedChannelPitch[NUM_CHANNELS];
      bool savedMuted[NUM_CHANNELS];
      bool savedEuclidEnabled[NUM_CHANNELS];
      uint8_t savedPulses[NUM_CHANNELS];
      uint8_t savedEuclidOffset[NUM_CHANNELS];
      uint8_t savedEuclidScaleMode[NUM_CHANNELS];
      bool savedSteps[NUM_CHANNELS][TOTAL_STEPS];
      uint8_t savedPitch[NUM_CHANNELS][TOTAL_STEPS];
      uint8_t savedNoteLen[NUM_CHANNELS][TOTAL_STEPS];
      uint8_t savedFillStep[NUM_CHANNELS][TOTAL_STEPS];
      uint8_t savedStepRatchet[NUM_CHANNELS][TOTAL_STEPS];
      // Persisted Accent/Slide
      uint8_t savedStepVelocity[NUM_CHANNELS][TOTAL_STEPS];
      uint8_t savedStepSlide[NUM_CHANNELS][TOTAL_STEPS];
      uint8_t savedChannelVelocity[NUM_CHANNELS];
      // Persisted generative parameters
      uint8_t savedRandomSlideProb[NUM_CHANNELS];
      uint8_t savedOctaveSpread[NUM_CHANNELS];
      // Persisted per-channel MIDI Out channel
      uint8_t savedMidiChannel[NUM_CHANNELS];
      // Persisted trigger-machine state (v6)
      uint8_t savedTrigMachine[NUM_CHANNELS];
      uint8_t savedTrigDensity[NUM_CHANNELS];
      uint8_t savedTrigShift[NUM_CHANNELS];
      uint8_t savedMachineOverlay[NUM_CHANNELS][TOTAL_STEPS];
      // Kick-specific live params (v8)
      uint8_t savedKickNoteSpread[NUM_CHANNELS];
      uint8_t savedKickRatchetProb[NUM_CHANNELS];
      uint8_t savedKickExtrasAreFills[NUM_CHANNELS];
      // Pages mode state (v10)
      uint8_t savedNumPages[NUM_CHANNELS];
      // Per-channel pattern length (v11)
      uint8_t savedNumSteps[NUM_CHANNELS];
      // Daisy kick pages (v12). Appended last so every v11 offset is unchanged
      // and a v11 image can still be read field by field.
      KickPerformance::ControllerState savedKickPerformance;
      KickMixer::SavedState savedKickMixer;
      // v1.3.0 (v14). Appended after the v12/v13 kick block for the same
      // reason: every older offset is unchanged, so a v13 image still loads.
      uint8_t savedV14Reserved[3];   // v14/v15 reserve; bytes 0/1 store RAT/microtiming
      uint8_t savedKickSweepTime[NUM_CHANNELS];
      uint8_t savedKickTailMod[NUM_CHANNELS];
      // v15: TAIL MOD became a 0..127 wobble intensity and WAVE was added.
      uint8_t savedKickWave[NUM_CHANNELS];  // 0x80 | BPF MIX; without bit 7 an old HARM value, ignored
      uint8_t savedKickBitcrush; // v19
      uint8_t savedKickErosion,savedKickErosionFreq; // v20, appended
      KickPerformance::FxState savedKickFx; // v21: append only
      uint8_t savedKickPitch; // v22
      uint8_t savedAcidCompAmount[NUM_CHANNELS]; // v24
      uint8_t savedAcidCompEnabled[NUM_CHANNELS];
      uint8_t savedAcidOutputLevel[NUM_CHANNELS]; // v25
      // v26: Acid Seed 3 voice, effect and performance state.
      uint8_t savedAcidParams[NUM_CHANNELS][6];
      uint8_t savedHooverParams[NUM_CHANNELS][6];
      uint8_t savedScreechParams[NUM_CHANNELS][6];
      uint8_t savedSynthFx[NUM_CHANNELS][6];
      uint8_t savedAcidBpfPeriod[NUM_CHANNELS],savedAcidLevel[NUM_CHANNELS];
      uint8_t savedHooverPeriod[NUM_CHANNELS],savedHooverMix[NUM_CHANNELS],savedHooverLevel[NUM_CHANNELS];
      uint8_t savedScreechLevel[NUM_CHANNELS],savedScreechStyle[NUM_CHANNELS];
      uint8_t savedSkitterTiming[NUM_CHANNELS];
      uint8_t savedSynthFlags[NUM_CHANNELS]; // bit 0 Mackie, 1 skitter, 2 acid mod
      // SAVE_MAGIC_V26. (The Acid Seed block above is laid out but is not
      // yet written or read by saveState()/loadState().)
      uint8_t savedKickTime;  // KICK TIME 0..127, 64 = 0 ms (+/-20 ms)
      uint8_t savedAcidTime;  // ACID TIME 0..127, 64 = 0 ms
      uint8_t savedStepMode;  // 0 LIVE STEPS, 1 KICK MODE
      // v28: EXT IN, in the ten bytes v27 appended for GESTALT (removed).
      // Mode 1 = channel 7 is EXT IN (the same byte as v27's mode); then the
      // compressor's on/off and CC12..16 as extInValue[0..4]. The first
      // spare byte is SC HPF (CC17, extInValue[5]); it was always written
      // as 0, which is AUTO, so older v28 images load with AUTO. The second
      // is the bypass (K6 press): 1 = bypassed. The third is the input's
      // 90 Hz high-pass (K5 press): 1 = on; it was always written as 0.
      uint8_t savedExtInMode;
      uint8_t savedExtInOn;
      uint8_t savedExtInValue[5];
      uint8_t savedExtInSpare[3];
      // v16: the mix page's third slot is TAIL ATTACK (was the Tube gain);
      // no new fields, only a new meaning for an old one.
    };
    static_assert(sizeof(SaveData) <= E2END + 1, "SaveData exceeds EEPROM");
    void saveState();
    void loadState();
};

#endif

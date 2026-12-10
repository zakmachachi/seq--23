#ifndef KICK_PERFORMANCE_H
#define KICK_PERFORMANCE_H
#include <Arduino.h>
#include "HeldFxProtocol.h"
#include <Adafruit_SH110X.h>

// Controller state, physical input, focus and outgoing MIDI have separate owners.
class KickPerformance {
public:
  static constexpr uint8_t CC_SLOTS = 29; // one per entry of CC[] in the .cpp
  enum Parameter : uint8_t {
    STUT, LOOP, DELAY, HPF, LPF, PUMP, REVERB, DECAY, TAIL,
    BPF1, BPF2, BPF3, MACKIE, TUBE, SHAPE, BITCRUSH, EROSION, EROSION_FREQ, PITCH, SWEEP, RAT, PARAM_COUNT
  };
  struct RepeatState {
    uint8_t position = 0;
    bool on = false;
    uint8_t division = 0, randomStart = 0, activationPosition = 0;
    int8_t direction = 1, previousStart = -1;
  };
  struct ControllerState {
    uint8_t selectedFx = STUT;
    RepeatState stutter, looper;
    uint8_t delay = 0, hpf = 0, lpf = 0, pumpAmount = 0, reverb = 0;
    uint8_t decay = 64;
    bool reverseEnabled = false;
    uint8_t tailDelayAmount = 0;
    bool tailDelayEnabled = false;
    uint8_t bpfLayerCount = 0, editedBpfLayer = 0;
    uint8_t bpfFrequencyValue[3] = {35,65,95};
    uint8_t mackieAmount = 0, tubeAmount = 0;
    uint8_t selectedCharacterModel = 0; // 0=Mackie, 1=Tube, 2=RAT
    uint8_t kickShape = 64;
    bool pumpEnabled = false;
  };
  using SendCC = bool (*)(void*, uint8_t, uint8_t);
  void begin(SendCC send, void* context);
  void setActive(bool active);
  void bindSweepTime(uint8_t* value) { sweepTime_ = value; }
  void setHeldFx(uint8_t selection,uint16_t held,uint32_t now);
  void renderHeldFx(Adafruit_SH1106G& display,uint32_t bpm,uint32_t now);
  void invalidate(){ dirty_ = true; } // force the next render (e.g. after an overlay)
  struct FxState { uint8_t repeat=0, filter=0, routes=14; }; // DLY, HPF; pump EXT, others E+I. Routes bit4: reverb INT only.
  void setFxMenu(bool enabled);
  void setFunctionHeld(bool held);
  void transport(bool running, uint32_t bar);
  FxState fxState() const { return fx_; }
  void setInternalOnlyReverb();
  void restoreFx(const FxState& state);
  bool resetPending(Parameter p) const;
  uint32_t takeResetParameters();
  // A Function revert restores values, but a bar-end reset requested before
  // it must still happen.
  uint16_t pendingResetMask() const { return resetMask_; }
  void restorePendingResets(uint16_t mask);
  bool idleOverview(uint32_t now) const { return fxMenu_ && uint32_t(now-lastTouchMs_)>=5000; }

  void sampleAngle(uint8_t knob, float angle); // Existing dual-track ADC angle.
  void buttonEdge(uint8_t button, bool pressed, uint32_t now);
  void service(uint32_t now);
  void render(Adafruit_SH1106G& overview, Adafruit_SH1106G* focus,
              uint32_t bpm, uint32_t now);
  const ControllerState& state() const { return state_; }
  // Motion-lane support: read what the focused knob edits, and drive that
  // parameter from outside so a recorded gesture can be replayed. STUT and
  // LOOP are excluded because their value is a position within a repeat
  // session rather than a plain amount.
  Parameter focusedParameter() const;
  // Which parameter a physical knob last moved, PARAM_COUNT if none since the
  // last call. Lets a running lane hand control back when the knob is grabbed.
  Parameter takeUserEditedParameter();
  uint8_t parameterValue(Parameter parameter) const;
  static bool parameterIsLaneable(Parameter parameter){
    return parameter != STUT && parameter != LOOP && parameter < PARAM_COUNT;
  }
  void setParameterValue(Parameter parameter, uint8_t value);
  // Keep a shared CC parameter in sync when another hardware page edits it.
  void syncParameterValue(Parameter parameter, uint8_t value);
  // Legacy ControllerState stays a flat POD with stable EEPROM offsets.
  // The appended BITCRUSH value is saved separately through parameterValue().
  void saveTo(ControllerState& out) const;
  void restoreFrom(const ControllerState& in);
private:
  struct PhysicalPot {
    bool initialized = false;
    float angle = 0;
    float accumulated = 0; // Signed relative movement in MIDI-value units.
  };
  struct ButtonState { bool down = false, longFired = false; uint32_t pressedMs = 0; };
  struct FocusState {
    uint8_t knob = 0;
    bool resetOverlay = false;
    uint32_t resetMs = 0;
  };
  struct MidiState {
    SendCC send = nullptr;
    void* context = nullptr;
    bool initialized = false;
    bool pending[CC_SLOTS] = {};
    uint8_t value[CC_SLOTS] = {};
  };
  uint8_t heldFx_=0;
  uint16_t heldFxMask_=0;
  uint32_t heldFxStart_=0,heldFxFrame_=0;
  ControllerState state_;
  FxState fx_;
  bool fxMenu_=false, functionHeld_=false, running_=false;
  uint16_t resetMask_=0;
  uint32_t resetParameters_=0, bar_=0, now_=0, lastTouchMs_=0;
  void queueResetMask();
  void requestReset(uint8_t knob);
  void zeroEffect(Parameter p, bool send);
  Parameter fxAssignment(uint8_t knob) const;
  void drawFxOverview(Adafruit_SH1106G& display);
  void drawFxFocus(Adafruit_SH1106G& display, bool idle);

  uint8_t erosion_=0, erosionFrequency_=64, pitch_=64;
  uint8_t standaloneSweepTime_=64;
  uint8_t* sweepTime_=&standaloneSweepTime_;
  uint8_t bitcrush_ = 0; // saved separately to preserve legacy EEPROM offsets
  uint8_t ratAmount_ = 0; // stored in the existing reserved EEPROM byte
  PhysicalPot physical_[6];
  ButtonState buttons_[6];
  FocusState focus_;
  MidiState midi_;
  uint8_t userEdited_ = PARAM_COUNT;
  bool active_ = false, dirty_ = true, rendered_ = false, idleShown_ = false;
  uint32_t lastFrameMs_ = 0, renderedBpm_ = 0, idleDotStep_ = 0;

  Parameter assignment(uint8_t knob) const;
  uint8_t& position(Parameter parameter);
  const uint8_t& position(Parameter parameter) const;
  uint8_t outputValue(Parameter parameter) const;
  void queue(uint8_t cc, uint8_t value);
  void flushMidi();
  void snapshot();
  void focusControl(uint8_t knob);
  void reassign(uint8_t knob);
  void adjust(uint8_t knob, int delta);
  void updateRepeat(RepeatState& repeat, bool loop, uint8_t value);
  static void clampRepeat(RepeatState& repeat, uint8_t divisions);
  void resetFx(uint32_t now);
  static uint8_t randomStart(int8_t previous);
  static uint8_t percent(uint8_t value);
  static float smoothstep(float value);
  static float frequency(Parameter parameter, uint8_t value);
  static float releaseMs(uint8_t value);
  static void frequencyText(char* out, size_t size, float hz, bool compact);
  void valueText(Parameter parameter, char* out, size_t size, bool compact) const;
  void drawOverview(Adafruit_SH1106G& display);
  void drawFocus(Adafruit_SH1106G& display, uint32_t bpm);
  void drawVisualization(Adafruit_SH1106G& display, Parameter parameter);
};
#endif

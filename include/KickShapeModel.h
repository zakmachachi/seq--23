#ifndef KICK_SHAPE_MODEL_H
#define KICK_SHAPE_MODEL_H
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// Raw 909 voice preview. The generator's pitch and amplitude laws are drawn
// without any output filtering, gain stages, distortion or FX. Keep this in
// step with KickVoice in daisy-kick/midi_oled_monitor.cpp.

namespace kickdaisy {

inline float clamp01(float x){ return x < 0 ? 0 : (x > 1 ? 1 : x); }
inline float smooth(float x){ x = clamp01(x); return x * x * (3.f - 2.f * x); }
inline float raisedCosine(float x){ return .5f - .5f * cosf(clamp01(x) * 3.14159265f); }
inline float polyBlepSaw(float phase, float dt){
  float y = 2.f * phase - 1.f;
  if (phase < dt){ float t = phase / dt; y -= t + t - t * t - 1.f; }
  else if (phase > 1.f - dt){ float t = (phase - 1.f) / dt; y -= t * t + t + t + 1.f; }
  return y;
}

// KickVoice::ShapeMap: round / punch / hard values across SHAPE.
inline float shapeMap(float x, float a, float b, float c){
  x = clamp01(x);
  return x <= .5f ? a + (b - a) * smooth(x * 2.f) : b + (c - b) * smooth((x - .5f) * 2.f);
}

// MIDI note = the settled body pitch, 30..120 Hz.
inline float noteHz(uint8_t note){
  float f = 440.f * powf(2.f, ((int)note - 69) / 12.f);
  return f < 30.f ? 30.f : (f > 120.f ? 120.f : f);
}

inline float bpfHz(uint8_t value){return 85.f*powf(3200.f/85.f,value/127.f);}
inline float tailPitchSemitones(uint8_t value){
  float x=value<=64 ? (float(value)-64.f)/64.f : (float(value)-64.f)/63.f;
  return 12.f*x*fabsf(x);
}
inline float tailModHz(uint8_t value){
  if(!value)return 0.f;
  float x=float(value-1)/126.f;
  return .02f*powf(800.f,x*x);
}
inline float shapeStartRatio(float x){
  x=clamp01(x);
  float semitones=x<=.5f ? 25.5f*powf(x*2.f,1.8f) : 25.5f+22.5f*smooth((x-.5f)*2.f);
  return powf(2.f,semitones/12.f);
}

// CC78 is centred on the measured 909 sweep, with the useful kick range
// concentrated below centre and the long laser falls at the top.
inline float shapeSweepMs(float position){
  float x=clamp01(position);
  if(x<=.25f) return 4.f*powf(5.f,x*4.f);
  if(x<=.5f) return 20.f*powf(2.9f,(x-.25f)*4.f);
  return 58.f*powf(120.f/58.f,(x-.5f)*2.f);
}
inline uint8_t sweepTimeCC(uint8_t knob){ return knob > 127 ? 127 : knob; }
inline float sweepMs(uint8_t shape, uint8_t sweepKnob){
  (void)shape;
  return shapeSweepMs(sweepTimeCC(sweepKnob)/127.f);
}

// The 909 pitch drop: one exponential from the trigger sample, linear in
// frequency, settling on the note: f(t) = note * (1 + (R-1) * exp(-t/tau)).
// R comes from SHAPE (shapeStartRatio), tau from SWEEP:
//   tau = 0.40 * sweep time  (1.6 ms .. 23.2 ms at the centre .. 48 ms).
// The old curve rose for 15% of the sweep time and then fell with
// tau = 0.36 * sweep time; 0.40 makes the new drop reach one semitone above
// the note at the same moment the old one did at the centre (~93 ms), so the
// knob keeps its feel while the drop now starts at the trigger.
inline float sweepTauMs(float sweepTimeMs){ return .40f * sweepTimeMs; }

// WAVE (CC64): one phase-locked oscillator morphing sine -> saw -> square.
// 0 = sine, 0.5 = saw, 1 = square. Every shape is scaled so its fundamental
// is exactly sin(2 pi phase), so the sub is identical at every setting and
// WAVE only adds harmonics: saw = sum sin(k t)/k, square = sum_odd sin(k t)/k.
// Both are zero at phase 0.5, where every hit starts.
struct WaveMix { float saw, square; };
inline WaveMix waveMix(float wave){
  const float w = clamp01(wave);
  return w <= .5f ? WaveMix{2.f * w, 0.f} : WaveMix{2.f - 2.f * w, 2.f * w - 1.f};
}
inline float sawNaive(float phase){ return 1.57079633f * (1.f - 2.f * phase); }
inline float squareNaive(float phase){ return phase < .5f ? .785398163f : -.785398163f; }
// Two-sample polyBLEP residual for a unit upward step, t = phase from the
// edge in cycles. Used by the controller preview; the Seed uses a longer
// band-limited step (see KickBlepTable in the firmware).
inline float polyBlep(float t, float dt){
  if (t < dt){ t /= dt; return t + t - t * t - 1.f; }
  if (t > 1.f - dt){ t = (t - 1.f) / dt; return t * t + t + t + 1.f; }
  return 0.f;
}
// WAVE's added harmonics (zero fundamental) at one phase, for previews.
inline float waveLayer(float phase, float dt, float wave, float sine){
  const WaveMix m = waveMix(wave);
  if (m.saw <= 0.f && m.square <= 0.f) return 0.f;
  float half = phase + .5f; half -= floorf(half);
  const float saw = sawNaive(phase) + 3.14159265f * polyBlep(phase, dt);
  const float square = squareNaive(phase) + 1.57079633f * (polyBlep(phase, dt) - polyBlep(half, dt));
  return m.saw * (saw - sine) + m.square * (square - sine);
}

// KickCurveExponent: the sweep falls as exp(-6.9 u^g), u = t / sweep time.
inline float curveExponent(uint8_t cc){
  return cc <= 64 ? .5f + .5f * cc / 64.f : 1.f + 1.5f * (cc - 64) / 63.f;
}

// KickBellyScale: scale on the punch window's times, 64 = 1x.
inline float bellyScale(uint8_t cc){
  return cc <= 64 ? .35f + .65f * cc / 64.f : 1.f + (cc - 64) / 63.f;
}

// MacroDecaySeconds: T30 after the 100 ms click/punch section. The top
// position is an indefinite sustain; one step below is a sixteen-beat tail.
inline float decaySeconds(uint8_t decay,uint32_t bpm=120){
  float x=float(decay)/127.f;
  if(decay>=127)return INFINITY;
  float maxSeconds=960.f/fmaxf(20.f,float(bpm)); // 16 quarter notes
  return .040f*powf(maxSeconds/.040f,x);
}

// MacroTailDelayMs: silent gap length, starting after BELLY and a 3 ms fall.
// The expanded macro range reaches 2.4 s so long-tail kicks can create gaps
// beyond an eighth note without depending on the current tempo.
inline float tailDelayMs(uint8_t amount, uint32_t bpm){
  (void)bpm;
  return 2400.f * powf(amount / 127.f, 1.7f);
}

// CC42: reserve a small range for sweep-length holds, concentrate most knob
// positions across the useful 90..400 ms zone, then leave the top for long
// whole-note holds. The same mapping drives the controller readout and Seed.
inline float ampHoldMs(uint8_t amount, float sweepMs, float wholeNoteMs){
  const float low = fmaxf(sweepMs,90.f);
  const float middle = fmaxf(low,400.f);
  const float whole = fmaxf(wholeNoteMs,middle);
  const float x = float(amount) / 127.f;
  const float first = 8.f / 127.f;
  const float last = 116.f / 127.f;
  if(x <= first)
    return sweepMs + (low-sweepMs) * (x/first);
  if(x <= last)
    return low + (middle-low) * ((x-first)/(last-first));
  return middle + (whole-middle) * ((x-last)/(1.f-last));
}

} // namespace kickdaisy

struct KickShapeInputs {
  uint8_t note = 33;          // MIDI note (channel root): the body pitch
  uint8_t shape = 64;         // SHAPE: pitch-sweep depth
  uint8_t sweepTime = 64;     // Menu 1 K3 SWEEP, 4..100 ms
  uint8_t velocity = 64;      // retained for patch/layout compatibility
  uint8_t wave = 0;           // retained for patch/layout compatibility
  uint8_t decay = 64;         // K2 DECAY
  bool tailOn = false;        // retained for patch/layout compatibility
  uint8_t tailAmount = 0;     // retained for patch/layout compatibility
  uint8_t punch = 127;        // fixed internal voice level
  uint8_t sub = 0;            // no separate sub layer
  uint8_t tmod = 0;           // TMOD: rate; 0 one-shot, 1..127 .125..16 Hz
  uint8_t belly = 64;         // retained for patch/layout compatibility
  uint32_t bpm = 120;
  int32_t elapsedMs = -1;     // since this channel's last hit; < 0 = idle

  // Everything that changes the picture (the cursor's elapsedMs does not).
  // KickShape::compute(), the WAVE layer and kickViewMs() read only these;
  // comparing TUNE/TMOD/tempo too re-simulated the whole kick on every frame
  // while one of those knobs was turning, for an identical picture.
  bool sameShape(const KickShapeInputs& o) const {
    return note == o.note && shape == o.shape && sweepTime == o.sweepTime &&
           decay == o.decay && wave == o.wave;
  }
};

// A scope preview of the raw oscillator and its short harmonic attack shoulder.
struct KickShape {
  float f0 = 55, depth = 0, sweepMs = 28, tauMs = 11.2f, decayS = .127f;
  float peakRatio = 1, bodyHoldMs = 100.f;

  void compute(const KickShapeInputs& in){
    using namespace kickdaisy;
    f0 = noteHz(in.note);
    peakRatio = shapeStartRatio(in.shape / 127.f);
    depth = peakRatio - 1.f;
    sweepMs = kickdaisy::sweepMs(in.shape, in.sweepTime);
    tauMs = sweepTauMs(sweepMs);
    decayS = decaySeconds(in.decay,in.bpm);
  }

  // KickVoice's pitch: one exponential drop from the peak, from the trigger.
  float pitchHz(float ms) const {
    return f0 * (1.f + depth * expf(-ms / tauMs));
  }
  float envelope(float ms) const {
    float age = ms - bodyHoldMs;
    return age <= 0 ? 1.f : expf(-3.453877639f * age / (decayS * 1000.f));
  }
};

// WAVE as a picture, w x h pixels at (x, y): one cycle of the oscillator,
// sine at 0, saw at the middle, square at the top, scaled to fill the box.
template <class D>
void drawWaveIcon(D& d, int x, int y, int w, int h, uint8_t wave, uint16_t white){
  const float m = wave / 127.f;
  const kickdaisy::WaveMix mix = kickdaisy::waveMix(m);
  const float peak = 1.f + mix.saw * .57079633f - mix.square * .21460184f;
  int prev = -1;
  for (int i = 0; i < w; i++){
    float ph = (float)i / (w - 1);       // one cycle
    if (ph >= 1.f) ph = .9999f;
    const float fundamental = sinf(ph * 6.2831853f);
    float v = fundamental + kickdaisy::waveLayer(ph, 0.f, m, fundamental);
    v = fmaxf(-1.f, fminf(1.f, v / peak));
    int yy = y + (int)lroundf((1.f - v) * .5f * (h - 1));
    if (prev >= 0) d.drawLine(x + i - 1, prev, x + i, yy, white);
    prev = yy;
  }
}

// CURVE as a picture, w x h pixels at (x, y): the pitch falling from the top
// left to the note at the bottom right, exp(-6.9 u^g) as the Daisy has it.
template <class D>
void drawCurveIcon(D& d, int x, int y, int w, int h, uint8_t curve, uint16_t white){
  float g = kickdaisy::curveExponent(curve);
  int prev = -1;
  for (int i = 0; i < w; i++){
    float u = (float)i / (w - 1);
    float v = expf(-6.907755f * powf(u, g));     // 1 at the left, ~0 at the right
    int yy = y + (int)lroundf((1.f - v) * (h - 1));
    if (prev >= 0) d.drawLine(x + i - 1, prev, x + i, yy, white);
    prev = yy;
  }
}

// Screen 2's time axis: linear, so the sweep reads as it sounds, tight cycles
// at the front opening out onto the body. The first 150 ms of the hit, or
// with TAIL DELAY on, long enough to show the tail all the way back.
inline float kickViewMs(const KickShape& k){
  float ms = k.bodyHoldMs + 2.1f * k.decayS * 1000.f;
  if(!isfinite(ms))ms=5000.f;
  if(ms>10000.f)ms=10000.f;
  return ms < 150.f ? 150.f : ms;
}

// Draws the 128x64 clean-generator preview, as a scope.
// While a hit is sounding, the part already played is solid, the rest is
// dimmed, and a cursor runs across in real time. D is any Adafruit_GFX-like
// display with clearDisplay, setTextSize, setTextColor, setCursor,
// print(const char*), drawPixel and drawFastVLine.
template <class D>
void drawKickShape(D& d, const KickShapeInputs& in, uint16_t white, uint16_t inverse){
  (void)inverse;
  KickShape k; k.compute(in);
  d.clearDisplay();
  d.setTextSize(1);
  d.setTextColor(white);

  // Header: selected body note and settled oscillator frequency, sweep right.
  static const char* const NOTE_NAMES[] = {"C","C#","D","D#","E","F","F#","G","G#","A","A#","B"};
  char text[16];
  snprintf(text, sizeof(text), "%s%d %.0fHz", NOTE_NAMES[in.note % 12], (int)(in.note / 12) - 1, k.f0);
  d.setCursor(0, 0); d.print(text);
  if (k.depth > .005f) snprintf(text, sizeof(text), "%.1fx %.0fms", 1.f + k.depth, k.sweepMs);
  else snprintf(text, sizeof(text), "NO SWEEP");
  d.setCursor(128 - 6 * (int)strlen(text), 0); d.print(text);

  // Raw oscillator scope: no crossover, EQ shelf, distortion, gain macro,
  // compressor, output filter or FX is drawn because none is in this mode.
  const int mid = 37, half = 26;
  static int8_t lo[128], hi[128];
  static KickShapeInputs last;
  static bool cached = false;
  const float viewMs = kickViewMs(k);
  if (!cached || !in.sameShape(last)){
    cached = true; last = in;
    for (int x = 0; x < 128; x++){ lo[x] = 127; hi[x] = -128; }
    // At most 4096 samples (32 per column) for the min/max scope. A fixed
    // 12 kHz made a long decay (up to ~5 s on screen) cost ~60k samples.
    const float sr = fminf(12000.f, 4096.f / (viewMs * .001f));
    float phase = .5f;
    int prevX = 0, prevY = 0;
    const int n = (int)(viewMs * .001f * sr);
    // KickVoice's punch layers: SHAPE scales the 6 ms attack shoulder and the
    // 20..100 ms 2nd/3rd "hammer"; SHAPE 0 is the plain sustained bass sine.
    const float shapeX = in.shape / 127.f;
    const float character = kickdaisy::smooth(shapeX * 5.f);
    const float hammer = sqrtf(shapeX);
    const float wave = in.shape ? in.wave / 127.f : 0.f;
    float cycles = 0.f;
    for (int i = 0; i < n; i++){
      float ms = i * 1000.f / sr;
      float f = k.pitchHz(ms);
      float attack = character * expf(-ms / 6.f);
      // sin(2..7 theta) from one sine/cosine pair: sin((m+1)t) =
      // 2cos(t)sin(mt) - sin((m-1)t). Same waveform, two calls instead of five.
      const float th = phase * 6.2831853f;
      const float s1 = sinf(th), c2 = 2.f * cosf(th);
      const float s2 = c2 * s1;
      const float s3 = c2 * s2 - s1;
      const float s4 = c2 * s3 - s2;
      const float s5 = c2 * s4 - s3;
      const float s6 = c2 * s5 - s4;
      const float s7 = c2 * s6 - s5;
      float body = s1 + character * attack * (-.30f*s3 + .22f*s5 - .05f*s7);
      if (ms >= 20.f && ms <= 100.f){
        const float t = (ms - 20.f) / 80.f;
        const float bump = t < .25f ? kickdaisy::smooth(t / .25f)
                                    : 1.f - kickdaisy::smooth((t - .25f) / .75f);
        body += hammer * bump * (.24f*s2 - .13f*s3);
      }
      // WAVE enters at the first upward zero crossing, full one cycle later.
      body += kickdaisy::smooth(cycles - .5f) * kickdaisy::waveLayer(phase, f / sr, wave, s1);
      if (cycles < 2.f) cycles += f / sr;
      float y = .55f * k.envelope(ms) * body;
      int yy = mid - (int)lroundf(y * half);
      int x = (int)(127.f * ms / viewMs); if (x > 127) x = 127;
      if (i == 0){ prevX = x; prevY = yy; }
      for (int cx = prevX; cx <= x; cx++){
        int cy = x == prevX ? yy : prevY + (yy - prevY) * (cx - prevX) / (x - prevX);
        int y0 = cx == prevX ? prevY : cy;
        if (cy < lo[cx]) lo[cx] = (int8_t)cy;
        if (cy > hi[cx]) hi[cx] = (int8_t)cy;
        if (y0 < lo[cx]) lo[cx] = (int8_t)y0;
        if (y0 > hi[cx]) hi[cx] = (int8_t)y0;
      }
      prevX = x; prevY = yy;
      phase += f / sr; phase -= floorf(phase);
    }
  }

  // Played part solid, the rest dimmed, and the cursor, while it sounds.
  bool playing = in.elapsedMs >= 0 && in.elapsedMs < (int32_t)viewMs;
  int cursor = playing ? (int)(127.f * in.elapsedMs / viewMs) : 128;
  for (int x = 0; x < 128; x++){
    if (hi[x] < lo[x]) continue;
    if (x <= cursor) d.drawFastVLine(x, lo[x], hi[x] - lo[x] + 1, white);
    else for (int y = lo[x]; y <= hi[x]; y++) if (((x + y) & 1) == 0) d.drawPixel(x, y, white);
  }
  if (playing) for (int y = 10; y < 64; y += 2) d.drawPixel(cursor, y, white);
}
#endif

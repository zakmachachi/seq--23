#include "daisy_seed.h"
#include "stm32h7xx_hal.h"

#include <math.h>
#include <stdint.h>
#include "midi_rx_queue.h"
#include "midi_pulse_output.h"
#include "erosion_fx.h"
#include "external_pitch_fx.h"
#include "input_gate.h"
#include "output_handover.h"
#include "../include/FixedDelayTap.h"
#include "../include/KickShapeModel.h"
#include "../include/RatDistortion.h"
#include "effects/HeldFxEngine.h"
#include "effects/ExtStutter.h"
#include "effects/ExtInputHighPass.h"
#include "effects/KickBpfLfo.h"
#include "../include/SoftSynthProtocol.h"
#include "../include/ExtInProtocol.h"

using namespace daisy;


/* ============================================================
   HARDWARE
   ============================================================ */

DaisySeed hw;
UART_HandleTypeDef midi_uart;
static MidiRxQueue midi_rx;
static volatile uint32_t midi_uart_errors = 0;
static volatile uint32_t audio_max_cycles = 0, audio_overruns = 0;
#if defined(__arm__)
/* Fast memory (kick_flash.lds). The firmware's code is linked to run from
 * the ITCM and its constant tables to be read from the DTCM, the two RAMs
 * wired straight to the processor core. This copies both out of flash. It
 * runs from flash itself, as the first thing after the C start-up's own
 * copy of .data: .preinit_array is called before any static constructor,
 * and the constructors in this file are already ITCM code.
 *
 * Why: one 2-sample block of audio touches about 12 KB of code, and the
 * processor reads flash through a 16 KB cache, two entries per address
 * slot. Code that collides there is fetched from flash again in every
 * block, at tens of cycles a line, and which code collides changes with
 * every build. Nothing run from the ITCM goes through that cache. */
extern "C" {
extern uint32_t _sfast_text, _efast_text, _sifast_text;
extern uint32_t _sfast_rodata, _efast_rodata, _sifast_rodata;
}
__attribute__((section(".boot_text"), noinline, used))
static void KickLoadFastMemory()
{
    // Both are on from reset on this chip; said here so it does not rest
    // on that.
    SCB->ITCMCR |= SCB_ITCMCR_EN_Msk;
    SCB->DTCMCR |= SCB_DTCMCR_EN_Msk;
    __DSB(); __ISB();
    volatile uint32_t* to = &_sfast_text;
    for(const uint32_t* from = &_sifast_text; to != &_efast_text;) *to++ = *from++;
    to = &_sfast_rodata;
    for(const uint32_t* from = &_sifast_rodata; to != &_efast_rodata;) *to++ = *from++;
    __DSB(); __ISB();
}
__attribute__((section(".preinit_array"), used))
static void (*const kick_load_fast_memory)() = KickLoadFastMemory;

// The audio interface's two DMA streams (libDaisy gives SAI1 streams 0 and
// 1 of DMA1); the one whose direction is memory to peripheral is the output.
static inline DMA_Stream_TypeDef* SaiTxStream()
{ return ((DMA1_Stream0->CR >> 6) & 3u) == 1u ? DMA1_Stream0 : DMA1_Stream1; }
static inline DMA_Stream_TypeDef* SaiRxStream()
{ return ((DMA1_Stream0->CR >> 6) & 3u) == 1u ? DMA1_Stream1 : DMA1_Stream0; }
// Each block reaches the converter at the start of the next call, whatever
// it took to compute (output_handover.h).
static OutputHandover output_handover;
#endif
// Overload guard: when audio blocks keep running close to their deadline the
// main loop gets no time to parse MIDI and the whole machine feels frozen.
// The audio callback then fades the Mackie/Tube character out for a moment
// (a dry kick instead of a lockup). Written and read only in the audio IRQ.
static bool character_shed_active = false;
static uint32_t character_shed_until_ms = 0;
static volatile uint32_t character_sheds = 0;

// USB serial diagnostics (Seed micro-USB, 1 line per second; set this true
// and build with OPT=-Os, at -O2 it does not fit in flash). Measures what
// the codec input and output actually carry on hardware, which the desktop
// harness cannot. Accumulated in the audio callback, printed by main().
static constexpr bool KICK_USB_DIAGNOSTICS = false;
static constexpr size_t AUDIO_BLOCK_SIZE = 2; // see SetAudioBlockSize
struct DiagStats
{
    double sum[2], sum_sq[2];
    float peak[2], out_peak;
    uint32_t samples, max_cycles;
};
static DiagStats diag_accum, diag_snapshot;
static volatile bool diag_snapshot_ready = false;

// Bench build only (make OPT="-O2 -DKICK_CPU_PROFILE=1"): cycle counts per
// stage of the audio callback on USB serial, once a second, split into
// blocks with the character stage running ("on") and shed ("shed"). The
// shed threshold is raised to 97% so the true cost shows.
#ifndef KICK_CPU_PROFILE
#define KICK_CPU_PROFILE 0
#endif
#if KICK_CPU_PROFILE && defined(__arm__)
// The USB stack does not fit beside the firmware at -O2. The Seed's SPI
// driver and its USB host stack are linked but never used here; in this
// bench build their entry points are replaced by nothing, which leaves both
// out.
extern "C" {
void dsy_spi_global_init(void) {}
HCD_HandleTypeDef hhcd_USB_OTG_HS;
void HAL_HCD_IRQHandler(HCD_HandleTypeDef*) {}
}
enum { PROF_PRE, PROF_VOICE, PROF_BPF, PROF_CHAR, PROF_FX, PROF_COMP, PROF_LIMIT, PROF_SECTIONS };
struct ProfBucket { uint64_t sum[PROF_SECTIONS]; uint64_t total; uint32_t blocks, max_block; };
struct ProfStats { ProfBucket bucket[2]; uint32_t samples; };
static ProfStats prof_accum, prof_snapshot;
static volatile bool prof_snapshot_ready = false;
static uint32_t prof_mark, prof_block[PROF_SECTIONS];
// Late blocks, which the callback's own time does not show: the longest and
// the count of over-long waits between one callback's start and the next.
// On time, every wait is one block (2 samples).
// What the input carries and what leaves, in numbers, to find where grit
// gets in when a distortion model is on and no kick is playing:
//   in_*   the two inputs summed, as the converter delivers them
//   res    the output minus the input it should be (24 samples earlier):
//          anything the firmware itself adds while no kick plays
// "hf" is the rms of the sample-to-sample difference over the rms: it rises
// when samples are dropped, repeated or noisy. "nyq" is the part of the
// input that alternates sign every sample (pickup at the block rate).
struct BenchAudio
{
    double in_sq, in_diff_sq, in_nyq, out_sq, out_diff_sq, res_sq, loop_sq;
    float in_peak;
};
static BenchAudio bench_accum, bench_snapshot;
static float bench_in_prev, bench_out_prev;
static uint32_t bench_n;
// Without a sequencer attached the bench build steps through the distortion
// models by itself (in the main loop); the first MIDI channel message ends that.
static bool bench_midi_seen = false;
static uint8_t bench_state = 255;
// Half a second of both inputs and the output, as samples, from each of the
// eight states (taken 5 s into the state). Writing "CAP!" to the serial port
// sends them: "CAPBEGIN <bytes>", the floats [state][in1,in2,out][n], "CAPEND".
static constexpr uint32_t BENCH_CAP_N = 24000;
static float DSY_SDRAM_BSS bench_cap[8][3][BENCH_CAP_N];
static volatile uint32_t bench_cap_n = BENCH_CAP_N;
static volatile uint8_t bench_cap_state = 0, bench_cap_done = 0;
static volatile bool bench_cap_request = false;
static uint32_t bench_last_elapsed;
// The slowest block of the second, stage by stage (cycles per block).
static uint32_t bench_worst[PROF_SECTIONS + 1];
static volatile uint32_t bench_worst_seen[PROF_SECTIONS + 1];
// With a sequencer driving: "CAP!" records 2.4 s of [input 1, the kick ahead
// of the mix, the output, the EXT IN gain, the distortion amount] and sends
// it, followed by the last value of every CC received on the kick channel.
static constexpr uint32_t BENCH_LIVE_N = 115200;
static_assert(sizeof(bench_cap) == 5u * BENCH_LIVE_N * sizeof(float), "the live capture reuses the buffer");
static volatile uint32_t bench_live_n = BENCH_LIVE_N;
static uint8_t bench_cc[128];
// Where the output converter's DMA is reading while a block is computed.
// The driver copies a block to the converter's buffer only after the callback
// returns; tx_taken[n] counts blocks of which the DMA had by then already
// taken n words (stale samples went to the converter). tx_lead[n] counts
// where the DMA stood, in words past the block being written, at the start.
static uint32_t bench_tx_lead[8], bench_tx_taken[5], bench_half_start, bench_words;
static volatile uint32_t bench_tx_lead_seen[8], bench_tx_taken_seen[5];
static inline DMA_Stream_TypeDef* BenchTxStream(){ return SaiTxStream(); }
static inline DMA_Stream_TypeDef* BenchRxStream(){ return SaiRxStream(); }
static uint32_t prof_last_start, prof_gap_max, prof_gap_late;
// A block has one block period from its interrupt to hand its samples back.
// prof_finish_*: how late it started (gap beyond one period) plus how long it
// ran; over one period means the converter was given stale samples.
static uint32_t prof_gap, prof_finish_max, prof_finish_over;
static volatile uint32_t prof_gap_max_seen, prof_gap_late_seen, prof_finish_max_seen, prof_finish_over_seen;
// Typing "DFU!" into the bench build's USB port restarts it in the ROM
// bootloader, so the next image can be written without pressing BOOT.
static volatile bool bench_dfu_request = false;
static void BenchUsbReceive(uint8_t* data, uint32_t* length)
{
    static uint8_t matched = 0;
    static const char key[] = "DFU!";
    for(uint32_t i = 0; i < *length; ++i)
    {
        matched = data[i] == uint8_t(key[matched]) ? uint8_t(matched + 1u) : uint8_t(data[i] == uint8_t(key[0]));
        if(matched == 4u){ bench_dfu_request = true; matched = 0; }
    }
    static uint8_t cap_matched = 0;
    static const char cap_key[] = "CAP!";
    for(uint32_t i = 0; i < *length; ++i)
    {
        cap_matched = data[i] == uint8_t(cap_key[cap_matched]) ? uint8_t(cap_matched + 1u) : uint8_t(data[i] == uint8_t(cap_key[0]));
        if(cap_matched == 4u){ bench_cap_request = true; cap_matched = 0; }
    }
}
#define PROF_START() do { prof_mark = DWT->CYCCNT; \
    prof_gap = prof_mark - prof_last_start; prof_last_start = prof_mark; \
    if(prof_gap > prof_gap_max) prof_gap_max = prof_gap; \
    if(prof_gap > SystemCoreClock / 48000u * 3u) ++prof_gap_late; } while(0)
#define PROF_END(s) do { const uint32_t prof_now = DWT->CYCCNT; \
    prof_block[s] += prof_now - prof_mark; prof_mark = prof_now; } while(0)
#else
#define PROF_START() ((void)0)
#define PROF_END(s) ((void)0)
#endif


// Eurorack interface logic outputs (3.3 V): D12/header pin 13 and D3/pin 4.
// Use external protected/level-shifted trigger drivers where 5 V is required.
static constexpr int EURO_KICK_GPIO = 12, EURO_CLOCK_GPIO = 3;
static constexpr uint32_t EURO_CLOCK_DIVIDER = 1; // 1=24 PPQN, 6=sixteenths
static_assert(EURO_CLOCK_DIVIDER>0, "Clock divider must be nonzero");
static GPIO euro_kick_gpio, euro_clock_gpio;
static MidiPulseOutput euro_kick_pulse, euro_clock_pulse;
static bool euro_gpio_ready=false, euro_kick_high=false, euro_clock_high=false;
static uint32_t euro_clock_phase=0;

static void InitEuroOutputs()
{
    euro_kick_gpio.Init(hw.GetPin(EURO_KICK_GPIO),GPIO::Mode::OUTPUT,GPIO::Pull::PULLDOWN);
    euro_clock_gpio.Init(hw.GetPin(EURO_CLOCK_GPIO),GPIO::Mode::OUTPUT,GPIO::Pull::PULLDOWN);
    euro_kick_gpio.Write(false);euro_clock_gpio.Write(false);
    euro_gpio_ready=true;
}
static void ResetEuroOutputs()
{
    euro_kick_pulse.Reset();euro_clock_pulse.Reset();
    euro_kick_high=euro_clock_high=false;
    euro_clock_phase=0;
    if(euro_gpio_ready){euro_kick_gpio.Write(false);euro_clock_gpio.Write(false);}
}
static void ServiceEuroOutputs(uint32_t block_samples)
{
    // 48 kHz: 5 ms trigger / 1 ms low; 1 ms clock / >=1 callback low.
    bool kick=euro_kick_pulse.Advance(block_samples,240,48);
    bool clock=euro_clock_pulse.Advance(block_samples,48,16);
    if(euro_gpio_ready && kick!=euro_kick_high)euro_kick_gpio.Write(kick);
    if(euro_gpio_ready && clock!=euro_clock_high)euro_clock_gpio.Write(clock);
    euro_kick_high=kick;euro_clock_high=clock;
}

/* ============================================================
   GLOBAL CONSTANTS
   ============================================================ */

static constexpr float SAMPLE_RATE = 48000.0f;


static constexpr float TWO_PI =
    6.2831853071795864769f;

static constexpr float PI =
    3.14159265358979323846f;


/* ============================================================
   ADDED PERFORMANCE / MIXER FEATURES
   ============================================================

   Deterministic kick generator with a clean low end.

   Performance routing:

       Digitakt / external IN1 -> external FX -> mixer2
       real-kick + ghost-clock pump on external input
       MIDI-clock dotted delay on external input
       MIDI-clock 1/16 stutter on kick + external lanes
       quantized looper on external input
       DJ high-pass on external input only
       chromatically tuned kick with a high-passed character return

   All performance FX start OFF.

   Channel 16 remains the ORIGINAL fixed2 character-layer control.
   ============================================================ */


/* External input. */
// EXT IN back at unity (it was muted in software, which also left PUMP with
// nothing to duck). The v1.4.0 input gate keeps an unplugged jack's pickup
// out of the mix instead.
/* The audio input pathway: the two inputs, their gate, the clocked PUMP, the
 * EXT IN sidechain compressor (CC11..17) and EXT KICK. Built with
 * -DKICK_AUDIO_IN=0 the pathway is parked: the inputs are not read, nothing
 * of them reaches the outputs, the CCs are accepted with no effect and the
 * Seed plays the kick alone (test/ext_in/parked.cpp covers that build). */
#ifndef KICK_AUDIO_IN
#define KICK_AUDIO_IN 1
#endif
/* Processor speed: 400 MHz (false) or the Seed's 480 MHz mode (true). At
 * 480 MHz the board's analogue output carried a static noise whenever the
 * BPF bank was on (heard on the bench, 17 Dec 2026; the two builds differ in
 * this one value and the 400 MHz one is clean), so 400 MHz it is. */
#ifndef KICK_480MHZ
#define KICK_480MHZ false
#endif
/* Level of the kick oscillator (main and overlay voice) as it enters the
 * chain. 0.5 = 6 dB down, asked for at the bench to give the distortions
 * more room: a clean kick leaves 6 dB quieter than it did (it peaked at
 * -3 dBFS at KICK GAIN 0 dB, now -9 dBFS); a heavily distorted one, which
 * the saturators level out, changes less. The level tests in test/ were
 * calibrated at 1.0 and build with that. */
#ifndef KICK_OSCILLATOR_LEVEL
#define KICK_OSCILLATOR_LEVEL 0.5f
#endif
static constexpr float EXTERNAL_INPUT_1_GAIN = 1.00f;
static InputGate external_input_gate;
// extin::ROUTE: 0 idle (gated), 1 in use (no gate), 2 bypass (the inputs go
// straight to the mix). The bypass is faded in and out over 5 ms.
static volatile uint8_t ext_in_route = 0;
static float ext_bypass_mix = 0.0f;
static bool ext_was_bypassed = false;
// extin::HPF: 90 Hz, 48 dB/octave, first in the input's chain. Off, it is
// not in the path (effects/ExtInputHighPass.h).
static volatile bool ext_in_hpf_on = false;
static ExtInputHighPass ext_input_highpass;
/* Pad 5: quarter-note beat repeat on the audio input (effects/ExtStutter.h).
 * Its one beat of memory is 240 KB, more than the main RAM has left, and the
 * SDRAM is an outside bus written on every sample. It sits in the second
 * internal RAM bank instead, above the bank's first 32 KB: that part is set
 * up uncached for libDaisy's audio and MIDI DMA buffers, which the name of
 * the section keeps ahead of this in the link. The bank is not cleared at
 * start-up; the stutter never reads what it has not written. */
#if defined(__arm__)
__attribute__((section(".sram1_bss_ext_stutter"), aligned(32768)))
#endif
static float ext_stutter_ring[ExtStutter::N];
static ExtStutter ext_stutter;
// Input 2 is summed with input 1 to mono, each at unity, ahead of the input
// gate: a source on either socket is heard, and one on input 1 alone is at
// the level it always was. (Input 2 used to be muted because its socket
// picked up hum when left unplugged. The gate, which came later, keeps that
// pickup out unless it averages above -36 dBFS.)
static constexpr float EXTERNAL_INPUT_2_GAIN = 1.00f;

/*
 * Leave some mix headroom without modifying the original kick gain.
 * Increase later if the Digitakt return is too quiet.
 */
static constexpr float EXTERNAL_RETURN_GAIN = 0.62f;


/* Both outputs carry mixer2's mono mix: kick FX + external FX, then glue.
 * Independent branch trims reserve headroom before the shared output trim.
 * The external HPF stays in its own branch and never filters the generator.
 */
static constexpr float KICK_OUTPUT_LINEAR_GAIN = 0.06f;

/* Level restored after the glue, so its threshold and the kick's internal
 * balance are unchanged. +6 dB: the all-max mixer grid peaks at .72 and a
 * full-scale input sine plus an all-max kick at .90, both below the .93
 * ceiling knee. A louder line output lifts the kick above the DAC noise
 * floor instead of making the amp do it.
 * The external branch is trimmed by the same factor, so its input-to-output
 * gain is unchanged.
 */
static constexpr float OUTPUT_MAKEUP_GAIN = 2.0f;
static constexpr float EXTERNAL_OUTPUT_LINEAR_GAIN = 1.0f / OUTPUT_MAKEUP_GAIN;

/* Canonical libDaisy non-interleaved channel indices. */
static constexpr size_t KICK_OUTPUT_CHANNEL = 0;
static constexpr size_t EXTERNAL_OUTPUT_CHANNEL = 1;
static constexpr size_t EXTERNAL_INPUT_CHANNEL_1 = 0;
static constexpr size_t EXTERNAL_INPUT_CHANNEL_2 = 1;
static_assert(KICK_OUTPUT_CHANNEL != EXTERNAL_OUTPUT_CHANNEL,
              "Kick and external outputs must be different physical channels");


/* Performance effects: OFF initially. */
static bool PERF_PUMP_ENABLED = false;
static bool PERF_CLOCKED_DELAY_ENABLED = false;
static bool PERF_STUTTER_ENABLED = false;
static bool PERF_DJ_HPF_ENABLED = false;
static bool PERF_QUANT_LOOPER_ENABLED = false;


/* ============================================================
   USER-TUNABLE KICK GAIN / ANATOMY CONTROLS
   ============================================================

   These are intentionally all gathered in one place.

   They are plain code-level trims, not MIDI parameters.

   START HERE if the output level / kick anatomy needs balancing.
   ============================================================ */

/*
 * Final digital gain immediately before the DAC outputs.
 *
 * 1.00 = unity
 * 1.25 = +1.94 dB
 * 1.40 = +2.92 dB
 *
 * Nothing limits the output after it: past DAC full scale it clips.
 */
/*
 * HEADROOM FIX:
 *
 * The old +2.1 dB master boost made downstream threshold crossings much
 * easier once character/filter energy accumulated.
 *
 * Keep the kick at unity here; the analogue/output stage can provide
 * level downstream without forcing the DSP into limiters.
 */
/*
 * MIX PAGE PARAMETERS (Teensy FUNCTION + MENU2, CC53..59 on channel 15).
 *
 * These were compile-time constants. They are now live so the mix stage can
 * be dialled on the hardware instead of rebuilt. Defaults reproduce the
 * tuned values exactly, so behaviour is unchanged until a CC arrives.
 *
 * CC value 0..127 maps linearly to 0..MAX for each.
 */
static volatile float param_line_gain    = 1.00f;   /* CC53, bipolar +/-15 dB output gain */
static volatile float param_mackie_gain  = 0.65f;   /* CC54, max 1.25 */
static volatile float param_tube_gain    = 0.60f;   /* CC55, max 1.25 */
static volatile float param_bpf_return   = 4.00f;   /* CC75, BPF MIX: return bank level, max 8.0 */
static volatile float param_sub_gain     = 1.00f;   /* CC57, clean low-shelf boost 0..15 dB endpoint */
static volatile float param_punch_gain   = 1.00f;   /* CC58, clean LPF lane gain 0..1 */
static volatile float param_reverb_amount = 0.0f;   /* CC36, FX page  */

/* Function + Menu-2 knob 1 (CC53): bipolar output trim, 0 dB at centre. */
static constexpr float PARAM_MACKIE_GAIN_MAX  = 1.25f;
static constexpr float PARAM_TUBE_GAIN_MAX    = 1.25f;
static constexpr float PARAM_BPF_RETURN_MAX   = 8.0f;
static constexpr float PARAM_BPF_RETURN_DEFAULT = 4.0f;
static constexpr float PARAM_SUB_GAIN_MAX     = 1.00f;
// PUNCH is the clean-lane fader. It never changes oscillator or dirty drive.

/*
 * CC wrote these directly and they are read per sample, so every message
 * stepped the gain - audible as a tick while turning. CC now writes *_target;
 * audio slews to it once per block. SUB and PUNCH are not listed: the kick
 * voice already slews them per sample (KICK_GAIN_SMOOTH_A).
 */
static volatile float param_line_gain_target    = 1.00f;
static volatile float param_mackie_gain_target  = 0.65f;
static volatile float param_tube_gain_target = 0.60f;
static volatile float param_bpf_return_target   = 4.00f;
static constexpr float PARAM_GAIN_SLEW = 0.06f;
// BPF MIX: about 10 ms (per sample of the block, so any block length). At
// the gain slew above it moved in under a millisecond: a held pad or the LFO
// bringing the bank in, or the knob going to 0, was a corner in the waveform
// at -60 dBFS.
static constexpr float PARAM_BPF_RETURN_SLEW = 0.002f;

/* Reverb control is normalized 0..1; dry remains at unity. */
static constexpr float REVERB_AMOUNT_MAX = 1.0f;

/* ============================================================
   MUSICAL MACKIE / TUBE CHARACTER
   ============================================================

   Body/attack splits into clean LPF and serial mid-boost/drive lanes.
   SUB boosts the clean body with a low shelf and never enters drive.
   A matched 240 Hz LR4 crossover separates clean body from dirty harmonics.
   Mackie runs EQ and nonlinear stages at 4x with anti-alias FIR filtering;
   the clean path compensates its fixed 24-sample conversion latency.
   Mixer1 -> kick FX / gate / reverb; mixer2 adds external FX, then gentle
   compression and linear output trim. Both outputs carry the mono mix.
   ============================================================ */

/*
 * These _HZ values describe the hardcoded one-pole coefficients inside each
 * model's Process(). They are documentation, not inputs — the coefficients
 * are literals at the filter sites. Keep both in step.
 *
 * Raised from 7000/5600 and 6500/5000: four poles between 5 and 7 kHz across
 * the two stages rolled off most of the harmonic content the overload was
 * generating, so the distortion read as dull and filtered no matter how hard
 * the models were driven.
 */
static constexpr float MACKIE_PRE_LP_HZ      = 12000.0f;
static constexpr float MACKIE_POST_LP_HZ     = 10000.0f;
static constexpr float MACKIE_INTERNAL_GAIN  = 7.40f;
/* +3 dB: 0.72 * 10^(3/20). Drive/character untouched, level only. */


/*
 * How much the K5 amount drives the model, rather than only fading its
 * output back in. Input gain spans 1x at zero to 1+RANGE at full.
 *
 * Without this the models always saturate by exactly the same fixed amount
 * and K5 is a level fader on a parallel return, so turning it up makes the
 * kick marginally louder instead of progressively dirtier. Every stage in
 * both models is SoftClip-bounded, so extra drive adds harmonics rather
 * than level and cannot run away.
 */
static constexpr float CHARACTER_AMOUNT_DRIVE_RANGE = 5.0f;

/* Smooth wet changes so CC movement never creates a control-rate edge. */
static constexpr float CHARACTER_AMOUNT_SMOOTH_MS = 18.0f;

/* ============================================================
   REAL-TIME CPU / TRANSIENT SAFETY
   ============================================================ */

/*
 * The previous build kept expensive Mackie/Tube processing alive even
 * at exactly 0% wet, and kept BOTH DJ SVFs evaluating tanf() every sample
 * while bypassed.
 *
 * With a 4-sample block this is unnecessary real-time pressure and can
 * present as a very short brittle / cymbal-like digital glitch when a
 * transient arrives.
 */
static constexpr float CHARACTER_HEAVY_PROCESS_EPSILON = 0.0005f;

/* The Tube's return loses DC and infrasonics only. It used to lose the
 * kick's fundamental as well (a notch on it, from the engine where the Tube
 * was added on top of a full-level clean kick). In the layered kick the
 * clean kick is at half level at full amount, so the notch left the Tube
 * with 3.5 dB less low end than the Mackie and the RAT. */
static constexpr float CHARACTER_RETURN_DC_POLE_A = 0.99738543f; /* ~20 Hz */
static constexpr float CHARACTER_FUNDAMENTAL_NOTCH_Q = 1.80f;
static constexpr float DIRTY_POST_GAIN_DRY = 0.90f;
static constexpr float DIRTY_POST_GAIN_WET = 0.74f;
static inline float HighPassFixedPole(float input, float pole_a, float& state)
{
    state = (1.0f - pole_a) * input + pole_a * state;
    return input - state;
}

/*
 * DJ-filter coefficients follow ~30 ms control smoothing. Updating the
 * expensive tanf() every sample is pointless; every 8 samples is far
 * faster than the audible control movement.
 */
static constexpr uint32_t DJ_FILTER_COEFF_UPDATE_SAMPLES = 8;


/*
 * Reverse bank-to-bank handoff.
 *
 * This is separate from reverse enable/disable fading. It specifically
 * smooths the instant a new captured hit becomes the new reverse source.
 */
static constexpr float REVERSE_BANK_HANDOFF_MS = 9.0f;



/* MIDI-clock fallback if no external clock has been received yet. */
static constexpr float DEFAULT_BPM = 180.0f;
static volatile float perf_quarter_note_ms =
    60000.0f / DEFAULT_BPM;

static uint32_t perf_clock_last_ms = 0;
static uint32_t perf_clock_pulse_count = 0;

static volatile bool perf_sixteenth_pending = false;
static volatile bool perf_quarter_pending = false;


/*
 * KICK-DESIGN ADVANCED PAGE.
 *
 * The LIVE instrument no longer needs these controls to make a good kick:
 *   MIDI Note     = settled/body pitch
 *   Note velocity / CC77 = bipolar tail-pitch excursion, neutral at 64
 *   KICK SHAPE    = sweep DEPTH + transient/harmonic character
 *
 * CC77 carries exact bipolar tail pitch (64 neutral); CC78 controls sweep
 * duration independently of both SHAPE and amplitude DECAY.
 */
static constexpr uint8_t CC_KICK_TAIL_PITCH = 77;
static constexpr uint8_t CC_KICK_SWEEP_TIME  = 78;

/* HARMONICS: phase-locked VCO waveshaping, latched per hit. */
static constexpr uint8_t CC_HARMONICS = 64; // protocol-compatible CC number

/* TMOD (Menu 1 pot 5) sets the resettable tail LFO rate. Velocity supplies
 * signed pitch depth; zero TMOD holds the selected note pitch static. BELLY sets the
 * earliest tail-gate start, with no action when the gate is off.
 */
static constexpr uint8_t CC_KICK_TAIL_MOD = 79;
static constexpr uint8_t CC_KICK_BELLY = 61;


/* ============================================================
   SIX PHYSICAL MACROS — MIDI CHANNEL 15
   ============================================================

   FIXED CONTROLLER PAIRS:

       KNOB 1   DYNAMIC DEDICATED FX CC:
                  STUT CC30 / LOOP CC31 / DELAY CC32
                  HPF CC33 / LPF CC34 / PUMP CC35
       BUTTON 1 CC100   FX UI PAGE / LONG RESET

       KNOB 2   CC21    TAIL / DECAY LENGTH
       BUTTON 2 CC101   REVERSE-BASS TOGGLE

       KNOB 3   CC22    TAIL DELAY
       BUTTON 3 CC102   TAIL-DELAY TOGGLE

       KNOB 4   CC23    CURRENT BPF LAYER FREQUENCY
       BUTTON 4 CC103   BPF LAYERS 0 -> 1 -> 2 -> 3 -> 0

       KNOB 5   CC24    MACKIE / TUBE WET
       BUTTON 5 CC104   MACKIE <-> TUBE MODEL

       KNOB 6   CC25    KICK SHAPE
       BUTTON 6 CC105   PUMP TOGGLE

   Button messages act only on the press (value >= 64).
   Release messages are ignored.

   FX knob pages remember their values, so effects continue operating
   in parallel after Button 1 moves the physical knob to another page.
   ============================================================ */

/*
 * SOLID K1 BANKING PROTOCOL
 * -------------------------
 *
 * The ONE physical K1 knob changes the CC NUMBER it sends according
 * to the Teensy's locally selected FX page.
 *
 * This removes shared bank state from the audio engine:
 *
 *     CHOP (legacy STUTTER address)  CC30
 *     LOOPER   CC31
 *     DELAY    CC32
 *     DJ HPF   CC33
 *     DJ LPF   CC34
 *     PUMP     CC35
 *
 * Therefore a DELAY message can never mutate CHOP state.
 *
 * CC20 banked routing is retained only as an optional legacy fallback
 * and is OFF by default.
 */
/*
 * SOLID, ADDRESSABLE CC PROTOCOL
 * -----------------------------
 *
 * Every stateful/virtual parameter has its OWN CC address.
 * No CC means "whatever page/model/layer the Seed thinks is selected".
 *
 * K1 FX pages:
 *   CC30 CHOP (legacy STUTTER address)
 *   CC31 LOOPER
 *   CC32 DELAY
 *   CC33 HPF
 *   CC34 LPF
 *   CC35 PUMP AMOUNT
 *
 * Remaining macros / state:
 *   CC40 DECAY
 *   CC41 REVERSE STATE          0=OFF, 127=ON
 *   CC42 AMP AHD HOLD           sweep time..one whole note
 *   CC43 FIXED TAIL GAP STATE   0=OFF, 127=ON; 32 ms gap
 *   CC44 BPF CENTRE             85 Hz..3.2 kHz
 *   CC45/46 legacy BPF centres  retained, not used by the raw path
 *   CC47 BPF SEND               absolute OFF / 1/3 / 2/3 / FULL
 *   CC48 MACKIE AMOUNT
 *   CC49 TUBE AMOUNT
 *   CC50 CHARACTER MODEL        0=MACKIE, 127=TUBE
 *   CC51 KICK SHAPE
 *   CC52 PUMP STATE             0=OFF, 127=ON
 *   CC77 TAIL PITCH             next hit: 0=-12 st, 64=0, 127=+12 st
 *   CC78 SWEEP TIME             absolute 4..120 ms macro; centre 58 ms
 *   CC64 HARMONICS             0=existing sine/body, 127=parabolic VCO enrichment
 *   CC79 TMOD RATE              0 static; 1..127 = .02..16 Hz
 *   CC61 BELLY                  64 = 1x punch window; 0 = 0.35x, 127 = 2x
 *
 * Note velocity is bipolar tail pitch; CC77 carries the full 0..127 range.
 *
 * CC100 is retained ONLY for the K1 UI/long-hold reset gesture.
 * Old CC20/21..25/101..105 are consumed and ignored, except the physical
 * K4/K5 compatibility CCs 23/24/103/104.
 */
static constexpr uint8_t CC_MACRO_FX_VALUE_LEGACY = 20;

static constexpr uint8_t CC_MACRO_FX_STUTTER       = 30;
static constexpr uint8_t CC_MACRO_FX_LOOPER        = 31;
static constexpr uint8_t CC_MACRO_FX_DELAY         = 32;
static constexpr uint8_t CC_MACRO_FX_HPF           = 33;
static constexpr uint8_t CC_MACRO_FX_LPF           = 34;
static constexpr uint8_t CC_MACRO_FX_PUMP          = 35;
/* Seventh K1 FX page: sidechain reverb amount. */
static constexpr uint8_t CC_MACRO_FX_REVERB        = 36;
static constexpr uint8_t CC_MACRO_FX_BITCRUSH      = 37;
static constexpr uint8_t CC_KICK_TEMP_MUTE = 60;
static constexpr uint8_t CC_KICK_TEMP_LEVEL = 66;
static constexpr uint8_t CC_KICK_PERFORMANCE_HPF = 62;
static constexpr uint8_t CC_KICK_TEMP_DECAY = 63;
static constexpr uint8_t CC_KICK_DUB_ECHO = 65;
// Pad 13: held BPF LFO, one triangle sweep per bar on the in-path BPF.
static constexpr uint8_t CC_KICK_BPF_LFO = 70;
static volatile float bitcrush_target = 0.f;
static constexpr uint8_t CC_EROSION_AMOUNT=38, CC_EROSION_FREQUENCY=39;
static volatile float erosion_amount=0.f, erosion_frequency=64.f/127.f;
// FX route bits 0..3 add kick: pump, reverb, bitcrush, erosion.
// Bit 4 disables external reverb (INT-only); other effects keep EXT enabled.
static volatile uint8_t fx_internal_routes=14;
static ExternalPitchFx external_pitch_fx;
static volatile float external_pitch_ratio=1.f;
static heldfx::Control held_fx_control;
static heldfx::KickBpfLfo kick_bpf_lfo;
// Zero-initialized SDRAM storage; no large initialized-data image in FLASH.
static heldfx::Engine DSY_SDRAM_BSS held_fx_engine;
static uint16_t fx_bar_reset_mask=0;
static ErosionFx erosion_fx, external_erosion_fx;
static float pump_internal_mix=0.f;

static constexpr uint8_t CC_DECAY_ABSOLUTE          = 40;
static constexpr uint8_t CC_REVERSE_STATE           = 41;
static constexpr uint8_t CC_TAIL_DELAY_ABSOLUTE     = 42;
static constexpr uint8_t CC_TAIL_DELAY_STATE        = 43;
static constexpr uint8_t CC_BPF_LAYER1_FREQUENCY    = 44;
static constexpr uint8_t CC_BPF_LAYER2_FREQUENCY    = 45;
static constexpr uint8_t CC_BPF_LAYER3_FREQUENCY    = 46;
static constexpr uint8_t CC_BPF_LAYER_COUNT         = 47;
static constexpr uint8_t CC_MACKIE_AMOUNT           = 48;
static constexpr uint8_t CC_TUBE_AMOUNT          = 49;
static constexpr uint8_t CC_RAT_AMOUNT           = 73;
static constexpr uint8_t CC_CHARACTER_MODEL         = 50;
static constexpr uint8_t CC_KICK_SHAPE_ABSOLUTE     = 51;
static constexpr uint8_t CC_PUMP_STATE              = 52;

/* Mix page: Teensy FUNCTION + MENU2. */
static constexpr uint8_t CC_MIX_LINE_GAIN           = 53;
static constexpr uint8_t CC_MIX_MACKIE_GAIN         = 54;
static constexpr uint8_t CC_MIX_TUBE_GAIN        = 55;
static constexpr uint8_t CC_BPF_RETURN_MIX          = 75; // BPF MIX (Menu 1 knob 2)
static constexpr uint8_t CC_MIX_SUB_GAIN            = 57;
static constexpr uint8_t CC_MIX_PUNCH_GAIN          = 58;
static constexpr uint8_t CC_MIX_EXT_KICK_MODE      = 59;
static constexpr uint8_t CC_KICK_TAIL_START        = 67;
static constexpr uint8_t CC_KICK_COMP_AMOUNT       = 68;
static constexpr uint8_t CC_KICK_COMP_ENABLE       = 69;
static constexpr uint8_t CC_KICK_CUTOFF_TIME       = 71;
static constexpr uint8_t CC_KICK_CUTOFF_ENABLE     = 72;

// EXT KICK is a volatile source switch. A short audio-rate fade prevents a
// discontinuity when the external signal replaces the synthesized voice.
static volatile bool external_kick_mode_target = false;
static float external_kick_mode_mix = 0.0f;
static constexpr float EXT_KICK_MODE_SMOOTH_A = 0.99791884f; // ~10 ms @48 kHz


static constexpr uint8_t CC_BUTTON_FX_NEXT          = 100;


/*
 * EMERGENCY REBOOT RAW BUTTON STATE
 * ---------------------------------
 *
 * Do NOT infer physical button holds from musical/UI CCs.
 *
 * The controller sends two dedicated raw physical-state CCs:
 *
 *     CC106 = B1 RAW
 *     CC107 = B3 RAW
 *
 * For both:
 *
 *     value 127 = physically DOWN
 *     value   0 = physically UP
 *
 * CC106/CC107 have NO musical or UI function.
 */
static constexpr uint8_t CC_EMERGENCY_BUTTON1_RAW = 106;
static constexpr uint8_t CC_EMERGENCY_BUTTON3_RAW = 107;

static constexpr uint32_t EMERGENCY_REBOOT_HOLD_MS = 1000;

static bool emergency_b1_down = false;
static bool emergency_b3_down = false;

static bool emergency_combo_timing = false;
static uint32_t emergency_combo_start_time = 0;

/* Legacy six-macro addresses; only the K4/K5 ones still act. */
static constexpr uint8_t CC_MACRO_DECAY_LEGACY          = 21;
static constexpr uint8_t CC_MACRO_TAIL_DELAY_LEGACY     = 22;
static constexpr uint8_t CC_MACRO_BPF_FREQUENCY_LEGACY  = 23;
static constexpr uint8_t CC_MACRO_CHARACTER_WET_LEGACY  = 24;
static constexpr uint8_t CC_MACRO_KICK_SHAPE_LEGACY     = 25;

static constexpr uint8_t CC_BUTTON_REVERSE_BASS_LEGACY  = 101;
static constexpr uint8_t CC_BUTTON_TAIL_DELAY_LEGACY    = 102;
static constexpr uint8_t CC_BUTTON_BPF_LAYERS_LEGACY    = 103;
static constexpr uint8_t CC_BUTTON_CHARACTER_LEGACY     = 104;
static constexpr uint8_t CC_BUTTON_PUMP_LEGACY          = 105;


/*
 * One remembered value for each FX page.
 * Moving away from a page does NOT bypass it.
 */
static volatile float macro_fx_value_stutter = 0.0f;
static volatile float macro_fx_value_looper = 0.0f;
static volatile float macro_fx_value_delay = 0.0f;
static volatile float macro_fx_value_hpf = 0.0f;
static volatile float macro_fx_value_lpf = 0.0f;
static volatile float macro_fx_value_pump = 0.0f;
static volatile bool kick_temp_mute_target = false;
static volatile bool kick_temp_level_target = false;
static volatile bool kick_dub_echo_target = false;
static volatile bool kick_bpf_lfo_target = false;
static float kick_temp_level_gain = 1.f;


/* ============================================================
   CLOCKED RANDOM STUTTER / LOOPER COMMAND MAILBOXES
   ============================================================

   Control/MIDI code writes ONE 32-bit command.
   The audio callback consumes it.

   action:
       0 = none
       1 = enable on next KICK trigger
       2 = disable on next KICK trigger
       3 = safety-disable immediately in audio thread

   bits 8..15 contain the random rate index for an ENABLE command.

   This avoids main-loop code ever resetting/starting a live audio
   processor halfway through a sample block.
   ============================================================ */

static constexpr uint32_t QUANT_FX_NONE = 0u;
static constexpr uint32_t QUANT_FX_ENABLE = 1u;
static constexpr uint32_t QUANT_FX_DISABLE = 2u;
static constexpr uint32_t QUANT_FX_FORCE_DISABLE = 3u;
static constexpr uint32_t QUANT_FX_RATE_CHANGE = 4u;

static volatile uint32_t stutter_quantized_command = QUANT_FX_NONE;
static volatile uint32_t looper_quantized_command = QUANT_FX_NONE;

/*
 * The two stutter instances take the same command but consume it at
 * different points: the kick's on its next kick boundary, the external
 * one on the next sixteenth, because the external lane must still chop
 * when no kick is playing. Separate mailboxes keep one from swallowing
 * the other's command; PostStutterCommand keeps them in step.
 */
static volatile uint32_t external_stutter_quantized_command = QUANT_FX_NONE;

static inline void PostStutterCommand(uint32_t command)
{
    stutter_quantized_command = command;
    external_stutter_quantized_command = command;
}



/*
 * Raised by the audio thread when the kick output stops being a finite
 * number. The recovery itself runs in the control loop: it clears the
 * 43200-sample loop capture, which is far too long to sit inside an audio
 * block.
 */
static volatile bool audio_panic_pending = false;


/* DECAY (CC40): the target is snapshotted when a new hit starts. */
static volatile float macro_decay_target = 0.50f;
static bool reverse_bass_enabled = false;


/*
 * REVERSE SWITCHING POLICY
 *
 * Both directions are committed on the next MIDI kick. The capture and
 * playback window therefore follows the sequencer clock and never changes
 * halfway through a hit.
 */
static constexpr bool ALLOW_REVERSE_ENABLE_MID_KICK = false;

static volatile bool reverse_enable_pending = false;
static volatile bool reverse_disable_pending = false;


/* CC42 controls AHD hold; CC43 toggles the fixed 32 ms tail gate. */
static volatile float macro_amp_hold = 0.0f;
static volatile float macro_tail_start = 64.0f / 127.0f;
static volatile float kick_comp_amount = 0.0f;
static volatile bool kick_comp_enabled = false;
static volatile float kick_cutoff_time = 64.0f / 127.0f;
static volatile bool kick_cutoff_enabled = false;
static bool tail_delay_enabled = false;

/*
 * Beat-quantized requests. The control loop records what was asked for and
 * the audio thread applies it on the next quarter-note pulse, so the tail
 * delay and the K1 reset land on the beat instead of wherever the button
 * happened to be pressed. -1 means nothing is waiting.
 */
static volatile int8_t tail_delay_pending_state = -1;
static volatile bool fx_reset_pending = false;


/* Active BPF layer count: 0=bypass, 1..3=the first one to three layers. */
static volatile uint8_t macro_bpf_layer_count = 0;
/*
 * Layer count LATCHED at Note-On, exactly as KICK SHAPE (CC51) already is.
 *
 * CC47 is a global continuously-applied parameter, but a kick sustains for
 * hundreds of ms. Per-step layer changes from the sequencer's fill
 * randomisation therefore landed while the PREVIOUS kick was still sounding
 * and re-filtered its body and tail. Latching means a CC only takes effect
 * from the next Note-On, so each hit keeps the count it was triggered with.
 */
static volatile uint8_t macro_bpf_layer_count_latched = 0;
static volatile float macro_bpf_target_hz[3] =
{
    231.033796623f,
    544.371585997f,
    1282.671314641f
};


/* Macro 5: character processor. */
static volatile float macro_character_wet = 0.0f;
/*
 * UI / requested character model.
 * Audio DSP owns its actual active model internally.
 */
static volatile uint8_t macro_character_model = 0; // 0=Mackie, 1=Tube, 2=RAT

/*
 * Main-loop MIDI code ONLY writes these request flags.
 * The audio callback consumes them and is the ONLY place allowed to
 * reset/switch Mackie/Tube DSP state.
 */
static volatile bool character_switch_pending = false;
static volatile uint8_t character_switch_target_model = 0;

/* Button-5 edge latch: repeated held CC values cannot retrigger switching. */
static bool character_button_down = false;


/*
 * KICK SHAPE (CC51): MASTER PUNCH CHARACTER.
 *
 * The front-panel relationship is intentionally drum-machine-like:
 *
 *   MIDI Note     = settled/body pitch
 *   PITCH/velocity= signed tail excursion; 64 neutral, extremes +/-12 semitones
 *   KICK SHAPE    = initial pitch sweep depth/time, attack and harmonics
 *
 * This mirrors the useful separation found on dedicated kick machines: base
 * pitch, pitch-envelope amount, and pitch-envelope time are different jobs.
 * SHAPE=0 is a bass tone: attack sweep depth and extra attack are zero.
 * SHAPE rises through round/909/Jomox/hardcore into the long laser region.
 */
static volatile float macro_kick_shape = 0.50f;

/*
 * Optional advanced trims. 0.55 is neutral. They are deliberately narrow so
 * entering this page is never required just to get a good kick.
 */
static volatile float kick_sweep_time  = 64.f / 127.f;

/* HARMONICS (CC64): 0 preserves the existing sine/body waveform. */
static volatile float macro_harmonics = 0.0f;

/* TMOD (CC79) rate defaults off; BELLY (CC61) defaults to 64. */
static volatile uint8_t kick_tail_mod_cc = 0; // CC79 rate; zero = no modulation
static volatile uint8_t kick_tail_pitch_cc = 64;
static volatile bool kick_tail_pitch_pending = false;
static volatile uint8_t kick_belly_cc = 64;
// Optional high-passed progression voice, configured by the sequencer before
// each MIDI-15 trigger. Values 0..100 are reserved for this layer protocol.
static volatile uint8_t kick_overlay_mode = 0;
static volatile uint8_t kick_overlay_note = 33;
static volatile uint8_t kick_overlay_decay = 64;
static volatile uint8_t kick_overlay_shape = 64;
static volatile uint8_t kick_overlay_sweep = 64;


/*
 * Button 6 is a dedicated pump performance toggle.
 * Pump depth/recovery is edited from the PUMP page of Macro 1.
 */
static bool macro_pump_enabled = false;


/* Physical controller K4 button edge latch (K4/K5 compatibility CCs). */
static bool legacy_bpf_button_down = false;


/*
 * K1 button:
 * short press = next FX page
 * hold >= 500 ms = clear every K1 FX except pumping.
 */
static bool macro_fx_button_down = false;
static bool macro_fx_long_press_fired = false;
static uint32_t macro_fx_button_down_time = 0;
static constexpr uint32_t MACRO_FX_LONG_PRESS_MS = 500;


/*
 * K5 stores separate positions for the two models.
 */
static volatile float macro_mackie_amount = 0.0f;
static volatile float macro_tube_amount = 0.0f;
static volatile float macro_rat_amount = 0.0f;



/* ============================================================
   ADDED SMALL UTILITIES
   ============================================================ */

static inline float ClampAdded(
    float x,
    float lo,
    float hi)
{
    if(x < lo)
        return lo;

    if(x > hi)
        return hi;

    return x;
}


static inline float Clamp01Added(float x)
{
    return
        ClampAdded(
            x,
            0.0f,
            1.0f
        );
}


static inline float SmoothstepAdded(float x)
{
    x =
        Clamp01Added(
            x
        );

    return
        x *
        x *
        (
            3.0f -
            2.0f *
            x
        );
}


/* ============================================================
   MUSICAL MACRO MAPPINGS
   ============================================================ */

/* DECAY is the post-impact T30. CC126 reaches a 16-beat tail; CC127 holds
 * indefinitely until the live control is moved back below maximum. */
static float MacroDecaySeconds(float x)
{
    x = Clamp01Added(x);
    if(x>=0.99999f)return INFINITY;
    const float max_seconds=960.0f/fmaxf(20.0f,60000.0f/fmaxf(1.0f,perf_quarter_note_ms));
    return 0.040f * powf(max_seconds/0.040f,x);
}


/*
 * SWEEP (CC78) pitch duration also used by the external pump timing.
 * Keep this numerically matched to KickSweepTimeMs() below so external
 * sidechain movement follows the audible kick anatomy.
 */
static float KickSweepTimeMs(float shape);
static float MacroKickSweepSeconds(float x)
{
    return KickSweepTimeMs(x) * .001f;
}
/*
 * Macro 4 — musical logarithmic BPF centre.
 */
/*
 * Band span, shared by the frequency map and the Q law so the two cannot
 * drift apart. Extended down from 140 to 115 and now to 85 Hz, which is low
 * enough to sit on the fundamental rather than above it.
 */
static constexpr float MACRO_BPF_LOW_HZ = 85.0f;
static constexpr float MACRO_BPF_HIGH_HZ = 3200.0f;

static float MacroBpfFrequencyHz(float x)
{
    x = Clamp01Added(x);

    return
        MACRO_BPF_LOW_HZ *
        powf(
            MACRO_BPF_HIGH_HZ /
            MACRO_BPF_LOW_HZ,
            x
        );
}


/* MIDI */

static constexpr uint8_t MIDI_CHANNEL_KICK = 14; // MIDI ch 15


/* ============================================================
   MIDI STATE
   ============================================================ */

static bool midi_running = false;

static uint8_t midi_running_status = 0;
static uint8_t midi_data[2];
static uint8_t midi_data_count = 0;

static uint8_t last_velocity = 64;
static volatile bool note_gate = false;
static uint8_t active_kick_note = 255;
static uint8_t kick_note_holds[128] = {};
static volatile bool kick_temp_decay_active = false;


/* ============================================================
   MIDI → AUDIO EVENTS
   ============================================================ */

static volatile bool kick_trigger_pending = false;
// Teensy stages a complete next-hit packet in CC 110..114 and commits it with
// CC 115. The MIDI note is then only a trigger edge; pitch and synthesis state
// are captured here and consumed together by the audio callback.
static volatile uint8_t kick_preset_stage[5] = {33,64,64,64,64};
static volatile uint8_t kick_preset_next[5]  = {33,64,64,64,64};
static volatile bool kick_preset_next_valid = true; // safe default before first packet
static volatile uint8_t kick_pending_preset[5] = {33,64,64,64,64};
static volatile bool kick_pending_preset_valid = false;


/* ============================================================
   KICK PARAMETERS
   ============================================================ */

/*
 * MIDI note controls this.
 */
static volatile float kick_frequency = 52.0f;

/*
 * MIDI NOTE = settled/body pitch.
 *
 * The old v3 fixed-drum mode disabled an important performance dimension.
 * This is ON again by default.  The note selects only the frequency the kick
 * settles to; it does NOT alter DECAY, Tail Delay, character amount, or the
 * deterministic phase reset.
 *
 * 30..120 Hz is intentionally wider than the 45..70 Hz "sweet spot": it lets
 * the instrument move from deep sub kicks to short high/tom/laser material
 * without allowing an accidental note to put the sustained body at hundreds
 * of hertz.
 *
 * Body amplitude, sweep compensation and body waveshape are note-invariant.
 * Adjacent MIDI notes therefore leave the digital gain structure essentially
 * unchanged. The final 15 Hz housekeeping filter is nearly flat above 30 Hz.
 *
 * The PA still needs its cabinet-specific protection HPF.
 */
static constexpr bool KICK_USE_MIDI_NOTE_FOR_TUNING = true;
static constexpr float KICK_FIXED_FREQUENCY_HZ = 52.0f;
static constexpr float KICK_CHROMATIC_MIN_HZ = 30.0f;
static constexpr float KICK_CHROMATIC_MAX_HZ = 120.0f;


/* ============================================================
   FREQUENCY UTILITIES
   ============================================================ */

static float MidiNoteToFrequency(uint8_t note)
{
    float semitones =
        static_cast<float>(note) - 69.0f;

    return 440.0f *
           powf(
               2.0f,
               semitones / 12.0f
           );
}


/* ============================================================
   CLICK ABLATION SWITCHES
   ============================================================

   Each isolates one suspect for the remaining kick click. Defaults are the
   normal instrument; flip one, rebuild, listen.

   KICK_DAC_KEEPALIVE
       Adds a constant 2^-20 (about -120 dBFS, inaudible, AC-coupled away)
       to the kick output so the codec never sees exact digital silence.
       The sub now ends at exact zero between hits; a codec that mutes on
       zero input pops every time it wakes, at any level, which matches a
       click that appears the moment SUB leaves 0 %.

   KICK_BYPASS_WET
       Skips Mackie/Tube, BPF, dirty-bus manager and the wet HPF, so
       they are not even computed.

   KICK_BYPASS_POST
       Sends the dry voice straight to line gain and the output ceiling,
       skipping reverse, performance FX, headroom and
       reverb. With this and KICK_BYPASS_WET, Out 1 is the bare sine.
   ============================================================ */

static constexpr bool KICK_DAC_KEEPALIVE = false;
static constexpr bool KICK_BYPASS_WET = false;
static constexpr bool KICK_BYPASS_POST = false;

static constexpr float KICK_DAC_KEEPALIVE_OFFSET = 1.0f / 1048576.0f;


static inline float SoftClip(float x)
{
    /*
     * Fast, smooth saturation.
     */
    return x /
           (1.0f + fabsf(x));
}



/* ============================================================
   PERFORMANCE PITCH / SHAPE MAPPINGS
   ============================================================ */

// Velocity is a bipolar tail-pitch control. Square-law depth gives fine
// microtonal steps near 64, reaching exactly -/+12 semitones at 0/127.
static float TailPitchSemitones(uint8_t value)
{
    float x = value <= 64 ? (float(value)-64.f)/64.f : (float(value)-64.f)/63.f;
    return 12.f * x * fabsf(x);
}
static inline float TailPitchRatio(float semitones)
{
    // Fifth-order exp approximation keeps per-sample pitch modulation cheap;
    // its error stays below about 0.02% across the full +/-12-semitone range.
    const float x = semitones * 0.057762265f;
    return 1.0f + x * (1.0f + x * (0.5f + x * (0.16666667f +
           x * (0.04166667f + x * 0.00833333f))));
}
static float TailModHz(uint8_t value)
{
    if(value == 0) return 0.f;
    // Start near DC so the first few knob values introduce a slow, gentle
    // wobble instead of jumping from static pitch to an audible fast LFO.
    const float x = float(value - 1) / 126.f;
    return .02f * powf(800.f, x * x); // .02..16 Hz
}
static float OutputGainFromCC(uint8_t value)
{
    const float db = value <= 64
        ? -15.0f * (64.0f - value) / 64.0f
        :  21.0f * (value - 64.0f) / 63.0f;
    return powf(10.0f, db / 20.0f);
}
static float ShapeStartRatio(float shape)
{
    float x = Clamp01Added(shape);
    /* Keep the measured 909 sweep at the centre, add finer control near a
     * steady bass note, and reserve the top end for laser-range excursions. */
    float semitones = x <= .5f ? 25.5f * powf(x * 2.f, 1.8f)
        : 25.5f + 22.5f * SmoothstepAdded((x-.5f)*2.f);
    return powf(2.f, semitones/12.f);
}
// The center is the useful 50..65 ms 909-like zone; the ends retain short
// laser and long falling-kick settings with finer control around the center.
static float KickSweepTimeMs(float x)
{
    x = Clamp01Added(x);
    if(x <= .25f)
        return 4.f * powf(5.f, x * 4.f); // 4..20 ms
    if(x <= .5f)
        return 20.f * powf(2.9f, (x - .25f) * 4.f); // 20..58 ms
    return 58.f * powf(120.f / 58.f, (x - .5f) * 2.f); // 58..120 ms
}

/* BELLY: scale on the punch window's times. 64 = 1x. */
static float KickBellyScale(uint8_t cc)
{
    if(cc <= 64)
        return 0.35f + 0.65f * static_cast<float>(cc) / 64.0f;

    return 1.0f + static_cast<float>(cc - 64) / 63.0f;
}


/*
 * Sweep-level compensation. A high-frequency start needs headroom, while the
 * settled LF body should be allowed to become the loudest/weightiest part of
 * the kick. This solves the previous "punch loud, sub weak" balance without
 * simply slamming the final limiter.
 */
static float SweepAmplitudeCompensation(float instantaneous_ratio)
{
    instantaneous_ratio = fmaxf(1.0f, instantaneous_ratio);

    float g = 1.0f / sqrtf(1.0f + 0.18f * (instantaneous_ratio - 1.0f));
    return ClampAdded(g, 0.52f, 1.0f);
}


/*
 * Jomox/909-family clean body waveshape.
 *
 * The oscillator remains ONE phase-coherent body oscillator.  Shape moves it
 * continuously from a sine toward a rounded/parabolic drum waveform rather
 * than layering independent harmonic oscillators.
 *
 * The parabolic transform is:
 *     sign(s) * (2|s| - |s|^2)
 *
 * A tiny zero-mean even component is then allowed at harder Shape values.
 * Most importantly, the normalization below preserves the FUNDAMENTAL
 * coefficient, not the waveform peak.  Turning Shape therefore adds body
 * character without making the 50-ish-Hz authority disappear.
 */
static float DrumBodyFundamentalNorm(float morph)
{
    return 1.0f / (1.0f + 0.151173637f * Clamp01Added(morph));
}

static float DrumBodyWaveshape(float sine_sample,
                               float morph,
                               float asymmetry,
                               float fundamental_norm)
{
    morph = Clamp01Added(morph);
    asymmetry = ClampAdded(asymmetry, 0.0f, 0.08f);

    float a = fabsf(sine_sample);
    float parabolic =
        (sine_sample >= 0.0f ? 1.0f : -1.0f) *
        (2.0f * a - a * a);

    float y =
        sine_sample +
        morph * (parabolic - sine_sample);

    /*
     * sin^2 - 1/2 is zero-mean and contributes a controlled 2nd harmonic
     * without a DC step.
     */
    y +=
        asymmetry *
        (sine_sample * sine_sample - 0.5f);

    /*
     * Fundamental coefficient of the parabolic waveform is ~1.151173637.
     * Divide by the interpolated coefficient so f0 stays almost invariant
     * through the entire Shape macro (DrumBodyFundamentalNorm, per hit).
     */
    return y * fundamental_norm;
}


/* ============================================================
   KICK GENERATOR: ONE SWEPT BODY
   ============================================================
   A resettable oscillator supplies the attack and settled note. HARMONICS is
   phase-derived; SUB is a clean low shelf downstream, not another oscillator.
   The original pulse/noise attack and raised-cosine onset are retained.
 */
static constexpr float KICK_GAIN_SMOOTH_A = 0.00208117f;
static constexpr float KICK_BODY_INTERNAL_LEVEL = 0.55f;
static constexpr float KICK_MIN_AUDIO_ENV = 0.00001f;
static constexpr float KICK_DECAY_COEFF_SMOOTH = 0.0025f;
static constexpr float RAW_909_SOURCE_SMOOTH_A = 0.004158f; // 5 ms source switch
static constexpr float RAW_909_BODY_HOLD_MS = 100.0f;
// TMOD's pitch LFO starts here, never inside the sweep/impact section.
static constexpr uint32_t RAW_909_TMOD_START_SAMPLES = 4800; // 100 ms
static constexpr float RAW_909_ATTACK_HARMONIC_COEFF = 0.9965338f; // 6 ms
static constexpr uint32_t RAW_909_RETRIGGER_SAMPLES = 240; // 5 ms two-voice handoff
// 1 ms: the outgoing hit is gone before the new strike's first peak. At 2 ms
// the two still overlapped there, so a retriggered hit peaked up to 1.36x a
// fresh one (full square, 16ths at 185 BPM) and ducked the output limiter.
static constexpr uint32_t RAW_909_TAIL_RELEASE_SAMPLES = 48;

static inline float Decay60Coefficient(float seconds)
{
    return expf(-6.907755f / (fmaxf(seconds, 0.0001f) * SAMPLE_RATE));
}
static inline float BodyDecayCoefficient(float seconds)
{
    return expf(-3.453877639f / (fmaxf(seconds, 0.0001f) * SAMPLE_RATE));
}
/* Pads 4 and 12 (CC63): each new hit ends at the back-menu PUNCH END (CC67,
 * the tail gate's 40..150 ms map) whatever DECAY is set to, including the
 * infinite hold. The strike keeps full level for the first 40% of PUNCH END,
 * then one smooth exponential fall reaches -30 dB (re the hit's peak) at
 * PUNCH END. */
static constexpr float KICK_PUNCH_HOLD_FRACTION = 0.4f;
// The body falls 30 dB over 64% of PUNCH END (it reaches -30 dB at 1.04x);
// the strike peaks 1-3 dB above the body, so -30 dB below that peak lands
// on PUNCH END (measured -3..+3% over SHAPE, DECAY and PUNCH END).
static constexpr float KICK_PUNCH_FALL_FRACTION = 0.64f;
static inline float KickPunchEndMs(float tail_start)
{
    return 40.0f + Clamp01Added(tail_start) * 110.0f;
}
// 0 when no override is held; read once per hit, so a ringing hit keeps it.
static inline float KickPunchEndSeconds()
{
    return kick_temp_decay_active ? KickPunchEndMs(macro_tail_start) * .001f : 0.0f;
}
static inline float RaisedCosine01(float t)
{
    return 0.5f - 0.5f * cosf(Clamp01Added(t) * PI);
}
// The settled value, so finished ramps skip the cosine bit-identically.
static const float RAISED_COSINE_END = RaisedCosine01(1.0f);
static inline uint32_t MsToSamples(float ms)
{
    return static_cast<uint32_t>(fmaxf(ms, 0.0f) * .001f * SAMPLE_RATE);
}
/*
 * Band-limited step for WAVE's saw and square edges. The integral of a
 * Kaiser-windowed sinc (cutoff 0.40 fs, beta 9, 8 samples each side) minus
 * the ideal step: added around each edge it removes the aliasing of the
 * trivial waveform (measured below -69 dB for a steady 55..117 Hz tone, and
 * the sweep can start four octaves up). The voice delays its output by
 * KICK_VOICE_LATENCY_SAMPLES so both sides of an edge can be corrected.
 * Filled by a constructor at start-up, so the table lives in .bss, not FLASH.
 */
static constexpr int KICK_BLEP_HALF = 8;
static constexpr int KICK_BLEP_LINE = 2 * KICK_BLEP_HALF; // power of two
static constexpr int KICK_BLEP_OVERSAMPLE = 64;
static constexpr uint32_t KICK_VOICE_LATENCY_SAMPLES = KICK_BLEP_HALF - 1;
struct KickBlepTable
{
    float integral[2 * KICK_BLEP_HALF * KICK_BLEP_OVERSAMPLE + 2];
    KickBlepTable()
    {
        const int n = 2 * KICK_BLEP_HALF * KICK_BLEP_OVERSAMPLE;
        constexpr int sub = 4;
        const double cutoff = 0.40, beta = 9.0;
        auto bessel0 = [](double x) {
            double sum = 1.0, term = 1.0;
            for(int k = 1; k < 32; ++k)
            {
                term *= (x / (2.0 * k)) * (x / (2.0 * k));
                sum += term;
            }
            return sum;
        };
        auto kernel = [&](double x) {
            const double r = x / KICK_BLEP_HALF;
            const double window = bessel0(beta * sqrt(fmax(0.0, 1.0 - r * r))) / bessel0(beta);
            const double sinc = fabs(x) < 1e-12 ? 2.0 * cutoff
                : sinf(static_cast<float>(2.0 * 3.141592653589793 * cutoff * x)) /
                      (3.141592653589793 * x); // sinf: no double libm in FLASH
            return sinc * window;
        };
        double acc = 0.0;
        integral[0] = 0.0f;
        for(int i = 0; i < n; ++i)
        {
            for(int s = 0; s < sub; ++s)
                acc += kernel(-KICK_BLEP_HALF +
                              (i + (s + 0.5) / sub) / KICK_BLEP_OVERSAMPLE);
            integral[i + 1] = static_cast<float>(acc);
        }
        for(int i = 1; i <= n; ++i) integral[i] = static_cast<float>(integral[i] / acc);
        integral[n] = integral[n + 1] = 1.0f;
    }
    // Residual of a unit upward step, x samples after the edge (|x| < 8).
    float Residual(float x) const
    {
        const float u = (x + KICK_BLEP_HALF) * KICK_BLEP_OVERSAMPLE;
        if(u <= 0.0f) return 0.0f;
        int i = static_cast<int>(u);
        if(i >= 2 * KICK_BLEP_HALF * KICK_BLEP_OVERSAMPLE) return 0.0f;
        const float frac = u - static_cast<float>(i);
        const float c = integral[i] + (integral[i + 1] - integral[i]) * frac;
        return x >= 0.0f ? c - 1.0f : c;
    }
};
static KickBlepTable kick_blep_table;

struct KickVoiceOut
{
    float punch = 0.0f;
    float gate = 1.0f; // retained for the bypassed legacy path below
};

struct KickVoice
{
    bool active = false;
    bool sustained = false;
    bool infinite_sustain = false;
    float punch_end_seconds = 0.0f; // pads 4/12 override, latched per hit
    uint32_t punch_hold_samples = 0;
    uint8_t decay_control = 255;
    uint16_t decay_bpm = 0;
    uint32_t age = 0;
    float phase = 0.5f; // deterministic negative-going zero crossing
    // The accumulator itself is double: a float one rounds each step by up
    // to 3e-8 cycles, a ~2e-5 (0.03 cent) pitch jitter that moves with the
    // phase and the sweep. `phase` is its float copy for the waveform.
    double phase_exact = 0.5;
    float base_hz = KICK_FIXED_FREQUENCY_HZ;
    float instantaneous_hz = KICK_FIXED_FREQUENCY_HZ;
    float sweep_peak_ratio = 1.0f, sweep_depth = 0.0f;
    float punch_aggression = 0.0f;
    float sweep_decay_coeff = 1.0f, sweep_tail = 1.0f;
    float sweep_step_scale = 1.0f; // tau * (1 - coeff): exact per-sample integral
    float attack_harmonic_env = 1.0f;
    float character = 1.0f;   // per-hit SHAPE character, latched at the trigger
    float wave_amount = 0.0f; // WAVE 0..1, latched at the trigger
    float cycles = 0.0f;      // oscillator cycles since the trigger
    float sustain_hz = KICK_FIXED_FREQUENCY_HZ;
    float tail_pitch_semitones = 0.0f, tail_lfo_phase = 0.0f;
    float tail_lfo_increment = 0.0f;
    uint32_t tail_glide_samples = 1;
    uint32_t body_hold_samples = 1;
    float body_env = 0.0f, decay_coeff = 1.0f, decay_coeff_target = 1.0f;
    float last_output = 0.0f;
    uint32_t onset_samples = RAW_909_RETRIGGER_SAMPLES; // legacy bridge compatibility
    // Output delay line: band-limited saw/square edges are corrected on both
    // sides, so the voice sounds KICK_VOICE_LATENCY_SAMPLES after its trigger.
    float blep_line[KICK_BLEP_LINE] = {};
    uint8_t blep_pos = 0;

    void ClearOutputLine()
    {
        for(float& x : blep_line) x = 0.0f;
        blep_pos = 0;
    }

    void Reset() { *this = KickVoice(); }
    void SetDecay(float seconds, bool infinite=false)
    {
        infinite_sustain = infinite;
        decay_coeff_target = infinite_sustain ? 1.0f : BodyDecayCoefficient(ClampAdded(seconds, .0212f, 16.0f));
        if(!active) decay_coeff = decay_coeff_target;
    }
    void Trigger(float frequency, float kick_shape, float sweep_time_control,
                 float decay_seconds, uint8_t tune, uint8_t tmod, float wave)
    {
        const bool was_active = active;
        const float old_phase = phase;
        const double old_phase_exact = phase_exact;
        const float old_hz = instantaneous_hz;
        const float old_env = body_env;
        const float old_wave = wave_amount;
        punch_end_seconds = KickPunchEndSeconds();
        punch_hold_samples = MsToSamples(punch_end_seconds * 1000.0f * KICK_PUNCH_HOLD_FRACTION);
        decay_control = 255;
        decay_bpm = 0;
        const float shape_character = SmoothstepAdded(Clamp01Added(kick_shape) * 5.0f);
        active = true;
        age = 0;
        base_hz = ClampAdded(frequency, KICK_CHROMATIC_MIN_HZ, KICK_CHROMATIC_MAX_HZ);
        character = shape_character;
        punch_aggression = sqrtf(Clamp01Added(kick_shape));
        if(kick_shape <= 0.000001f)
        {
            // Shape zero is legato bass: carry oscillator phase, glide note
            // changes, and preserve the decay state. Only DECAY=127 holds the
            // level while MIDI gate is on; matching note-off releases smoothly.
            // The bass is a plain sine: a WAVE layer carried over from a kick
            // still sounding fades out in Process() instead of stepping.
            sustained = true;
            phase = was_active ? old_phase : 0.5f;
            phase_exact = was_active ? old_phase_exact : 0.5;
            sustain_hz = was_active ? old_hz : base_hz;
            instantaneous_hz = sustain_hz;
            wave_amount = was_active ? old_wave : 0.0f;
            if(!was_active) ClearOutputLine();
            body_env = was_active ? old_env : 1.0f;
            infinite_sustain = punch_end_seconds <= 0.0f && macro_decay_target >= 0.99999f;
            decay_coeff_target = decay_coeff = infinite_sustain ? 1.0f : BodyDecayCoefficient(ClampAdded(decay_seconds,.0212f,16.0f));
            sweep_peak_ratio = sweep_tail = 1.0f;
            sweep_depth = 0.0f;
            tail_pitch_semitones = 0.0f;
            tail_lfo_increment = 0.0f;
            tail_glide_samples = 1;
            attack_harmonic_env = 0.0f;
            return;
        }
        // Every hit starts from the same state: phase at the negative-going
        // zero crossing, an empty output line, and the pitch, WAVE and punch
        // layers set from this trigger's controls only. Nothing slews in from
        // the previous hit.
        sustained = false;
        phase = 0.5f;
        phase_exact = 0.5;
        cycles = 0.0f;
        ClearOutputLine();
        sweep_peak_ratio = ShapeStartRatio(kick_shape);
        sweep_depth = sweep_peak_ratio - 1.0f;

        /* 909 pitch drop: one exponential from the trigger sample, linear in
         * frequency, settling on the note (no rise first):
         *     f(t) = note * (1 + (R - 1) * exp(-t / tau))
         * R from SHAPE, tau = 0.40 * SWEEP time (kickdaisy::sweepTauMs):
         * 1.6 ms at SWEEP 0, 23.2 ms at the centre (58 ms), 48 ms at max. */
        float sweep_ms = KickSweepTimeMs(sweep_time_control);
        float tau_ms = kickdaisy::sweepTauMs(sweep_ms);
        const float tau_samples = tau_ms * .001f * SAMPLE_RATE;
        sweep_decay_coeff = expf(-1.0f / tau_samples);
        // Each sample advances the phase by the exact integral of f(t) over
        // that sample, so the waveform's pitch is the curve above with no
        // half-sample lag, however fast the drop.
        sweep_step_scale = tau_samples * (1.0f - sweep_decay_coeff);
        sweep_tail = 1.0f;
        attack_harmonic_env = shape_character;
        wave_amount = Clamp01Added(wave);
        tail_pitch_semitones = TailPitchSemitones(tune) * shape_character;
        tail_lfo_phase = 0.0f;
        tail_lfo_increment = TailModHz(tmod) / SAMPLE_RATE;
        body_hold_samples = MsToSamples(RAW_909_BODY_HOLD_MS);
        tail_glide_samples = MsToSamples(fmaxf(80.0f, sweep_ms));
        if(tail_glide_samples < 1) tail_glide_samples = 1;

        body_env = 1.0f;
        SetDecay(decay_seconds);
        decay_coeff = decay_coeff_target;
    }
    // WAVE layer gain against cycles since the trigger: zero through the
    // first half cycle (to the first upward zero crossing), full one cycle on.
    static float WaveEntry(float c)
    {
        return c <= 0.5f ? 0.0f : c >= 1.5f ? 1.0f : SmoothstepAdded(c - 0.5f);
    }
    // A step of `height` between this sample and the next, `fraction` of the
    // way there: correct the 16 line samples around it with the BLEP residual.
    void AddEdge(float height, float fraction)
    {
        constexpr int line_mask = KICK_BLEP_LINE - 1;
        const float first = -static_cast<float>(KICK_VOICE_LATENCY_SAMPLES) - fraction;
        for(int j = 0; j < KICK_BLEP_LINE; ++j)
            blep_line[(blep_pos + j) & line_mask] +=
                height * kick_blep_table.Residual(first + static_cast<float>(j));
    }
    void Process(KickVoiceOut& o)
    {
        if(!active) return;
        const float decay_value=Clamp01Added(macro_decay_target);
        const uint8_t decay_cc=static_cast<uint8_t>(decay_value*127.f+0.5f);
        const uint16_t current_bpm=static_cast<uint16_t>(60000.0f/fmaxf(1.0f,perf_quarter_note_ms)+0.5f);
        // A PUNCH END hit ignores the live DECAY knob for its whole life.
        if(punch_end_seconds<=0.0f && (decay_cc!=decay_control || current_bpm!=decay_bpm)){
            decay_control=decay_cc;decay_bpm=current_bpm;
            const float normalized=float(decay_cc)/127.f;
            const float seconds=MacroDecaySeconds(normalized);
            SetDecay(seconds,normalized>=.99999f);
        }
        decay_coeff += (decay_coeff_target-decay_coeff) * KICK_DECAY_COEFF_SMOOTH;
        if(sustained && wave_amount > 0.0f)
        {
            // Legato bass is a sine; a carried-over WAVE layer fades out in ~20 ms.
            wave_amount -= wave_amount * 0.00104112f;
            if(wave_amount < 0.000001f) wave_amount = 0.0f;
        }

        // Pitch: the latched exponential from the trigger sample (see Trigger).
        const float ratio = sustained ? 1.0f : 1.0f + sweep_depth * sweep_tail;
        if(sustained)
            sustain_hz += (base_hz-sustain_hz) * 0.000694203f; // ~30 ms note glide
        float tail_pitch = 0.0f;
        if(!sustained && age >= RAW_909_TMOD_START_SAMPLES)
        {
            if(tail_lfo_increment > 0.0f)
            {
                const float p = tail_lfo_phase;
                const float tri = p < 0.25f ? 4.0f*p
                    : p < 0.75f ? 2.0f-4.0f*p : 4.0f*p-4.0f;
                tail_pitch = tail_pitch_semitones * tri;
                tail_lfo_phase += tail_lfo_increment;
                tail_lfo_phase -= floorf(tail_lfo_phase);
            }
        }
        const float tail_ratio = TailPitchRatio(tail_pitch);
        float frequency = sustained
            ? sustain_hz
            : base_hz * ratio * tail_ratio;
        instantaneous_hz = frequency;
        if(!sustained && sweep_tail > 0.0f)
            frequency = base_hz * (1.0f + sweep_depth * sweep_tail * sweep_step_scale) * tail_ratio;

        /* One phase accumulator drives everything below. sin(2..7 theta) come
         * from one sine/cosine pair: sin((m+1)t) = 2cos(t)sin(mt) - sin((m-1)t). */
        const float theta = phase * TWO_PI;
        const float s1 = sinf(theta), c2 = 2.0f * cosf(theta);
        const float s2 = c2 * s1;
        const float s3 = c2 * s2 - s1;
        float waveform = s1;
        /* Punch: the reference's strike is a short, phase-locked 3rd/5th/7th
         * harmonic shoulder (6 ms), scaled by SHAPE's character. It decays
         * from the same value on every hit. */
        if(attack_harmonic_env >= 0.0001f)
        {
            const float s4 = c2 * s3 - s2;
            const float s5 = c2 * s4 - s3;
            const float s6 = c2 * s5 - s4;
            const float s7 = c2 * s6 - s5;
            waveform += character * attack_harmonic_env *
                (-0.30f * s3 + 0.22f * s5 - 0.05f * s7);
        }
        attack_harmonic_env *= RAW_909_ATTACK_HARMONIC_COEFF;
        if(!sustained && age>=MsToSamples(20.f) && age<=MsToSamples(100.f)){
            const float t=float(age-MsToSamples(20.f))/float(MsToSamples(80.f));
            const float bump=t<.25f?SmoothstepAdded(t/.25f)
                :1.f-SmoothstepAdded((t-.25f)/.75f);
            // SHAPE also adds a time-limited second/third harmonic hammer.
            // At a 30..80 Hz body pitch these land across roughly 60..240 Hz,
            // while the fundamental/sub level stays unchanged.
            const float drive=punch_aggression*bump;
            waveform+=drive*(.24f*s2-.13f*s3);
        }
        /* WAVE: the same oscillator morphs sine -> saw -> square. The layer
         * is (shape - sine): it holds no fundamental, so the sub is identical
         * at every WAVE setting. The strike's first half cycle (the drop's
         * deepest trough) is always the plain sine and shoulder, so WAVE can
         * never blunt the transient; the layer then enters at the first
         * upward zero crossing and fades in over one cycle, so it never
         * starts on a step. Its edges are band-limited with kick_blep_table. */
        const float increment = frequency / SAMPLE_RATE;
        const float level = body_env * KICK_BODY_INTERNAL_LEVEL;
        float edge_wrap = 0.0f, edge_half = 0.0f;
        if(wave_amount > 0.0f)
        {
            const kickdaisy::WaveMix mix = kickdaisy::waveMix(wave_amount);
            const float gain = sustained ? 1.0f : WaveEntry(cycles);
            if(gain > 0.0f)
                waveform += gain * (
                    mix.saw * (kickdaisy::sawNaive(phase) - s1) +
                    mix.square * (kickdaisy::squareNaive(phase) - s1));
            // Step heights of the layer at the edge itself (its gain there).
            const float wrap_gain = sustained ? 1.0f : WaveEntry(cycles + (1.0f - phase));
            const float half_gain = sustained ? 1.0f : WaveEntry(cycles + (0.5f - phase));
            edge_wrap = level * wrap_gain * (mix.saw * PI + mix.square * (0.5f * PI));
            edge_half = -level * half_gain * mix.square * (0.5f * PI);
        }
        float sample = waveform * level;

        // Output line: slot (blep_pos + j) holds sample (age - LATENCY + j).
        constexpr int line_mask = KICK_BLEP_LINE - 1;
        blep_line[(blep_pos + KICK_VOICE_LATENCY_SAMPLES) & line_mask] += sample;
        const double next_phase = phase_exact + static_cast<double>(increment);
        if(edge_wrap != 0.0f && next_phase >= 1.0)
            AddEdge(edge_wrap, static_cast<float>((1.0 - phase_exact) / increment));
        if(edge_half != 0.0f && phase_exact < 0.5 && next_phase >= 0.5)
            AddEdge(edge_half, static_cast<float>((0.5 - phase_exact) / increment));
        const float output = blep_line[blep_pos];
        blep_line[blep_pos] = 0.0f;
        blep_pos = static_cast<uint8_t>((blep_pos + 1) & line_mask);

        o.punch = output;
        o.gate = 1.0f;
        phase_exact = next_phase >= 1.0 ? next_phase - 1.0 : next_phase;
        phase = static_cast<float>(phase_exact);
        if(cycles < 2.0f) cycles += increment;
        sweep_tail *= sweep_decay_coeff;
        if(sweep_tail < 1e-9f) sweep_tail = 0.0f; // settled; no denormals
        if(!infinite_sustain &&
           age >= (punch_end_seconds > 0.0f ? punch_hold_samples : body_hold_samples))
        {
            body_env *= decay_coeff;
        }
        ++age;
        last_output = output;
        if(body_env < KICK_MIN_AUDIO_ENV)
        {
            active = false;
            body_env = 0.0f;
        }
    }

};

static KickVoice kick_voice;
static KickVoice kick_voice_previous;
static uint32_t kick_voice_handoff_age = RAW_909_RETRIGGER_SAMPLES;
// Level the amp envelope was letting the outgoing hit through at, captured at
// each trigger (1 = gate open). See AmpEnvVoiceOpenGain().
static float kick_voice_previous_level = 0.0f;
static KickVoice kick_overlay_voice;
static KickVoice kick_overlay_previous;
static uint32_t kick_overlay_handoff_age = RAW_909_RETRIGGER_SAMPLES;
static uint32_t kick_overlay_attack_age = RAW_909_RETRIGGER_SAMPLES;
static float kick_overlay_hpf_x1=0.f,kick_overlay_hpf_y1=0.f;
static constexpr float KICK_OVERLAY_HPF_COEFF = 0.97091f; // 225 Hz @ 48 kHz
static constexpr float KICK_OVERLAY_EXTRA_GAIN = 2.0f;     // +6 dB before HPF
static constexpr uint32_t KICK_OVERLAY_MACKIE_FLUSH_SAMPLES = 480u; // 10 ms
static uint32_t kick_overlay_mackie_flush_samples = 0;

static float kick_punch_gain_smoothed = 1.0f;
static float kick_sub_gain_smoothed = 1.0f;


static void TriggerKickVoice(uint8_t velocity)
{
    const bool continuous_bass = macro_kick_shape <= 0.000001f;
    const float punch_end = KickPunchEndSeconds();
    const float hit_decay = macro_decay_target;
    const float hit_decay_seconds = punch_end > 0.0f
        ? punch_end * KICK_PUNCH_FALL_FRACTION // T30 after the hold
        : MacroDecaySeconds(hit_decay);
    // Keep the outgoing-hit handoff brief, then stop it so long-decay hits
    // cannot continue phasing against later notes.
    if(continuous_bass)
    {
        // SHAPE zero is legato: the voice itself glides to the next note and
        // must not be copied/retriggered as a second kick oscillator.
        kick_voice_previous.active = false;
        kick_voice_handoff_age = RAW_909_RETRIGGER_SAMPLES;
    }
    else if(kick_voice.active)
    {
        kick_voice_previous = kick_voice;
        kick_voice_handoff_age = 0;
    }
    else
    {
        kick_voice_previous.active = false;
        kick_voice_handoff_age = RAW_909_RETRIGGER_SAMPLES;
    }
    const uint8_t tune = kick_tail_pitch_pending ? kick_tail_pitch_cc : velocity;
    kick_voice.Trigger(
        kick_frequency,
        macro_kick_shape,
        kick_sweep_time,
        hit_decay_seconds,
        tune,
        kick_tail_mod_cc,
        macro_harmonics
    );
    kick_voice.SetDecay(hit_decay_seconds,
                        punch_end <= 0.0f && hit_decay >= 0.99999f);
    kick_tail_pitch_pending = false;

    if(kick_overlay_voice.active){
        kick_overlay_previous=kick_overlay_voice;
        kick_overlay_handoff_age=0;
    }else if(!kick_overlay_previous.active){
        kick_overlay_handoff_age=RAW_909_RETRIGGER_SAMPLES;
    }
    kick_overlay_voice.active=false;
    if(kick_overlay_mode){
        // The parallel hit is an independent one-shot even when SHAPE is at
        // its sustained-bass endpoint; never inherit a free-running phase.
        const float overlay_decay_seconds = punch_end > 0.0f ? hit_decay_seconds
            : MacroDecaySeconds(float(kick_overlay_decay)/127.f);
        kick_overlay_voice.Trigger(
            MidiNoteToFrequency(kick_overlay_note),
            float(kick_overlay_shape)/127.f,
            float(kick_overlay_sweep)/127.f,
            overlay_decay_seconds,
            64,0,macro_harmonics
        );
        kick_overlay_voice.SetDecay(overlay_decay_seconds);
        kick_overlay_attack_age=0;
    }else{
        // With no new layer, the previous overlay fades to silence over the
        // same short handoff and cannot ring into the next current kick.
        kick_overlay_voice.active=false;
        kick_overlay_attack_age=RAW_909_RETRIGGER_SAMPLES;
    }
}


/* ============================================================
   CHARACTER BANDPASS
   ============================================================ */

struct Biquad
{
    float b0 = 1.0f;
    float b1 = 0.0f;
    float b2 = 0.0f;
    float a1 = 0.0f;
    float a2 = 0.0f;

    float z1 = 0.0f;
    float z2 = 0.0f;


    void Reset()
    {
        z1 = 0.0f;
        z2 = 0.0f;
    }


    float Process(float x)
    {
        float y =
            b0 * x +
            z1;


        z1 =
            b1 * x -
            a1 * y +
            z2;


        z2 =
            b2 * x -
            a2 * y;


        return y;
    }


    void SetBandpass(float frequency,
                     float q,
                     float rate = SAMPLE_RATE)
    {
        if(frequency < 50.0f)
            frequency = 50.0f;


        if(frequency > 10000.0f)
            frequency = 10000.0f;


        if(q < 0.3f)
            q = 0.3f;


        if(q > 20.0f)
            q = 20.0f;


        float w0 =
            6.2831853f *
            frequency /
            rate;


        float c =
            cosf(w0);

        float s =
            sinf(w0);


        float alpha =
            s /
            (2.0f * q);


        float a0 =
            1.0f + alpha;


        b0 =
            alpha / a0;

        b1 =
            0.0f;

        b2 =
            -alpha / a0;

        a1 =
            -2.0f * c / a0;

        a2 =
            (1.0f - alpha) / a0;
    }


    // A notch: the BPF bank's feed loses the kick's fundamental.
    void SetNotch(float frequency,
                  float q)
    {
        frequency = ClampAdded(frequency, 10.0f, 10000.0f);
        q = ClampAdded(q, 0.3f, 12.0f);

        float w0 = TWO_PI * frequency / SAMPLE_RATE;
        float c = cosf(w0);
        float s = sinf(w0);
        float alpha = s / (2.0f * q);
        float a0 = 1.0f + alpha;

        b0 = 1.0f / a0;
        b1 = -2.0f * c / a0;
        b2 = 1.0f / a0;
        a1 = -2.0f * c / a0;
        a2 = (1.0f - alpha) / a0;
    }


    void SetLowShelf(float frequency, float gain_db)
    {
        // RBJ low shelf, slope S=1. Gains are normalized by a0.
        float A=powf(10.f,gain_db/40.f);
        float w=TWO_PI*frequency/SAMPLE_RATE, c=cosf(w), sn=sinf(w);
        float beta=sqrtf(2.f*A)*sn;
        float a0=(A+1.f)+(A-1.f)*c+beta;
        b0=A*((A+1.f)-(A-1.f)*c+beta)/a0;
        b1=2.f*A*((A-1.f)-(A+1.f)*c)/a0;
        b2=A*((A+1.f)-(A-1.f)*c-beta)/a0;
        a1=-2.f*((A-1.f)+(A+1.f)*c)/a0;
        a2=((A+1.f)+(A-1.f)*c-beta)/a0;
    }

    void SetPeak(float frequency, float gain_db, float rate = SAMPLE_RATE)
    {
        // RBJ peaking EQ, fixed two-octave bandwidth like the 8-bus low mid.
        float w = TWO_PI * frequency / rate, sn = sinf(w), cs = cosf(w);
        float A = powf(10.f, gain_db / 40.f);
        float alpha = sn * sinhf(.69314718f * w / sn);
        float a0 = 1.f + alpha/A;
        b0=(1.f+alpha*A)/a0; b1=-2.f*cs/a0; b2=(1.f-alpha*A)/a0;
        a1=b1; a2=(1.f-alpha/A)/a0;
    }

    void SetLowpass(float frequency, float q, float rate = SAMPLE_RATE)
    {
        float w0 = TWO_PI * frequency / rate;
        float c = cosf(w0), alpha = sinf(w0) / (2.0f*q);
        float a0 = 1.0f + alpha;
        b0 = (1.0f-c) * .5f / a0;
        b1 = 2.0f*b0; b2 = b0;
        a1 = -2.0f*c/a0; a2 = (1.0f-alpha)/a0;
    }

    void SetHighpass(float frequency,
                     float q)
    {
        frequency = ClampAdded(frequency, 5.0f, 10000.0f);
        q = ClampAdded(q, 0.3f, 8.0f);

        float w0 = TWO_PI * frequency / SAMPLE_RATE;
        float c = cosf(w0);
        float s = sinf(w0);
        float alpha = s / (2.0f * q);
        float a0 = 1.0f + alpha;
        float hp = (1.0f + c) * 0.5f;

        b0 = hp / a0;
        b1 = -(1.0f + c) / a0;
        b2 = hp / a0;
        a1 = -2.0f * c / a0;
        a2 = (1.0f - alpha) / a0;
    }
};

// First-order, smoothed HPF for the temporary kick gestures. Cutoff and wet
// blend move continuously, so kick-boundary CC updates cannot click.
struct KickPerformanceHpf
{
    float cutoff=0.f,target=0.f,input1=0.f,output1=0.f;
    void Reset(){cutoff=target=input1=output1=0.f;}
    void Set(uint8_t value){
        target=value?140.f*powf(800.f/140.f,float(value-1u)/126.f):0.f;
    }
    float Process(float x){
        cutoff+=(target-cutoff)*.0015f;
        // Bilinear one-pole coefficient avoids a per-sample expf on the Seed.
        const float omega=TWO_PI*cutoff/SAMPLE_RATE;
        const float alpha=1.f/(1.f+omega);
        const float filtered=alpha*(output1+x-input1);
        input1=x;output1=filtered;
        const float blend=SmoothstepAdded(ClampAdded(cutoff/30.f,0.f,1.f));
        return x+(filtered-x)*blend;
    }
};
static KickPerformanceHpf kick_performance_hpf;


// Matched fourth-order Linkwitz-Riley crossover. For identical linear
// inputs LP+HP is flat in magnitude with matching phase at every frequency.
// Distortion/BPF changes the dirty waveform: it is not a perfect crossover
// reconstruction, but the eight-pole return's extra rotations are gone.
struct KickCrossover
{
    Biquad stages[2];
    void Reset(bool highpass)
    {
        for(auto& stage : stages)
        {
            stage.Reset();
            if(highpass) stage.SetHighpass(240.f, .70710678f);
            else stage.SetLowpass(240.f, .70710678f);
        }
    }
    // Per hit: the 240 Hz coefficients are fixed, only history is cleared.
    void ClearState(){ for(auto& stage : stages) stage.Reset(); }
    float Process(float x)
    {
        return stages[1].Process(stages[0].Process(x));
    }
};
static KickCrossover clean_lowpass, character_highpass;

struct CleanBassShelf
{
    Biquad eq;
    void Reset(){eq.Reset();eq.SetLowShelf(120.f,15.f);}
    void ClearState(){eq.Reset();}
    float Process(float x,float amount)
    {
        float boosted=eq.Process(x);
        return x+Clamp01Added(amount)*(boosted-x);
    }
};
static CleanBassShelf clean_bass_shelf;


// Gentle bus compression, no makeup gain, no saturation. A 30 ms detector
// attack preserves the onset; 150 ms release avoids following bass cycles.
// It is continuous across triggers because the external bus shares it.
struct MixGlue
{
    float envelope = 0.f;
    float gain = 1.f;
    void Reset() { envelope = 0.f; gain = 1.f; }
    float Process(float input)
    {
        float level = fabsf(input);
        float a = level > envelope ? .99930580f : .99986112f;
        envelope = level + a * (envelope-level);
        // 1.25:1 above -12 dBFS, capped at 2 dB reduction.
        gain = envelope > .25f ? fmaxf(.79432823f, powf(.25f/envelope, .2f)) : 1.f;
        return input * gain;
    }
};
static MixGlue mix_glue;
static constexpr float MIX_OUTPUT_TRIM = .8f;

// -0.26 dB at 30 Hz, approximately unity throughout the kick body.
static constexpr float FINAL_INFRASONIC_HPF_HZ = 15.0f;
static constexpr float FINAL_INFRASONIC_HPF_Q = .70710678f;
static Biquad final_infrasonic_hpf;

// Two-sample audio blocks keep callback ripple ultrasonic, but any residual
// 24 kHz DMA/supply component must still be removed before the DAC.
static Biquad final_ultrasonic_lowpass_a, final_ultrasonic_lowpass_b;

// One output continuity bridge, after all reset filters. It expires exactly
// after 2 ms (8 ms at SHAPE zero); no old oscillator remains beneath a hit.
struct KickOutputBridge
{
    float last = 0.0f, previous = 0.0f, residual = 0.0f, slope = 0.0f;
    uint32_t age = 96, length = 96;
    void Reset() { *this = KickOutputBridge(); }
    void Trigger()
    {
        length = kick_voice.onset_samples > 96 ? kick_voice.onset_samples : 96;
        residual = last;
        slope = last-previous;
        age = 0;
    }
    float Process(float x)
    {
        if(age == 0) residual -= x;
        if(age < length)
        {
            float t = float(age) / length;
            x += residual * (1.0f-SmoothstepAdded(t));
            // Preserve the outgoing slope briefly without extrapolating a
            // high-frequency transient throughout the whole bridge.
            if(age < 12)
            {
                float r = 1.0f-float(age)/12.0f;
                x += slope * float(age) * r*r*r;
            }
            ++age;
        }
        previous = last;
        last = x;
        return x;
    }
};
static KickOutputBridge kick_output_bridge;


/*
 * SIDECHAIN REVERB (CC36) — after the kick gate, before mixer2/glue.
 *
 * Schroeder topology: four parallel combs into two series allpasses. The
 * SEND is high-passed at 250 Hz so only the punch and upper body excite the
 * tank; letting the sub in turns a kick reverb to mud immediately.
 *
 * The return is then ducked by the dry kick's own envelope, so the tail
 * blooms in the gaps rather than smearing over the attack. That is the
 * sidechain: no external key input, the kick keys itself.
 */
// Long delay lives in SDRAM, not the nearly-full internal SRAM. Initialized
// explicitly after hw.Init(); never cleared or allocated on a kick trigger.
static constexpr int REVERB_DELAY_SIZE = 48002;
static float DSY_SDRAM_BSS reverb_delay_buffer[REVERB_DELAY_SIZE];
static Biquad reverb_return_hp;
// Outside the tank object to avoid putting its zero-filled arrays in FLASH.
static Biquad reverb_echo_hp, reverb_echo_lp;
static float DSY_SDRAM_BSS external_reverb_delay_buffer[REVERB_DELAY_SIZE];
static Biquad external_reverb_return_hp, external_reverb_echo_hp, external_reverb_echo_lp;
static constexpr float REVERB_ECHO_QUARTER_NOTES = .5f;
static constexpr float REVERB_ECHO_RETURN = .72f; // +4.08 dB vs previous .45
static constexpr float DUB_ECHO_FEEDBACK = 1.04f; // deliberately grows over successive repeats

struct KickSidechainReverb
{
    static constexpr int C0=1116,C1=1188,C2=1277,C3=1356,A0=556,A1=441;
    float comb0[C0]={},comb1[C1]={},comb2[C2]={},comb3[C3]={};
    float ap0[A0]={},ap1[A1]={};
    int ci0=0,ci1=0,ci2=0,ci3=0,ai0=0,ai1=0,write=0;
    float lp0=0,lp1=0,lp2=0,lp3=0,send_lp=0,echo_lp=0;
    float amount_smooth=0,detector=0,duck_gain=0;
    float tap=0,next_tap=0,tap_fade=0;
    uint32_t duck_hold=0,clock_divider=0,idle_samples=0,dub_tail_samples=0,dub_tail_total_samples=0;
    bool changing_tap=false,dub_was_active=false;
    // At zero amount the wet is muted; after the tank has rung below
    // -120 dB (combs .86, echo .35 per repeat of up to 1.2 s) stop it.
    static constexpr uint32_t IDLE_AFTER_SAMPLES=15u*48000u;

    float* delay_buffer=nullptr;
    Biquad *return_hp=nullptr,*echo_hp=nullptr,*echo_filter=nullptr;
    void Reset(bool external=false)
    {
        delay_buffer=external?external_reverb_delay_buffer:reverb_delay_buffer;
        return_hp=external?&external_reverb_return_hp:&reverb_return_hp;
        echo_hp=external?&external_reverb_echo_hp:&reverb_echo_hp;
        echo_filter=external?&external_reverb_echo_lp:&reverb_echo_lp;
        for(float& x:comb0)x=0;
        for(float& x:comb1)x=0;
        for(float& x:comb2)x=0;
        for(float& x:comb3)x=0;
        for(float& x:ap0)x=0;
        for(float& x:ap1)x=0;
        for(int i=0;i<REVERB_DELAY_SIZE;++i)delay_buffer[i]=0;
        ci0=ci1=ci2=ci3=ai0=ai1=write=0;
        lp0=lp1=lp2=lp3=send_lp=echo_lp=0;
        amount_smooth=detector=0;duck_gain=1;
        duck_hold=clock_divider=idle_samples=dub_tail_samples=dub_tail_total_samples=0;changing_tap=false;dub_was_active=false;tap_fade=0;
        tap=next_tap=ClampAdded(perf_quarter_note_ms*(SAMPLE_RATE*.001f)*REVERB_ECHO_QUARTER_NOTES,48.f,48000.f);
        return_hp->Reset();return_hp->SetHighpass(180.f,.70710678f);
        echo_hp->Reset();echo_hp->SetHighpass(240.f,.70710678f);
        echo_filter->Reset();echo_filter->SetLowpass(2800.f,.70710678f);
    }
    void Trigger(){duck_hold=720;} // 15 ms hold; never clear the tank.

    static float Comb(float in,float* buf,int size,int& idx,float& store,float fb)
    {
        float out=buf[idx];
        store=out*.55f+store*.45f;
        buf[idx]=in+store*fb;
        if(++idx>=size)idx=0;
        return out;
    }
    static float Allpass(float in,float* buf,int size,int& idx)
    {
        float buffered=buf[idx],out=buffered-in;
        buf[idx]=in+buffered*.5f;
        if(++idx>=size)idx=0;
        return out;
    }
    float ReadTap(float delay) const
    {
        // Wrap integer indices, not a negative fractional float: adding the
        // buffer length to a tiny negative value can round to SIZE itself.
        int whole=int(delay);
        float fraction=delay-whole;
        int i=write-whole;
        if(i<0)i+=REVERB_DELAY_SIZE;
        int previous=i-1;
        if(previous<0)previous+=REVERB_DELAY_SIZE;
        return delay_buffer[i]
            +(delay_buffer[previous]-delay_buffer[i])*fraction;
    }
    float Process(float dry,float amount,bool dub=false,bool allow_dub_tail=true)
    {
        if(!allow_dub_tail){dub_tail_samples=dub_tail_total_samples=0;dub_was_active=false;}
        else if(dub){
            if(!dub_was_active){
                const float three_steps=perf_quarter_note_ms*.75f;
                dub_tail_total_samples=uint32_t(ClampAdded(three_steps*.001f*SAMPLE_RATE,4800.f,72000.f));
                dub_tail_samples=dub_tail_total_samples;
            }
            dub_was_active=true;
        }else{
            dub_was_active=false;
            if(dub_tail_samples)--dub_tail_samples;
        }
        const bool releasing_dub=!dub&&dub_tail_samples>0;
        const bool dub_path=allow_dub_tail&&(dub||dub_tail_samples>0);
        const float dub_fade=dub?1.f:(dub_tail_total_samples?float(dub_tail_samples)/dub_tail_total_samples:0.f);
        const float amount_target=dub_path?fmaxf(amount,.90f*dub_fade):amount;
        amount_smooth+=(Clamp01Added(amount_target)-amount_smooth)*.0006942034f; // 30 ms
        if(amount==0.f && amount_smooth<1e-7f)amount_smooth=0.f;
        const float x=amount_smooth;
        const float echo_mix=dub_path?1.f:SmoothstepAdded(Clamp01Added((x-.65f)/.35f));
        // Checked once in every audio block (it was once a millisecond: a
        // small burst of work at 1 kHz, and this board turns work in bursts
        // at an audible rate into noise on its output). Hysteresis rejects
        // clock jitter. Fixed read heads crossfade over 50 ms, rather than
        // pitching a moving delay line.
        if(++clock_divider>=AUDIO_BLOCK_SIZE)
        {
            clock_divider=0;
            float ratio=dub_path?.75f:REVERB_ECHO_QUARTER_NOTES;
            float wanted=ClampAdded(perf_quarter_note_ms*(SAMPLE_RATE*.001f)*ratio,48.f,48000.f);
            if(!changing_tap && fabsf(wanted-tap)>fmaxf(24.f,tap*.01f))
            {next_tap=wanted;tap_fade=0;changing_tap=true;}
        }
        if(x==0.f && idle_samples>=IDLE_AFTER_SAMPLES)
        {
            send_lp+=(dry-send_lp)*.03851f;
            UpdateDuck(dry);
            // Keep walking the SDRAM echo line (read, rewrite unchanged).
            // Measured on hardware: when nothing accesses SDRAM, an audible
            // whine appears on the codec output (likely its periodic
            // refresh, no longer broken up by traffic). One access per
            // sample per tank, as the stopped tank used to do, prevents it.
            volatile float* line=delay_buffer;
            line[write]=line[write];
            if(++write==REVERB_DELAY_SIZE)write=0;
            return dry;
        }
        idle_samples=x==0.f?idle_samples+1:0;
        float echo=ReadTap(tap);
        if(changing_tap)
        {
            echo+=(ReadTap(next_tap)-echo)*SmoothstepAdded(tap_fade);
            tap_fade+=1.f/2400.f;
            if(tap_fade>=1.f){tap=next_tap;changing_tap=false;}
        }
        // Feedback stays below unity. Damping and HP keep repetitions dark
        // and out of the clean bass; the dry path is never filtered here.
        send_lp+=(dry-send_lp)*.03851f; // original ~300 Hz send HP
        float send=releasing_dub?0.f:(dry-send_lp)*x*.65f;
        // Filter each audible repeat AND its feedback, not only the send.
        echo_lp=echo_filter->Process(echo_hp->Process(echo));
        const float dub_feedback=dub?DUB_ECHO_FEEDBACK:(.65f+.39f*dub_fade);
        float delay_write=send+echo_lp*(dub_path?dub_feedback:(.35f+.25f*echo_mix));
        if(dub_path){
            // Above-unity feedback builds the dub repeats. A smooth rational
            // ceiling bounds the stored loop level before it can run away.
            const float magnitude=fabsf(delay_write);
            if(magnitude>1.2f){
                const float excess=magnitude-1.2f;
                delay_write=copysignf(1.2f+.8f*(excess/(.8f+excess)),delay_write);
            }
        }
        delay_buffer[write]=delay_write;
        if(++write==REVERB_DELAY_SIZE)write=0;
        float feed=send+echo_lp*echo_mix*.25f;
        float fb=.86f+.07f*x;
        float wet=.25f*(Comb(feed,comb0,C0,ci0,lp0,fb)+Comb(feed,comb1,C1,ci1,lp1,fb)
                       +Comb(feed,comb2,C2,ci2,lp2,fb)+Comb(feed,comb3,C3,ci3,lp3,fb));
        wet=Allpass(wet,ap0,A0,ai0);wet=Allpass(wet,ap1,A1,ai1);
        wet=return_hp->Process(wet*.70f+echo_lp*echo_mix*REVERB_ECHO_RETURN);
        UpdateDuck(dry);
        return dry+wet*duck_gain*x;
    }
    void UpdateDuck(float dry)
    {
        float level=fabsf(dry);
        detector+=(level-detector)*(level>detector?.0103626f:.000347162f);
        float target=1.f/(1.f+30.f*detector);
        if(duck_hold){--duck_hold;target=fminf(target,.18f);}
        duck_gain+=(target-duck_gain)*(target<duck_gain?.0103626f:.0002083116f);
    }
};


static KickSidechainReverb kick_reverb;
static KickSidechainReverb external_reverb;


/* Last-resort DAC ceiling, unity below .93. Normal full-mixer settings
 * are verified below its knee: it is not used as mastering compression.
 */
static inline float OutputCeiling(float x)
{
    constexpr float knee  = 0.93f;
    constexpr float limit = 0.985f;
    constexpr float range = limit - knee;

    float magnitude = fabsf(x);
    if(magnitude <= knee)
        return x;

    float over = magnitude - knee;
    float shaped = knee + range * (over / (over + range));

    return x < 0.0f ? -shaped : shaped;
}


/* ============================================================
   ADDED SMOOTH WET / DRY
   ============================================================ */

struct AddedSmoothWet
{
    float wet = 0.0f;


    void Reset()
    {
        wet = 0.0f;
    }


    float Process(
        float dry,
        float effected,
        bool enabled,
        float fade_ms)
    {
        float target =
            enabled
            ? 1.0f
            : 0.0f;

        float samples =
            SAMPLE_RATE *
            fade_ms /
            1000.0f;

        if(samples < 1.0f)
            samples = 1.0f;

        float a =
            expf(
                -5.0f /
                samples
            );

        wet =
            target +
            (
                wet -
                target
            ) *
            a;

        if(wet < 0.000001f)
            wet = 0.0f;

        if(wet > 0.999999f)
            wet = 1.0f;

        return
            dry +
            (
                effected -
                dry
            ) *
            wet;
    }
};


/* ============================================================
   EXTERNAL-INPUT PUMP
   ============================================================ */

struct AddedPump
{
    float gain = 1.0f;

    bool attacking = false;
    bool holding = false;

    uint32_t attack_age = 0;
    uint32_t hold_age = 0;
    uint32_t hold_samples = 0;

    /*
     * Used only to prevent a MIDI-clock ghost trigger immediately after
     * a real kick trigger at essentially the same beat boundary.
     */
    uint32_t samples_since_trigger = 0xFFFFFFFFu;


    void Reset()
    {
        gain = 1.0f;

        attacking = false;
        holding = false;

        attack_age = 0;
        hold_age = 0;
        hold_samples = 0;

        samples_since_trigger = 0xFFFFFFFFu;
        cached_macro = cached_quarter_ms = -1.0f;
    }


    bool RecentlyTriggered(float window_ms) const
    {
        uint32_t window_samples =
            static_cast<uint32_t>(
                SAMPLE_RATE *
                window_ms /
                1000.0f
            );


        return
            samples_since_trigger <
            window_samples;
    }


    void TriggerWithSweepMs(float sweep_ms)
    {
        if(!macro_pump_enabled ||
           macro_fx_value_pump <= 0.005f)
        {
            return;
        }


        /*
         * The pump now treats the kick pitch-sweep duration as the
         * sidechain-control "kick presence" window.
         *
         * Real kick:
         *     uses the current SWEEP (CC78) duration.
         *
         * Ghost kick:
         *     uses the SAME SWEEP-derived dummy duration.
         */
        sweep_ms =
            ClampAdded(
                sweep_ms,
                30.0f,
                220.0f
            );


        hold_samples =
            static_cast<uint32_t>(
                sweep_ms *
                SAMPLE_RATE /
                1000.0f
            );


        attacking = true;
        holding = false;

        attack_age = 0;
        hold_age = 0;

        samples_since_trigger = 0;
    }


    float cached_macro = -1.0f, cached_quarter_ms = -1.0f;
    float minimum_gain = 1.0f, attack_a = 0.0f, release_a = 0.0f;
    uint32_t attack_samples = 0;

    void Configure(float macro, float quarter_note_ms)
    {
        cached_macro = macro;
        cached_quarter_ms = quarter_note_ms;

        float depth = 0.22f + 0.74f * powf(macro, 0.82f);
        minimum_gain = 1.0f - depth;

        float attack_ms = 2.5f + macro * 1.5f;
        attack_a = expf(-5.0f / (SAMPLE_RATE * attack_ms / 1000.0f));
        attack_samples = static_cast<uint32_t>(
            SAMPLE_RATE * (attack_ms + 0.8f) / 1000.0f);

        float release_fraction = 0.10f + 0.58f * powf(macro, 1.22f);
        float release_ms = quarter_note_ms * release_fraction;
        if(release_ms < 32.0f)
            release_ms = 32.0f;
        release_a = expf(-5.0f / (SAMPLE_RATE * release_ms / 1000.0f));
    }

    float Process(
        float input,
        float quarter_note_ms)
    {
        if(samples_since_trigger != 0xFFFFFFFFu)
        {
            if(samples_since_trigger < 0xFFFFFFFEu)
                samples_since_trigger++;
        }


        float macro =
            Clamp01Added(
                macro_fx_value_pump
            );


        if(macro <= 0.005f ||
           !macro_pump_enabled)
        {
            attacking = false;
            holding = false;

            float bypass_a =
                expf(
                    -5.0f /
                    (
                        SAMPLE_RATE *
                        0.008f
                    )
                );


            gain =
                1.0f +
                (
                    gain -
                    1.0f
                ) *
                bypass_a;


            if(fabsf(gain - 1.0f) < 0.00001f)
                gain = 1.0f;


            return
                input *
                gain;
        }


        // Everything below depends only on the macro and the tempo: derive
        // it when either changes, not on every sample.
        if(macro != cached_macro || quarter_note_ms != cached_quarter_ms)
            Configure(macro, quarter_note_ms);


        if(attacking)
        {
            /*
             * Smooth duck onset.
             */
            gain =
                minimum_gain +
                (
                    gain -
                    minimum_gain
                ) *
                attack_a;


            attack_age++;


            if(attack_age >= attack_samples)
            {
                attacking = false;
                holding = true;
                hold_age = 0;
            }
        }
        else if(holding)
        {
            /*
             * Hold the duck through the dummy/real pitch-sweep window.
             *
             * This is what makes ghost pumping feel like there is an
             * inaudible kick occupying the transient region.
             */
            float hold_a =
                expf(
                    -5.0f /
                    (
                        SAMPLE_RATE *
                        0.004f
                    )
                );


            gain =
                minimum_gain +
                (
                    gain -
                    minimum_gain
                ) *
                hold_a;


            hold_age++;


            if(hold_age >= hold_samples)
            {
                holding = false;
            }
        }
        else
        {
            /*
             * Musical recovery after the transient/sweep window.
             */
            gain =
                1.0f +
                (
                    gain -
                    1.0f
                ) *
                release_a;
        }


        return
            input *
            gain;
    }
};

/* ============================================================
   CLOCKED DOTTED-QUARTER DELAY
   EXTERNAL INPUT ONLY
   ============================================================ */

// The long delay and loop histories live in SDRAM (read sequentially,
// cache-friendly), keeping internal SRAM free. Cleared by Reset() after
// hw.Init(); SDRAM is not zeroed at boot.
static float DSY_SDRAM_BSS clocked_delay_buffer[40800];
// Written on every sample, so it stays in internal SRAM: constant SDRAM
// traffic is a suspected source of audible noise on the analogue output.
static float loop_history_buffer[43200];

struct AddedClockedDelay
{
    static constexpr uint32_t MAX_SAMPLES = 40800;
    float* buffer = clocked_delay_buffer;

    uint32_t write = 0;
    uint32_t valid_written = 0;

    float macro_smoothed = 0.0f;
    float cached_quarter_ms = -1.0f, cached_m = -1.0f, feedback = 0.18f;
    uint32_t delay_samples = 0;
    FixedDelayTap tap;
    float send_gain=0,send_lp=0,send_dc=0,return_lp=0,return_dc=0;

    AddedSmoothWet wet;


    void Reset()
    {
        for(uint32_t i = 0;
            i < MAX_SAMPLES;
            i++)
        {
            buffer[i] = 0.0f;
        }

        write = 0;
        valid_written = 0;
        macro_smoothed = 0.0f;

        cached_quarter_ms = cached_m = -1.0f;

        wet.Reset();tap.Reset();
        send_gain=send_lp=send_dc=return_lp=return_dc=0;
    }


    float Process(
        float input,
        float quarter_note_ms)
    {
        bool requested =
            PERF_CLOCKED_DELAY_ENABLED &&
            macro_fx_value_delay > 0.005f;


        float macro_target =
            requested
            ? Clamp01Added(
                  macro_fx_value_delay
              )
            : 0.0f;


        /*
         * Smooth every wet/feedback parameter move.
         */
        float macro_a =
            expf(
                -5.0f /
                (
                    SAMPLE_RATE *
                    0.015f
                )
            );


        macro_smoothed =
            macro_target +
            (
                macro_smoothed -
                macro_target
            ) *
            macro_a;


        /*
         * Once the wet crossfade is completely dry we can invalidate the
         * old delay history without any audible discontinuity.
         */
        if(!requested &&
           wet.wet <= 0.000001f &&
           macro_smoothed <= 0.0001f)
        {
            valid_written = 0;tap.Reset();
            send_gain=send_lp=send_dc=return_lp=return_dc=0;
            macro_smoothed = 0.0f;
            return input;
        }


        if(quarter_note_ms != cached_quarter_ms)
        {
            cached_quarter_ms = quarter_note_ms;
            float delay_ms =
                ClampAdded(quarter_note_ms * 1.5f, 20.0f, 840.0f);
            delay_samples =
                static_cast<uint32_t>(delay_ms * SAMPLE_RATE / 1000.0f);
            if(delay_samples >= MAX_SAMPLES)
                delay_samples = MAX_SAMPLES - 1;
        }


        float delayed = tap.Process(buffer, MAX_SAMPLES, write, valid_written,
                                    float(delay_samples));
        // Band-limit the return, including the feedback path. Fixed heads
        // avoid pitch modulation when MIDI-clock estimates change.
        return_dc += .019443f*(delayed-return_dc); // ~150 Hz
        return_lp += .692136f*((delayed-return_dc)-return_lp); // ~9 kHz
        delayed=return_lp;

        float m =
            Clamp01Added(
                macro_smoothed
            );


        if(m != cached_m)
        {
            cached_m = m;
            feedback = 0.18f + 0.60f * powf(m, 1.25f);
        }


        float user_wet =
            0.10f +
            0.66f *
            SmoothstepAdded(
                m
            );


        // Fade the send in from silence so enabling on a nonzero input
        // does not record a sharp artificial edge one delay-time later.
        send_gain += .004158f*((requested?1.f:0.f)-send_gain);
        send_dc += .019443f*(input-send_dc);
        send_lp += .692136f*((input-send_dc)-send_lp);
        buffer[write] = ClampAdded(send_lp*send_gain + delayed*feedback, -8.f, 8.f);

        if(valid_written < MAX_SAMPLES)
            valid_written++;


        write++;

        if(write >= MAX_SAMPLES)
            write = 0;


        float effected =
            input +
            delayed *
            user_wet;


        return
            wet.Process(
                input,
                effected,
                requested,
                20.0f
            );
    }
};

constexpr uint32_t AddedClockedDelay::MAX_SAMPLES;


/* ============================================================
   K1 CLOCKED CHOP + CLICK-SAFE LOOPER USER CONTROLS
   ============================================================ */

/*
 * STUTTER has been replaced by a LIVE freetekno-style clocked chopper.
 *
 * It does NOT sample or repeat audio.
 *
 * The selected clock division defines the length of one four-step
 * transformer pattern:
 *
 *     STEP 1  full
 *     STEP 2  deep cut
 *     STEP 3  medium accent
 *     STEP 4  deep cut
 *
 * Adjacent levels are joined with a smooth raised transition, including
 * STEP 4 -> STEP 1 at the pattern wrap, so there are no hard gates.
 */
static constexpr float CLOCKED_CHOP_LEVEL_1 = 1.00f;
static constexpr float CLOCKED_CHOP_LEVEL_2 = 0.08f;
static constexpr float CLOCKED_CHOP_LEVEL_3 = 0.68f;
static constexpr float CLOCKED_CHOP_LEVEL_4 = 0.14f;

/*
 * Fraction of the END of each quarter-pattern step used to transition
 * smoothly into the next level.
 */
static constexpr float CLOCKED_CHOP_EDGE_FRACTION = 0.26f;

/*
 * Changing rate never resets phase. Instead the phase speed glides to
 * the new clock rate over this time.
 */
static constexpr float CLOCKED_CHOP_RATE_SMOOTH_MS = 10.0f;

static constexpr float CLOCKED_CHOP_ENGAGE_MS = 10.0f;
static constexpr float CLOCKED_CHOP_RELEASE_MS = 12.0f;


/*
 * LOOPER seam:
 *
 * The looper captures a short PRE-ROLL before the nominal loop start.
 * The final part of the loop crossfades into that pre-roll. After the
 * crossfade the next sample is the actual loop-start sample, which is
 * adjacent in the original recording.
 *
 * This avoids the classic arbitrary END -> START sample jump.
 */
static constexpr float LOOPER_SEAM_MAX_MS = 18.0f;
static constexpr float LOOPER_RATE_CHANGE_XFADE_MS = 20.0f;


/*
 * Search backwards around the nominal capture position for a seam whose
 * beginning/end values and slopes agree better.
 *
 * This does NOT alter the requested clock length; it shifts the entire
 * capture window in time by at most a few milliseconds.
 */
static constexpr uint32_t LOOPER_SEAM_SEARCH_SAMPLES = 160;


/* ============================================================
   FREETEKNO CLOCKED CHOP — KICK-QUANTIZED
   MASTER MIX

   Internal class name remains AddedStutter so CC30 / existing controller
   protocol stays compatible. It no longer contains a sampler.
   ============================================================ */

struct AddedStutter
{
    bool active = false;
    bool desired_enabled = false;

    uint8_t latched_rate_index = 2;

    /*
     * Continuous pattern phase.
     * NEVER reset on a rate change.
     */
    float phase = 0.0f;

    float period_samples_current = 1.0f;
    float period_samples_target = 1.0f;

    float engage_mix = 0.0f;


    void Reset()
    {
        active = false;
        desired_enabled = false;

        latched_rate_index = 2;

        phase = 0.0f;

        period_samples_current = 1.0f;
        period_samples_target = 1.0f;

        engage_mix = 0.0f;
    }


    void Request()
    {
        desired_enabled = true;
    }


    void Stop()
    {
        desired_enabled = false;
    }


    uint32_t RateLengthSamples(
        float quarter_note_ms,
        uint8_t rate_index) const
    {
        /*
         * CC30 division ladder, as multiples of a quarter note:
         *
         * 1/4, 1/4T, 1/8, 1/8T   where 1/4T = 1/6 and 1/8T = 1/12
         *
         * Must stay in step with STUT_VALUES and StutterRateFromCc, and with
         * the Teensy's STUT_LABELS ladder in src/KickPerformance.cpp.
         */
        static const float fractions[4] =
        {
            1.0f,
            0.666666667f,
            0.5f,
            0.333333333f
        };


        if(rate_index > 3)
            rate_index = 3;


        uint32_t samples =
            static_cast<uint32_t>(
                quarter_note_ms *
                fractions[
                    rate_index
                ] *
                SAMPLE_RATE /
                1000.0f
            );


        if(samples < 32)
            samples = 32;


        return samples;
    }


    void SetRate(
        uint8_t rate_index,
        float quarter_note_ms,
        bool immediate)
    {
        latched_rate_index =
            rate_index;


        period_samples_target =
            static_cast<float>(
                RateLengthSamples(
                    quarter_note_ms,
                    latched_rate_index
                )
            );


        if(
            immediate ||
            period_samples_current < 2.0f
        )
        {
            period_samples_current =
                period_samples_target;
        }
    }


    void ApplyKickQuantizedCommand(
        uint32_t command,
        float quarter_note_ms,
        uint32_t history_write)
    {
        /*
         * No history is used anymore — this is a LIVE processor.
         */
        (void)history_write;


        uint8_t action =
            static_cast<uint8_t>(
                command &
                0xFFu
            );


        uint8_t rate_index =
            static_cast<uint8_t>(
                (
                    command >>
                    8
                ) &
                0xFFu
            );


        if(action == QUANT_FX_ENABLE)
        {
            if(!active)
            {
                SetRate(
                    rate_index,
                    quarter_note_ms,
                    true
                );


                /*
                 * Since engage_mix begins at zero, starting pattern phase
                 * at zero cannot create an audio discontinuity.
                 */
                phase = 0.0f;

                active = true;
                engage_mix = 0.0f;
            }
            else
            {
                /*
                 * RATE CHANGE:
                 *
                 * Change speed only. Keep pattern phase continuous.
                 */
                SetRate(
                    rate_index,
                    quarter_note_ms,
                    false
                );
            }


            desired_enabled = true;
            PERF_STUTTER_ENABLED = true;
        }
        else if(action == QUANT_FX_RATE_CHANGE)
        {
            if(!active)
            {
                SetRate(
                    rate_index,
                    quarter_note_ms,
                    true
                );

                phase = 0.0f;

                active = true;
                engage_mix = 0.0f;
            }
            else
            {
                SetRate(
                    rate_index,
                    quarter_note_ms,
                    false
                );
            }


            desired_enabled = true;
            PERF_STUTTER_ENABLED = true;
        }
        else if(action == QUANT_FX_DISABLE ||
                action == QUANT_FX_FORCE_DISABLE)
        {
            desired_enabled = false;
            PERF_STUTTER_ENABLED = false;
        }
    }


    void OnSixteenth(float quarter_note_ms)
    {
        (void)quarter_note_ms;
    }


    float PatternLevel(float p) const
    {
        /*
         * Four-step transformer pattern.
         *
         * Each step stays mostly flat, then smoothly approaches the next
         * step near its end. STEP 4 -> STEP 1 is handled identically, so
         * the pattern wrap is continuous.
         */
        static const float levels[4] =
        {
            CLOCKED_CHOP_LEVEL_1,
            CLOCKED_CHOP_LEVEL_2,
            CLOCKED_CHOP_LEVEL_3,
            CLOCKED_CHOP_LEVEL_4
        };


        p -=
            floorf(
                p
            );


        float scaled =
            p *
            4.0f;


        int step =
            static_cast<int>(
                scaled
            );


        if(step < 0)
            step = 0;


        if(step > 3)
            step = 3;


        float local =
            scaled -
            static_cast<float>(
                step
            );


        int next_step =
            (
                step +
                1
            )
            &
            3;


        float current_level =
            levels[
                step
            ];


        float next_level =
            levels[
                next_step
            ];


        float edge_start =
            1.0f -
            CLOCKED_CHOP_EDGE_FRACTION;


        if(local <= edge_start)
        {
            return
                current_level;
        }


        float t =
            (
                local -
                edge_start
            )
            /
            CLOCKED_CHOP_EDGE_FRACTION;


        t =
            SmoothstepAdded(
                Clamp01Added(
                    t
                )
            );


        return
            current_level +
            (
                next_level -
                current_level
            )
            *
            t;
    }


    float Process(
        float input,
        const float* history)
    {
        /*
         * Compatibility with the old stutter call signature only.
         */
        (void)history;


        if(!active)
            return input;


        /*
         * Smooth rate changes instead of jumping the phase accumulator.
         */
        float rate_samples =
            SAMPLE_RATE *
            CLOCKED_CHOP_RATE_SMOOTH_MS /
            1000.0f;


        if(rate_samples < 1.0f)
            rate_samples = 1.0f;


        float rate_alpha =
            1.0f -
            expf(
                -5.0f /
                rate_samples
            );


        period_samples_current +=
            (
                period_samples_target -
                period_samples_current
            )
            *
            rate_alpha;


        if(period_samples_current < 32.0f)
            period_samples_current = 32.0f;


        float chop_gain =
            PatternLevel(
                phase
            );


        phase +=
            1.0f /
            period_samples_current;


        while(phase >= 1.0f)
            phase -= 1.0f;


        /*
         * Smooth effect enable/disable.
         *
         * Because the processor only changes gain on the LIVE signal,
         * there is no unrelated sampled waveform to crossfade against.
         */
        float target =
            desired_enabled
            ? 1.0f
            : 0.0f;


        float fade_ms =
            desired_enabled
            ? CLOCKED_CHOP_ENGAGE_MS
            : CLOCKED_CHOP_RELEASE_MS;


        float fade_samples =
            SAMPLE_RATE *
            fade_ms /
            1000.0f;


        if(fade_samples < 1.0f)
            fade_samples = 1.0f;


        float fade_alpha =
            1.0f -
            expf(
                -5.0f /
                fade_samples
            );


        engage_mix +=
            (
                target -
                engage_mix
            )
            *
            fade_alpha;


        if(engage_mix < 0.000001f)
            engage_mix = 0.0f;


        if(engage_mix > 0.999999f)
            engage_mix = 1.0f;


        float applied_gain =
            1.0f +
            (
                chop_gain -
                1.0f
            )
            *
            engage_mix;


        float output =
            input *
            applied_gain;


        if(
            !desired_enabled &&
            engage_mix <= 0.000001f
        )
        {
            active = false;
        }


        return output;
    }
};



/* ============================================================
   RANDOM-RATE CLOCKED LOOPER — KICK-QUANTIZED
   MASTER MIX
   ============================================================ */

struct AddedQuantizedLooper
{
    /*
     * loop_period:
     *     actual musical period in samples.
     *
     * loop_seam:
     *     pre-roll / overlap samples used only around the loop wrap.
     *
     * capture contains:
     *
     *     [ PRE-ROLL seam ][ nominal loop period ]
     *
     * Playback begins at index = seam.
     *
     * At the end of the nominal period, its final seam samples blend
     * backwards into PRE-ROLL. When that crossfade finishes, playback
     * continues at index=seam — the actual loop start — which is the
     * next adjacent sample after the final pre-roll sample.
     */
    uint32_t loop_start = 0;
    uint32_t loop_period = 0;
    uint32_t loop_seam = 0;
    uint32_t loop_index = 0;

    uint32_t next_loop_start = 0;
    uint32_t next_loop_period = 0;
    uint32_t next_loop_seam = 0;
    uint32_t next_loop_index = 0;

    bool active = false;
    bool desired_enabled = false;
    bool rate_crossfade_active = false;

    uint32_t rate_crossfade_pos = 0;
    uint32_t rate_crossfade_samples = 1;

    uint8_t latched_rate_index = 2;
    uint8_t next_rate_index = 2;

    float engage_mix = 0.0f;

    void Reset()
    {
        loop_start = 0;
        loop_period = 0;
        loop_seam = 0;
        loop_index = 0;

        next_loop_start = 0;
        next_loop_period = 0;
        next_loop_seam = 0;
        next_loop_index = 0;

        active = false;
        desired_enabled = false;
        rate_crossfade_active = false;

        rate_crossfade_pos = 0;
        rate_crossfade_samples = 1;

        latched_rate_index = 2;
        next_rate_index = 2;

        engage_mix = 0.0f;

    }


    void Arm()
    {
        desired_enabled = true;
    }


    void Stop()
    {
        desired_enabled = false;
        rate_crossfade_active = false;
    }


    uint32_t RateLengthSamples(
        float quarter_note_ms,
        uint8_t rate_index) const
    {
        static const float fractions[5] =
        {
            2.0f,
            1.0f,
            0.50f,
            0.25f,
            0.125f
        };


        if(rate_index > 4)
            rate_index = 4;


        uint32_t samples =
            static_cast<uint32_t>(
                quarter_note_ms *
                fractions[
                    rate_index
                ] *
                SAMPLE_RATE /
                1000.0f
            );


        if(samples < 96)
            samples = 96;


        /*
         * Leave enough history room for the maximum pre-roll seam.
         */
        if(samples > 42600u)
            samples = 42600u;


        return samples;
    }


    uint32_t SeamSamples(
        uint32_t period) const
    {
        uint32_t seam =
            static_cast<uint32_t>(
                SAMPLE_RATE *
                LOOPER_SEAM_MAX_MS /
                1000.0f
            );


        /*
         * On very short loops, never let the overlap consume too much of
         * the musical period.
         */
        uint32_t period_limit =
            period /
            4u;


        if(period_limit < 12u)
            period_limit = 12u;


        if(seam > period_limit)
            seam = period_limit;


        if(seam < 12u)
            seam = 12u;


        /*
         * LOOP_HISTORY_SAMPLES = 43200.
         */
        if(period + seam >= 43200u)
        {
            seam =
                43199u -
                period;
        }


        if(seam < 2u)
            seam = 2u;


        return seam;
    }


    uint32_t HistoryAt(
        uint32_t index) const
    {
        return
            index %
            43200u;
    }


    uint32_t FindBestCaptureStart(
        const float* history,
        uint32_t nominal_start,
        uint32_t period,
        uint32_t seam) const
    {
        uint32_t best_start =
            nominal_start;


        float best_score =
            1.0e30f;


        for(uint32_t shift = 0;
            shift <= LOOPER_SEAM_SEARCH_SAMPLES;
            ++shift)
        {
            uint32_t candidate =
                (
                    nominal_start +
                    43200u -
                    shift
                )
                %
                43200u;


            /*
             * Actual loop start is after the pre-roll seam.
             */
            uint32_t start_i =
                HistoryAt(
                    candidate +
                    seam
                );


            uint32_t start_prev_i =
                HistoryAt(
                    candidate +
                    seam +
                    43199u
                );


            uint32_t end_i =
                HistoryAt(
                    candidate +
                    seam +
                    period -
                    1u
                );


            uint32_t end_prev_i =
                HistoryAt(
                    candidate +
                    seam +
                    period -
                    2u
                );


            float start =
                history[
                    start_i
                ];


            float end =
                history[
                    end_i
                ];


            float start_slope =
                start -
                history[
                    start_prev_i
                ];


            float end_slope =
                end -
                history[
                    end_prev_i
                ];


            /*
             * Prefer low-amplitude boundaries AND matching value/slope.
             * This is intentionally cheap because it runs only on a
             * quantized loop/rate event, never per sample.
             */
            float score =
                fabsf(start) *
                0.65f
                +
                fabsf(end) *
                0.65f
                +
                fabsf(
                    start -
                    end
                ) *
                1.20f
                +
                fabsf(
                    start_slope -
                    end_slope
                ) *
                2.40f;


            if(score < best_score)
            {
                best_score = score;
                best_start = candidate;
            }
        }


        return best_start;
    }


    void ConfigureCurrentHead(
        uint8_t rate_index,
        float quarter_note_ms,
        uint32_t history_write,
        const float* history)
    {
        latched_rate_index =
            rate_index;


        loop_period =
            RateLengthSamples(
                quarter_note_ms,
                latched_rate_index
            );


        loop_seam =
            SeamSamples(
                loop_period
            );


        uint32_t capture_length =
            loop_period +
            loop_seam;


        uint32_t nominal_start =
            (
                history_write +
                43200u -
                capture_length
            )
            %
            43200u;


        loop_start =
            FindBestCaptureStart(
                history,
                nominal_start,
                loop_period,
                loop_seam
            );


        /*
         * Skip the pre-roll during normal playback.
         */
        loop_index =
            loop_seam;
    }


    void ConfigureNextHead(
        uint8_t rate_index,
        float quarter_note_ms,
        uint32_t history_write,
        const float* history)
    {
        next_rate_index =
            rate_index;


        next_loop_period =
            RateLengthSamples(
                quarter_note_ms,
                next_rate_index
            );


        next_loop_seam =
            SeamSamples(
                next_loop_period
            );


        uint32_t capture_length =
            next_loop_period +
            next_loop_seam;


        uint32_t nominal_start =
            (
                history_write +
                43200u -
                capture_length
            )
            %
            43200u;


        next_loop_start =
            FindBestCaptureStart(
                history,
                nominal_start,
                next_loop_period,
                next_loop_seam
            );


        next_loop_index =
            next_loop_seam;
    }


    void StartRateCrossfade(
        uint8_t rate_index,
        float quarter_note_ms,
        uint32_t history_write,
        const float* history)
    {
        ConfigureNextHead(
            rate_index,
            quarter_note_ms,
            history_write,
            history
        );


        rate_crossfade_pos = 0;


        rate_crossfade_samples =
            static_cast<uint32_t>(
                SAMPLE_RATE *
                LOOPER_RATE_CHANGE_XFADE_MS /
                1000.0f
            );


        if(rate_crossfade_samples < 32u)
            rate_crossfade_samples = 32u;


        rate_crossfade_active = true;
    }


    void ApplyKickQuantizedCommand(
        uint32_t command,
        float quarter_note_ms,
        uint32_t history_write,
        const float* history)
    {
        uint8_t action =
            static_cast<uint8_t>(
                command &
                0xFFu
            );


        uint8_t rate_index =
            static_cast<uint8_t>(
                (
                    command >>
                    8
                ) &
                0xFFu
            );


        if(action == QUANT_FX_ENABLE)
        {
            if(!active)
            {
                ConfigureCurrentHead(
                    rate_index,
                    quarter_note_ms,
                    history_write,
                    history
                );


                active = true;
                engage_mix = 0.0f;
            }
            else if(rate_index !=
                    latched_rate_index)
            {
                StartRateCrossfade(
                    rate_index,
                    quarter_note_ms,
                    history_write,
                    history
                );
            }


            desired_enabled = true;
            PERF_QUANT_LOOPER_ENABLED = true;
        }
        else if(action == QUANT_FX_RATE_CHANGE)
        {
            if(!active)
            {
                ConfigureCurrentHead(
                    rate_index,
                    quarter_note_ms,
                    history_write,
                    history
                );


                active = true;
                engage_mix = 0.0f;
            }
            else if(rate_index !=
                    latched_rate_index)
            {
                StartRateCrossfade(
                    rate_index,
                    quarter_note_ms,
                    history_write,
                    history
                );
            }


            desired_enabled = true;
            PERF_QUANT_LOOPER_ENABLED = true;
        }
        else if(action == QUANT_FX_DISABLE ||
                action == QUANT_FX_FORCE_DISABLE)
        {
            desired_enabled = false;
            rate_crossfade_active = false;
            PERF_QUANT_LOOPER_ENABLED = false;
        }
    }


    void OnQuarter(float quarter_note_ms)
    {
        (void)quarter_note_ms;
    }


    float ReadLoopHead(
        const float* history,
        uint32_t start,
        uint32_t period,
        uint32_t seam,
        uint32_t& index)
    {
        if(
            period == 0u ||
            seam < 2u
        )
        {
            return 0.0f;
        }


        uint32_t capture_length =
            period +
            seam;


        /*
         * Normal loop data occupies:
         *
         *     index seam ... capture_length-1
         *
         * The final 'seam' samples begin at index=period.
         */
        float output;


        if(index < period)
        {
            /*
             * Ordinary playback region.
             */
            output =
                history[
                    (
                        start +
                        index
                    )
                    %
                    43200u
                ];


        }
        else
        {
            /*
             * CLICK-SAFE WRAP.
             *
             * tail:
             *     last seam samples of the nominal loop
             *
             * head:
             *     pre-roll samples immediately BEFORE the nominal
             *     loop start
             *
             * At the final overlap sample output approaches pre-roll
             * sample seam-1. The next playback sample is index=seam,
             * which is the next adjacent historical sample: the actual
             * loop start.
             */
            uint32_t x =
                index -
                period;


            float tail =
                history[
                    (
                        start +
                        index
                    )
                    %
                    43200u
                ];


            float head =
                history[
                    (
                        start +
                        x
                    )
                    %
                    43200u
                ];


            float t =
                static_cast<float>(
                    x
                )
                /
                static_cast<float>(
                    seam -
                    1u
                );


            t =
                SmoothstepAdded(
                    Clamp01Added(
                        t
                    )
                );


            output =
                tail *
                (
                    1.0f -
                    t
                )
                +
                head *
                t;


            /*
             * IMPORTANT DE-CLICK FIX:
             *
             * Do not filter only the seam. The old seam-local LPF altered
             * the final overlap sample, then the next sample jumped back to
             * raw/unfiltered loop audio. That recreated a discontinuity.
             *
             * The smoothstep overlap already lands exactly on the sample
             * immediately before the actual loop start, so the following
             * raw sample is naturally contiguous.
             */
        }


        index++;


        if(index >= capture_length)
        {
            /*
             * The pre-roll samples 0..seam-1 were already consumed by
             * the overlap, so continue at the ACTUAL loop start.
             */
            index =
                seam;
        }


        return output;
    }


    float Process(
        float input,
        const float* history)
    {
        if(!active)
            return input;


        float old_loop =
            ReadLoopHead(
                history,
                loop_start,
                loop_period,
                loop_seam,
                loop_index
            );


        float looped =
            old_loop;


        if(rate_crossfade_active)
        {
            float new_loop =
                ReadLoopHead(
                    history,
                    next_loop_start,
                    next_loop_period,
                    next_loop_seam,
                    next_loop_index
                );


            float t =
                static_cast<float>(
                    rate_crossfade_pos
                )
                /
                static_cast<float>(
                    rate_crossfade_samples
                );


            t =
                SmoothstepAdded(
                    Clamp01Added(
                        t
                    )
                );


            /*
             * Old complete loop engine -> new complete loop engine.
             *
             * Neither side is restarted during this fade and there is
             * never an intermediate dry gap.
             */
            looped =
                old_loop *
                (
                    1.0f -
                    t
                )
                +
                new_loop *
                t;


            rate_crossfade_pos++;


            if(rate_crossfade_pos >=
               rate_crossfade_samples)
            {
                latched_rate_index =
                    next_rate_index;

                loop_start =
                    next_loop_start;

                loop_period =
                    next_loop_period;

                loop_seam =
                    next_loop_seam;

                loop_index =
                    next_loop_index;

                rate_crossfade_active = false;
            }
        }


        float target =
            desired_enabled
            ? 1.0f
            : 0.0f;


        /*
         * Precomputed 48 kHz fade coefficients. Render with the CURRENT
         * mix before stepping it so the first sample after arming is
         * exactly dry.
         */
        float fade_alpha =
            desired_enabled
            ? 0.00433087f   /* 24 ms */
            : 0.00519479f;  /* 20 ms */


        /*
         * Smooth dry -> sampled-loop transition.
         */
        float output =
            input +
            (
                looped -
                input
            )
            *
            engage_mix;


        engage_mix +=
            (
                target -
                engage_mix
            )
            *
            fade_alpha;


        if(engage_mix < 0.000001f)
            engage_mix = 0.0f;


        if(engage_mix > 0.999999f)
            engage_mix = 1.0f;


        if(
            !desired_enabled &&
            engage_mix <= 0.000001f
        )
        {
            active = false;

            loop_start = 0;
            loop_period = 0;
            loop_seam = 0;
            loop_index = 0;

            rate_crossfade_active = false;
        }


        return output;
    }
};



/* ============================================================
   EXTERNAL-INPUT DJ HIGH-PASS
   ============================================================ */

/*
 * DO NOT REINTRODUCE AN ONSET BYPASS HERE.
 *
 * This used to hold the kick path DRY for the first 4 ms of every hit
 * (keyed on a per-hit age counter reset on every trigger) and crossfade
 * into the HPF over the next 12 ms. It assumed the kick starts from silence.
 * Whenever the previous hit was still sounding - DECAY INF, any overlap - it
 * snapped from the filtered signal back to the dry one in a single sample,
 * and even at the 24 Hz minimum cutoff the phase shift makes that a large
 * step. It was the loud click heard as soon as the HPF was engaged.
 *
 * The SVF is primed to the current input on enable and runs continuously, so
 * there is nothing for a bypass to protect against.
 */
struct AddedDjHighpass
{
    float ic1eq = 0.0f;
    float ic2eq = 0.0f;

    float position = 0.0f;
    float position_smoothed = 0.0f;

    /*
     * Cached TPT coefficients.
     */
    float cached_g = 0.001f;
    float cached_k = 1.41421356f;
    float cached_a1 = 1.0f;

    uint32_t coeff_counter = 0;

    bool was_requested = false;

    AddedSmoothWet wet;


    void Reset()
    {
        ic1eq = 0.0f;
        ic2eq = 0.0f;

        position = 0.0f;
        position_smoothed = 0.0f;

        cached_g = 0.001f;
        cached_k = 1.41421356f;
        cached_a1 = 1.0f;

        coeff_counter = 0;
        was_requested = false;

        wet.Reset();
    }


    void UpdateCoefficients(float p)
    {
        float cutoff =
            24.0f *
            powf(
                11500.0f /
                24.0f,
                p
            );


        /*
         * Non-ringing performance HPF.
         */
        float q =
            0.707f +
            0.10f *
            SmoothstepAdded(
                p
            );


        cached_g =
            tanf(
                PI *
                cutoff /
                SAMPLE_RATE
            );


        if(cached_g > 5.0f)
            cached_g = 5.0f;


        cached_k =
            1.0f /
            q;


        cached_a1 =
            1.0f /
            (
                1.0f +
                cached_g *
                (
                    cached_g +
                    cached_k
                )
            );
    }


    float Process(
        float input)
    {
        bool requested =
            PERF_DJ_HPF_ENABLED &&
            macro_fx_value_hpf > 0.001f;


        /*
         * TRUE BYPASS:
         *
         * Once the crossfade is fully dry there is no reason to evaluate
         * an inaudible SVF or tanf().
         */
        if(!requested &&
           wet.wet <= 0.000001f)
        {
            was_requested = false;

            /*
             * Keep only a trivial prime value for the next enable.
             */
            ic1eq = 0.0f;
            ic2eq = input;

            position_smoothed = 0.0f;

            return input;
        }


        float target =
            requested
            ? Clamp01Added(
                  position
              )
            : 0.0f;


        /*
         * 30 ms smoothing coefficient at 48 kHz, precomputed to avoid a
         * control-rate expf() on every sample.
         */
        constexpr float smooth_a =
            0.99653381f;


        position_smoothed =
            target +
            (
                position_smoothed -
                target
            ) *
            smooth_a;


        float p =
            Clamp01Added(
                position_smoothed
            );


        /*
         * On the first requested sample, initialise the integrators close
         * to the current waveform rather than waking from zero.
         */
        if(requested &&
           !was_requested)
        {
            ic1eq = 0.0f;
            ic2eq = input;

            coeff_counter =
                DJ_FILTER_COEFF_UPDATE_SAMPLES;
        }


        was_requested =
            requested;


        if(coeff_counter >=
           DJ_FILTER_COEFF_UPDATE_SAMPLES)
        {
            UpdateCoefficients(
                p
            );

            coeff_counter = 0;
        }
        else
        {
            coeff_counter++;
        }


        float v1 =
            cached_a1 *
            (
                ic1eq +
                cached_g *
                (
                    input -
                    ic2eq
                )
            );


        float v2 =
            ic2eq +
            cached_g *
            v1;


        ic1eq =
            2.0f *
            v1 -
            ic1eq;


        ic2eq =
            2.0f *
            v2 -
            ic2eq;


        float high =
            input -
            cached_k *
            v1 -
            v2;


        float filtered =
            wet.Process(
                input,
                high,
                requested,
                35.0f
            );


        return filtered;
    }
};

/* ============================================================
   MACRO 4 — THE BPF: A RESONANT BANK AFTER THE DISTORTION
   ============================================================

   The audible BPF of 12 September (bcf557a), restored, and the only BPF:
   nothing sits in front of the distortion, so with BPF MIX at 0 the
   layers change nothing. The bank filters what comes out of the
   distortion stage, so the bands colour the distorted tail and not only
   the strike. Per layer, as it was then:

       source  = SoftClip(feed * 1.80)
       band    = band-pass(source), Q 1.7 at 115 Hz rising to 5.2
       band    = SoftClip(band * (2.70 + 0.30 i))
       level   = (0.31 + 0.055 i) * BPF MIX * count * mids * tilt

   BPF MIX is CC75, 0..8x, 4x by default. tilt weights a layer by its
   frequency (x0.40 at 115 Hz, x1.85 at 3.2 kHz) so a low layer stays off
   the punch and sub; count is x0.89 for two layers and x0.80 for three;
   mids takes 10 % off between about 500 Hz and 1.8 kHz. The sum is ADDED
   to the kick, so it cannot cut anything, and both soft clips bound it.

   The feed is the kick as it leaves the distortion stage, high-passed by
   two poles at 120 Hz as the distortion's return was then, with the
   kick's settled fundamental notched out. The bank then was fed the
   punch and the distortion's return but never the sub lane; the kick is
   one oscillator now, so the notch is what keeps the sub out, and with
   no model the bank acts on the strike only, as it did. Only this feed
   is filtered: neither kick layer is.

   The filters are TPT state-variable band-passes (k * band, unity peak
   gain). Each centre glides to its target in 5 ms and the coefficients
   are recomputed at 1 kHz and ramped per sample across each 1 ms, so the
   pad 13 sweep does not zipper. Layer count 0 or BPF MIX 0 is an exact
   bypass: the bank returns 0 and is not run.
   ============================================================ */
static inline float FastLog2(float x);
// tan(x) without sinf/cosf for the angles a band centre can have (below
// 0.5 rad is 7.6 kHz; error under 5e-6 there).
static inline float BankTan(float x)
{
    if(x > 0.5f) return sinf(x) / cosf(x);
    const float x2 = x * x;
    return x * (1.f + x2 * (0.33333333f + x2 * (0.13333333f + x2 * (0.05396825f + x2 * 0.02186949f))));
}
// Samples for which a BPF centre still glides at the knob's pace (set to
// BPF_KNOB_HOLD_SAMPLES by the frequency CCs, cleared by whatever else moves
// the centre). Counted down a block at a time, the same work in every block.
static volatile uint16_t macro_bpf_knob_glide_samples[3] = {0, 0, 0};
static constexpr uint16_t BPF_KNOB_HOLD_SAMPLES = 12000;   // 250 ms
#ifndef KICK_BPF_KNOB_GLIDE_MS
#define KICK_BPF_KNOB_GLIDE_MS 40.0f
#endif
struct MacroBpfReturnBank
{
    // 1 ms / the knob's glide time (a pad or the LFO: 1 ms / 5 ms).
    static constexpr float BPF_KNOB_GLIDE_A = 1.0f / KICK_BPF_KNOB_GLIDE_MS;
    struct Band
    {
        float ic1 = 0.f, ic2 = 0.f;
        float a1 = 0.f, a2 = 0.f, a3 = 0.f, k = 0.f;
        float d1 = 0.f, d2 = 0.f, d3 = 0.f, dk = 0.f;
        float t1 = 0.f, t2 = 0.f, t3 = 0.f, tk = 0.f;
        unsigned ramp = 0;      // samples left of the move to t1..tk
        void Clear(){ ic1 = ic2 = 0.f; }
        void Target(float hz, float q, bool snap, unsigned ramp)
        {
            const float half_w = PI * ClampAdded(hz, 20.f, 0.45f * SAMPLE_RATE) / SAMPLE_RATE;
            const float g = BankTan(half_w);
            tk = 1.f / q;
            t1 = 1.f / (1.f + g * (g + tk)); t2 = g * t1; t3 = g * t2;
            if(snap){ a1 = t1; a2 = t2; a3 = t3; k = tk; d1 = d2 = d3 = dk = 0.f; this->ramp = 0; return; }
            const float inv = 1.f / float(ramp);
            d1 = (t1 - a1) * inv; d2 = (t2 - a2) * inv; d3 = (t3 - a3) * inv; dk = (tk - k) * inv;
            this->ramp = ramp;
        }
        void Step(bool last)
        {
            if(last){ a1 = t1; a2 = t2; a3 = t3; k = tk; d1 = d2 = d3 = dk = 0.f; }
            else { a1 += d1; a2 += d2; a3 += d3; k += dk; }
        }
        float Process(float x)
        {
            const float v3 = x - ic2;
            const float v1 = a1 * ic1 + a2 * v3;
            const float v2 = ic2 + a2 * ic1 + a3 * v3;
            ic1 = 2.f * v1 - ic1;
            ic2 = 2.f * v2 - ic2;
            return k * v1;
        }
    };
    Band bands[3];
    float current_hz[3] = {330.f, 700.f, 1450.f};
    float configured_hz[3] = {};
    uint32_t coefficient_updates = 0;   // centres moved (for the tests)
    uint32_t tunes = 0;                 // bands tuned in Update() (for the tests)
    float layer_gain[3] = {}, layer_tilt[3] = {1.f, 1.f, 1.f}, layer_mids[3] = {1.f, 1.f, 1.f};
    float feed_hp_1 = 0.f, feed_hp_2 = 0.f;
    Biquad feed_notch;
    float notch_hz = 0.f;
    float count_gain = 1.f;     // level trim for the number of layers, smoothed
    unsigned turn = 0;          // the band Update() tunes next
    bool idle = true;
    // Two poles at 120 Hz: expf(-2*pi*120/48000).
    static constexpr float FEED_HP_POLE_A = 0.98441477f;
    // The feed's level into the first soft clip and the bank's level in
    // the kick, set so that three layers at 330/700/1450 Hz, BPF MIX 4x,
    // do to a full-Mackie tail what the bank did then (see
    // test/daisy_kick_low_end/return_bank.cpp).
    static constexpr float FEED_GAIN = 2.0f;
    static constexpr float RETURN_LEVEL = 0.25f;
    // Called on every kick trigger with the settled fundamental.
    void SetFundamental(float hz)
    {
        hz = ClampAdded(hz, 24.0f, 120.0f);
        if(fabsf(hz - notch_hz) < 0.01f) return;
        notch_hz = hz;
        feed_notch.SetNotch(hz, CHARACTER_FUNDAMENTAL_NOTCH_Q);
    }
    void ClearFeed(){ feed_hp_1 = feed_hp_2 = 0.f; feed_notch.Reset(); }

    // ~0 below 500 Hz, 1 through the central mids, 0 again above 1.8 kHz.
    static float MidWindow(float hz)
    {
        const float rise = SmoothstepAdded(Clamp01Added((hz - 500.f) / 200.f));
        const float fall = 1.f - SmoothstepAdded(Clamp01Added((hz - 1400.f) / 400.f));
        return Clamp01Added(rise * fall);
    }
    void Tune(int i, float hz, bool snap, unsigned ramp = 1)
    {
        // Position on a log axis from 115 Hz to 3.2 kHz: log2(hz / 115) over
        // log2(3200 / 115) = 4.79844.
        const float normalized =
            Clamp01Added(FastLog2(hz * (1.f / 115.f)) * (1.f / 4.79844f));
        const float mids = MidWindow(hz);
        float q = (1.70f + normalized * 2.60f + float(i) * 0.30f) * (1.f - mids * 0.10f);
        if(q > 5.20f) q = 5.20f;
        layer_tilt[i] = 0.40f + normalized * 1.45f;
        layer_mids[i] = 1.f - mids * 0.10f;
        bands[i].Target(hz, q, snap, ramp);
        configured_hz[i] = hz;
    }
    // Starts settled on the current targets: no glide or ramp follows.
    void Reset()
    {
        for(int i = 0; i < 3; ++i)
        {
            bands[i].Clear(); layer_gain[i] = 0.f;
            current_hz[i] = macro_bpf_target_hz[i];
            Tune(i, current_hz[i], true);
        }
        ClearFeed();
        if(notch_hz == 0.f) SetFundamental(55.f);
        count_gain = CountGain(macro_bpf_layer_count_latched);
        turn = 0;
        idle = true;
    }
    static float CountGain(int count){ return count >= 3 ? 0.80f : (count == 2 ? 0.89f : 1.0f); }
    /* Called once a block. Each centre glides to its target: in 5 ms for a
     * pad or the LFO, slower while the knob is moving (see BPF_KNOB_GLIDE_A).
     *
     * At most one band is tuned per block, the three in turn, and its
     * coefficients move to the new values over the three blocks until its
     * next turn. A settled band is not tuned, and a bank that is adding
     * nothing is not tuned at all.
     *
     * The bank first re-tuned all moving bands together once a millisecond,
     * heard or not, then every moving band in every block (three bands'
     * worth when a pad moved all three). Extra work in a block makes it
     * finish later, and a block that finished after the output converter
     * had started on it was played with a stale sample (output_handover.h):
     * that was the noise of turning the knob. The handover removes that;
     * this keeps the extra work to a third of what it was. (For a day it
     * tuned one band in every block, settled or not, to make the work
     * constant: 2 % of the processor for nothing once the handover was in.) */
    void Update(unsigned samples = 8)
    {
        for(int i = 0; i < 3; ++i)
        {
            const unsigned left = macro_bpf_knob_glide_samples[i];
            macro_bpf_knob_glide_samples[i] = uint16_t(left > samples ? left - samples : 0u);
        }
        if(idle)
        {
            // Silent: follow the targets for free; Process() tunes the
            // bands once when the bank is next heard.
            for(int i = 0; i < 3; ++i) current_hz[i] = macro_bpf_target_hz[i];
            return;
        }
        const int i = int(turn);
        turn = (turn + 1u) % 3u;
        const unsigned span = 3u * samples;   // until this band's next turn
        const float target = macro_bpf_target_hz[i];
        if(current_hz[i] == target && configured_hz[i] == target) return;
        if(current_hz[i] != target)
        {
            // 1 - exp(-x) for x = time since the last turn / glide time, as
            // x / (1 + x/2).
            const float x = float(span) * (1.f / 48.f) *
                (macro_bpf_knob_glide_samples[i] ? BPF_KNOB_GLIDE_A : .2f);
            current_hz[i] += (target - current_hz[i]) * (x / (1.f + .5f * x));
            // Land exactly, but only from very close: a target that creeps
            // every block (a slow sweep) must not be caught up in one step.
            if(fabsf(target - current_hz[i]) < target * .000002f) current_hz[i] = target;
            ++coefficient_updates;
        }
        Tune(i, current_hz[i], false, span);
        ++tunes;
    }
    // Returns what to add to the kick.
    float Process(float feed, float mix)
    {
        const int count = macro_bpf_layer_count_latched;
        if(mix <= 0.f || (count == 0 && layer_gain[0] == 0.f &&
                          layer_gain[1] == 0.f && layer_gain[2] == 0.f))
        {
            if(!idle)
            {
                for(int i = 0; i < 3; ++i){ bands[i].Clear(); layer_gain[i] = 0.f; }
                ClearFeed();
                idle = true;
            }
            return 0.f;
        }
        if(idle)
        {
            // Heard again: the centres are on their targets (Update), tune
            // any band that moved while the bank was silent.
            for(int i = 0; i < 3; ++i) Tune(i, current_hz[i], true);
            count_gain = CountGain(count);
            idle = false;
        }
        feed = HighPassFixedPole(feed, FEED_HP_POLE_A, feed_hp_1);
        feed = HighPassFixedPole(feed, FEED_HP_POLE_A, feed_hp_2);
        feed = feed_notch.Process(feed);
        const float source = SoftClip(feed * (FEED_GAIN * 1.80f));
        constexpr float layer_smooth_a = 0.99135701f; // ~2.4 ms
        // The trim for the number of layers moves with the layers: it
        // stepped, a 1 to 2 dB jump in the bank's level (a click) whenever
        // the count changed.
        const float count_target = CountGain(count);
        count_gain = count_target + (count_gain - count_target) * layer_smooth_a;
        float added = 0.f;
        for(int i = 0; i < 3; ++i)
        {
            if(bands[i].ramp){ bands[i].Step(bands[i].ramp == 1); --bands[i].ramp; }
            const float target = i < count ? 1.f : 0.f;
            layer_gain[i] = target + (layer_gain[i] - target) * layer_smooth_a;
            if(target == 0.f && layer_gain[i] < .0001f)
            {
                if(layer_gain[i] != 0.f){ layer_gain[i] = 0.f; bands[i].Clear(); }
                continue;
            }
            float band = bands[i].Process(source);
            band = SoftClip(band * (2.70f + float(i) * 0.30f));
            added += band * layer_gain[i] * (0.31f + float(i) * 0.055f) *
                     layer_mids[i] * layer_tilt[i];
        }
        added *= mix * count_gain * RETURN_LEVEL;
        if(isfinite(added)) return added;
        for(Band& band : bands) band.Clear();
        ClearFeed();
        return 0.f;
    }
};
static MacroBpfReturnBank macro_bpf_return_bank;

// Symmetric 97-tap anti-imaging/anti-alias FIR at 192 kHz. Coefficients are
// generated by test/daisy_kick_low_end/design_oversampling.py. Each filter
// delays 12 base-rate samples; the round trip delays exactly 24 samples.
#include "mackie_fir.h"
struct MackieOversampling
{
    float input_history[50] = {}, output_history[194] = {};
    int input_pos=0, output_pos=0;
    void Reset(){ *this=MackieOversampling(); }
    // Clears only the decimator, keeping the interpolator primed.
    void ClearOutput(){ for(float& h:output_history)h=0.f; output_pos=0; }
    void Push(float x){ if(--input_pos<0)input_pos=24; input_history[input_pos]=input_history[input_pos+25]=x; }
    // Both filters keep four independent partial sums: one running sum
    // chains every multiply-accumulate behind the one before it, which on
    // the Seed cost about as much as the arithmetic itself.
    float Upsample(int phase)
    {
        // Taps phase, phase+4, ...: 24 of them, plus tap 96 on phase 0.
        const float* h=input_history+input_pos;
        const float* c=MACKIE_FIR+phase;
        float a0=0.f,a1=0.f,a2=0.f,a3=0.f;
        for(int j=0;j<24;j+=4)
        {
            a0+=c[4*j]*h[j];
            a1+=c[4*j+4]*h[j+1];
            a2+=c[4*j+8]*h[j+2];
            a3+=c[4*j+12]*h[j+3];
        }
        float y=(a0+a1)+(a2+a3);
        if(phase==0)y+=MACKIE_FIR[96]*h[24];
        return 4.f*y; // interpolation gain once; power-of-two scaling is exact
    }
    float Downsample(float x, bool emit)
    {
        if(--output_pos<0)output_pos=96;
        output_history[output_pos]=output_history[output_pos+97]=x;
        if(!emit)return 0.f;
        // Symmetric taps: 49 multiplies instead of 97.
        const float* h=output_history+output_pos;
        float a0=MACKIE_FIR[48]*h[48],a1=0.f,a2=0.f,a3=0.f;
        for(int k=0;k<48;k+=4)
        {
            a0+=MACKIE_FIR[k]*(h[k]+h[96-k]);
            a1+=MACKIE_FIR[k+1]*(h[k+1]+h[95-k]);
            a2+=MACKIE_FIR[k+2]*(h[k+2]+h[94-k]);
            a3+=MACKIE_FIR[k+3]*(h[k+3]+h[93-k]);
        }
        return (a0+a1)+(a2+a3);
    }
};
struct CharacterAlignment
{
    float history[48] = {}; int pos=0, delay=48;
    void Reset(int samples=48){ *this=CharacterAlignment(); delay=samples<1?1:samples>48?48:samples; }
    float Process(float x){float y=history[pos];history[pos]=x;if(++pos==delay)pos=0;return y;}
};
// The clean kick that is mixed back in behind the distortion, delayed by
// the same 48 samples as the distorted path.
static CharacterAlignment clean_alignment;
// The RAT's own 4x interpolator/decimator (zero-initialised, so it stays in
// .bss: inside MacroCharacterProcessor it would be stored in FLASH).
static MackieOversampling rat_oversampling;
static RatKneeAdaa rat_knee;

/* ============================================================
   KICK OUTPUT STAGE
   ============================================================

   End of the kick bus, after reverb / dub echo and the overlay voice:

     KickBusCompressor     SSL-bus-style feed-forward VCA compressor (CC68
                           amount = threshold, CC69 enable). Its gain is a
                           smoothed control signal, so the VCA multiply is
                           not a waveshaper and needs no oversampling.
     x OUTPUT_KICK_TRIM, x KICK GAIN (CC53): the kick is finished here
     ExtSidechainCompressor  mixes EXT IN in, ducked by that finished kick
                           heard through SC HPF; KICK GAIN does not change
                           the input's level
   Nothing follows the mix: no limiter, no soft ceiling, no delay. A sample
   past full scale is clipped flat (OutputClip counts them).
   ============================================================ */

// Float-only log2/exp2 for the gain computers (|error| < 0.001 dB), so no
// double-precision libm and no per-sample powf/logf.
static inline float FastLog2(float x)
{
    union { float f; uint32_t i; } v;
    v.f = x;
    const float exponent = float(int32_t((v.i >> 23) & 255u) - 127);
    v.i = (v.i & 0x007fffffu) | 0x3f800000u;
    const float m = v.f - 1.0f;
    return exponent + m * (1.4380732f + m * (-0.6747667f +
                           m * (0.3170007f - m * 0.0803073f)));
}
static inline float FastExp2(float x)
{
    x = ClampAdded(x, -60.0f, 30.0f);
    const float whole = floorf(x), f = x - whole;
    union { float f; uint32_t i; } v;
    v.i = uint32_t(int32_t(whole) + 127) << 23;
    return v.f * (1.0f + f * (0.6929957f + f * (0.2415656f +
                              f * (0.0517523f + f * 0.0136865f))));
}

// All levels in log2 units (1 = 6.02 dB). Zero member defaults keep it in
// .bss; nothing here needs a non-zero start value.
struct KickBusCompressor
{
    static constexpr float RATIO = 4.0f;
    static constexpr float SLOPE = 1.0f - 1.0f / RATIO;
    static constexpr float KNEE = 1.0f;                       // 6 dB soft knee
    static constexpr float THRESHOLD_RANGE = 24.0f / 6.0206f;  // amount 1 = -24 dBFS
    // Auto makeup: the static curve's reduction at -7 dBFS (the default
    // kick's body), partly restored and capped at +6 dB, so switching it in
    // stays roughly level-matched without driving every strike into the
    // output limiter.
    static constexpr float MAKEUP_REFERENCE = -7.0f / 6.0206f;
    static constexpr float MAKEUP_FRACTION = 1.0f;
    static constexpr float MAKEUP_MAX = 6.0f / 6.0206f;
    static constexpr uint32_t BUCKET_SAMPLES = 432;           // 3 x 9 ms peak buckets
    static constexpr float ATTACK_A = 0.0013879f;             // 15 ms
    static constexpr float RELEASE_A = 0.0002083f;            // 100 ms
    static constexpr float SLOW_ATTACK_A = 0.0000139f;        // 1.5 s
    static constexpr float SLOW_RELEASE_A = 0.0000139f;       // 1.5 s
    static constexpr float AMOUNT_A = 0.001f;                 // ~20 ms
    static constexpr float MIX_STEP = 1.0f / 480.0f;          // 10 ms engage
    static constexpr float LEVEL_STEP = 0.0415f;              // 0.25 dB
    float peak[3];
    uint32_t bucket_age;
    int bucket;
    float amount, mix, fast_reduction, slow_reduction, gain, level;
    void Reset() { *this = KickBusCompressor(); gain = 1.0f; level = -20.0f; }
    // Static curve: gain reduction (log2 units) for a level `over` the
    // threshold, 4:1 with a 6 dB quadratic knee.
    static float Reduction(float over)
    {
        if(over <= -0.5f * KNEE) return 0.0f;
        if(over < 0.5f * KNEE)
        {
            const float k = over + 0.5f * KNEE;
            return SLOPE * k * k / (2.0f * KNEE);
        }
        return SLOPE * over;
    }
    float Process(float x, float amount_target, bool enabled)
    {
        amount_target = Clamp01Added(amount_target);
        const bool on = enabled && amount_target > 0.001f;
        mix += ClampAdded((on ? 1.0f : 0.0f) - mix, -MIX_STEP, MIX_STEP);
        // Exact bypass. The detector keeps running while an amount is set,
        // so switching it in never meets a cold envelope.
        if(mix <= 0.0f && amount_target <= 0.001f)
        {
            amount = 0.0f; fast_reduction = slow_reduction = 0.0f;
            level = -20.0f;
            // No peak from before the bypass may steer the gain afterwards.
            peak[0] = peak[1] = peak[2] = 0.0f;
            bucket_age = 0;
            return x;
        }
        amount += (amount_target - amount) * AMOUNT_A;
        // Level: the largest peak of the last 18-27 ms (three 9 ms buckets),
        // longer than half a period of a 30 Hz kick, so the detector does
        // not ripple at the fundamental.
        const float magnitude = fabsf(x);
        if(++bucket_age >= BUCKET_SAMPLES)
        {
            bucket_age = 0;
            bucket = bucket == 2 ? 0 : bucket + 1;
            peak[bucket] = 0.0f;
        }
        if(magnitude > peak[bucket]) peak[bucket] = magnitude;
        const float envelope = fmaxf(fmaxf(peak[0], peak[1]), fmaxf(peak[2], 1e-6f));
        // The detected level moves in steps of at least 0.25 dB: a steady
        // tone's sampled peaks differ slightly between windows, and tracking
        // that would modulate it (the attack/release smooth each step).
        const float detected = FastLog2(envelope);
        if(fabsf(detected - level) > LEVEL_STEP) level = detected;
        const float threshold = -amount * THRESHOLD_RANGE;
        const float target = Reduction(level - threshold);
        // Smoothed gain computer: a 15 ms attack lets the strike through;
        // release is programme dependent (SSL "auto"): 100 ms after single
        // hits, while a slow path (1.5 s up, 1.5 s down) tracks sustained
        // compression and holds the gain steady under dense material.
        fast_reduction += (target - fast_reduction) *
            (target > fast_reduction ? ATTACK_A : RELEASE_A);
        slow_reduction += (fast_reduction - slow_reduction) *
            (fast_reduction > slow_reduction ? SLOW_ATTACK_A : SLOW_RELEASE_A);
        const float reduction = fmaxf(fast_reduction, slow_reduction);
        const float makeup = fminf(MAKEUP_MAX,
            MAKEUP_FRACTION * Reduction(MAKEUP_REFERENCE - threshold));
        gain = FastExp2(makeup - reduction);
        if(mix <= 0.0f) return x;
        const float wet = mix >= 1.0f ? 1.0f : SmoothstepAdded(mix);
        return x * (1.0f + (gain - 1.0f) * wet);
    }
};
static KickBusCompressor kick_bus_compressor;

/* EXT IN sidechain compressor (ExtInProtocol.h, CC11..17).
 *
 * The audio input, ducked by the kick: the detector hears only the kick (the
 * key), the gain is applied only to the input. The kick is never processed
 * here. Off (the power-on state) with LEVEL at 0 dB the gain is exactly 1 and
 * the input passes bit for bit.
 *
 * What the detector hears decides how the ducking feels, so it is built for
 * a kick that may be long, low and distorted:
 *
 *   SC HPF     the key goes through a 12 dB/octave high-pass first. The punch
 *              of a kick is its sweep, well above the note it settles on; the
 *              sub under it is the part that would otherwise hold the input
 *              down from one hit to the next. AUTO (the default) puts the
 *              high-pass 3 times above the kick's note (extin::ScHpfAutoHz),
 *              which takes 19 dB off the settled fundamental; the knob sets
 *              it by hand from 40 Hz to 2 kHz.
 *   level      the power of the filtered key over the last 18..27 ms (three
 *              9 ms buckets), so the gain does not ripple at the kick's
 *              pitch. Power and not peak: a distorted tail gets through the
 *              high-pass as one spike per edge, as tall as the hit itself but
 *              with a fraction of its energy, and only the energy tells the
 *              two apart. Power alone would be 10 ms late on a hit, so for a
 *              kick's first 15 ms (fading over 5 more) the largest peak is
 *              read as well and the louder of the two counts. The scale is a
 *              sine's peak either way.
 *   sustain    the level's average over about half a second. The threshold
 *              is never lower than 3 dB above it, so a kick that never dies
 *              away (DECAY at its top, a distortion on) cannot hold the input
 *              down: whatever is steady stops counting and only the hit above
 *              it ducks. With a short kick the average is far below DEPTH and
 *              changes nothing.
 *   curve      DEPTH is the threshold, RATIO the slope, 6 dB soft knee
 *   ballistics ATTACK and RELEASE smooth the gain reduction in dB
 *
 * The gain computer runs once in every audio block (every 2 samples), so
 * every block does the same amount of work. It used to run every 16 samples
 * to save time: 120 to 180 cycles in one block out of eight, a burst of work
 * 3000 times a second, whether the compressor was on or off. Work in bursts
 * at an audible rate reaches this board's analogue output as noise (see
 * MacroBpfReturnBank::Update), and at the bench the input was much cleaner
 * with the stage bypassed. test/ext_in/sidechain.cpp holds it even.
 */
struct ExtSidechainCompressor
{
    static constexpr uint32_t CONTROL_SAMPLES = AUDIO_BLOCK_SIZE;
    static constexpr uint32_t BUCKET_TICKS = 432 / CONTROL_SAMPLES;   // 9 ms
    static constexpr float KNEE = 1.0f;                     // 6 dB, in log2 units
    static constexpr float SUSTAIN_MARGIN = 0.5f;           // 3 dB, in log2 units
    // One tick / 500 ms.
    static constexpr float SUSTAIN_A = float(CONTROL_SAMPLES) / (0.5f * SAMPLE_RATE);
    // Quieter than this is silence to the sustain average (the lowest
    // threshold is -48 dBFS), so it finds a long kick within a second or two.
    static constexpr float LEVEL_FLOOR = -10.0f;            // -60 dBFS, log2 units
    static constexpr uint32_t ONSET_SAMPLES = 720, ONSET_FADE_SAMPLES = 240;
    // Settings, written by the MIDI handler.
    volatile bool on = false;
    volatile float threshold = 0.0f;                        // log2 of full scale
    volatile float slope = 0.75f, attack_a = 0.15f, release_a = 0.0022f;
    volatile float level = 1.0f;
    volatile float hpf_hz = 0.0f;                           // 0: AUTO
    // State, audio callback only.
    float kick_hz = 55.0f, tuned_hz = 0.0f;
    float a1 = 1.0f, a2 = 0.0f, a3 = 0.0f, ic1 = 0.0f, ic2 = 0.0f;
    float peak[3] = {0.0f, 0.0f, 0.0f}, block_peak = 0.0f;
    float power[3] = {0.0f, 0.0f, 0.0f}, block_power = 0.0f;
    uint32_t tick = 0, bucket_age = 0;
    int bucket = 0;
    float key_level = LEVEL_FLOOR, sustain = LEVEL_FLOOR;   // log2 units
    float reduction = 0.0f;                                 // log2 units, >= 0
    float gain = 1.0f, gain_goal = 1.0f, gain_step = 0.0f;
    uint32_t control_runs = 0;                              // for the tests
    void Reset()
    {
        peak[0] = peak[1] = peak[2] = block_peak = 0.0f;
        power[0] = power[1] = power[2] = block_power = 0.0f;
        ic1 = ic2 = 0.0f;
        tick = bucket_age = 0; bucket = 0;
        key_level = sustain = LEVEL_FLOOR;
        reduction = 0.0f;
        gain = gain_goal = level; gain_step = 0.0f;
        Tune();
    }
    void SetAttackMs(float ms) { attack_a = Coefficient(ms); }
    void SetReleaseMs(float ms) { release_a = Coefficient(ms); }
    // Called on every kick trigger with the note the kick settles on.
    void SetFundamental(float hz) { kick_hz = hz; }
    static float Coefficient(float ms)
    {
        return -expm1f(-(float(CONTROL_SAMPLES) * 1000.0f / SAMPLE_RATE) / ms);
    }
    /* Gain reduction now, in dB (for diagnostics and tests). */
    float ReductionDb() const { return reduction * 6.0206f; }
    /* Where the high-pass is now, in Hz (the knob's value, or AUTO's). */
    float HpfHz() const { return tuned_hz; }
    // 1 through a kick's first 15 ms, 0 from 20 ms on.
    static inline float Onset(uint32_t kick_age_samples)
    {
        if(kick_age_samples < ONSET_SAMPLES) return 1.0f;
        if(kick_age_samples >= ONSET_SAMPLES + ONSET_FADE_SAMPLES) return 0.0f;
        return 1.0f - float(kick_age_samples - ONSET_SAMPLES) * (1.0f / float(ONSET_FADE_SAMPLES));
    }
    // The high-pass follows the knob, or the kick's note in AUTO. Only a
    // change costs anything (a polynomial and a division).
    void Tune()
    {
        const float knob = hpf_hz;
        const float want = knob > 0.0f ? knob : extin::ScHpfAutoHz(kick_hz);
        if(want == tuned_hz) return;
        tuned_hz = want;
        const float g = BankTan(PI * want / SAMPLE_RATE);
        a1 = 1.0f / (1.0f + g * (g + 1.41421356f)); a2 = g * a1; a3 = g * a2;
    }
    void Control()
    {
        ++control_runs;
        Tune();
        if(block_peak > peak[bucket]) peak[bucket] = block_peak;
        power[bucket] += block_power;
        block_peak = block_power = 0.0f;
        const float largest = fmaxf(fmaxf(peak[0], peak[1]), peak[2]);
        // Two whole buckets and what the running one holds so far.
        const float samples = float((2u * BUCKET_TICKS + bucket_age + 1u) * CONTROL_SAMPLES);
        const float mean_square = (power[0] + power[1] + power[2]) / samples;
        // Both as a sine's peak, squared.
        const float envelope_squared = fmaxf(largest * largest, 2.0f * mean_square);
        if(++bucket_age >= BUCKET_TICKS)
        {
            bucket_age = 0;
            bucket = bucket == 2 ? 0 : bucket + 1;
            peak[bucket] = power[bucket] = 0.0f;
        }
        key_level = envelope_squared > 1e-12f
            ? fmaxf(0.5f * FastLog2(envelope_squared), LEVEL_FLOOR) : LEVEL_FLOOR;
        sustain += (key_level - sustain) * SUSTAIN_A;
        float target = 0.0f;
        if(on && envelope_squared > 1e-10f)
        {
            const float over = key_level - fmaxf(threshold, sustain + SUSTAIN_MARGIN);
            if(over >= 0.5f * KNEE)
                target = slope * over;
            else if(over > -0.5f * KNEE)
            {
                const float k = over + 0.5f * KNEE;
                target = slope * k * k / (2.0f * KNEE);
            }
        }
        reduction += (target - reduction) * (target > reduction ? attack_a : release_a);
        if(target == 0.0f && reduction < 1e-4f) reduction = 0.0f;
        const float lvl = level;
        // The ramp lands on its goal exactly, so a steady gain is steady.
        gain = gain_goal;
        gain_goal = reduction > 0.0f ? lvl * FastExp2(-reduction) : lvl;
        gain_step = (gain_goal - gain) * (1.0f / float(CONTROL_SAMPLES));
    }
    /* x: the input. key: the kick. onset: Onset() of the kick's age. */
    inline float Process(float x, float key, float onset)
    {
        // The key's high-pass (a state-variable filter, Butterworth).
        const float v3 = key - ic2;
        const float v1 = a1 * ic1 + a2 * v3;
        const float v2 = ic2 + a2 * ic1 + a3 * v3;
        ic1 = 2.0f * v1 - ic1;
        ic2 = 2.0f * v2 - ic2;
        const float heard = key - 1.41421356f * v1 - v2;
        block_power += heard * heard;
        const float magnitude = fabsf(heard) * onset;
        if(magnitude > block_peak) block_peak = magnitude;
        if(++tick >= CONTROL_SAMPLES)
        {
            tick = 0;
            Control();
        }
        else
            gain += gain_step;
        return x * gain;
    }
};
static ExtSidechainCompressor ext_sidechain;
// The finished kick (after KICK GAIN): what the EXT IN compressor listens to.
static float ext_sidechain_key = 0.0f;

/* End of the chain. There is no limiter: the look-ahead limiter and its soft
 * ceiling turned the whole mix down, audio input included, whenever the mix
 * went over -1 dBFS, and were removed on request. All that is left is the
 * converter's own range: a sample past full scale is clipped flat, and
 * counted so the tests can say which settings do it. No delay. */
struct OutputClip
{
    uint32_t clipped_samples = 0;
    void Reset() { clipped_samples = 0; }
    inline float Process(float x)
    {
        if(fabsf(x) <= 1.0f) return x;
        ++clipped_samples;
        return x > 1.0f ? 1.0f : (x < -1.0f ? -1.0f : 0.0f);
    }
};
static OutputClip output_clip;
static constexpr int OUTPUT_STAGE_LATENCY_SAMPLES = 0;
// Fixed kick-bus trim: the default kick (WAVE 0, SHAPE/DECAY 50%) peaks near
// -3 dBFS at the DAC at 0 dB KICK GAIN.
static constexpr float OUTPUT_KICK_TRIM = 0.854f;

// Mackie channel/preamp character, based on the earlier project version that
// sounded closer to the external desk: input rolloff, asymmetrical overload,
// broad low-mid/presence coloration, a second driven stage and output rolloff.
// Both nonlinear stages, the DC block and the EQ run inside ONE 192 kHz
// pass: upsample once, decimate once. Two separate round trips doubled the
// FIR work; on a desktop render this pass costs ~30% less, output within
// -82 dB of the two-pass version (48-sample total latency is unchanged).
struct MacroMackieProcessor
{
    static constexpr float OVERSAMPLED_RATE = SAMPLE_RATE * 4.0f;
    // The dry path is aligned for 48 samples (the former two round trips).
    // One round trip delays 24, so the wet is padded by the other 24.
    static constexpr int LATENCY_PAD = 24;
    MackieOversampling os;
    Biquad body_band,presence_band;
    float pre_lp_1=0.f,pre_lp_2=0.f,dc_x1=0.f,dc_y1=0.f,post_lp_1=0.f,post_lp_2=0.f;
    float pad[LATENCY_PAD]={}; int pad_pos=0;
    bool idle=true;
    void ResetDownstream()
    {
        os.ClearOutput();
        body_band.Reset();presence_band.Reset();
        body_band.SetBandpass(340.f,.78f,OVERSAMPLED_RATE);
        presence_band.SetBandpass(1050.f,.92f,OVERSAMPLED_RATE);
        dc_x1=dc_y1=post_lp_1=post_lp_2=0.f;
        first_knee.Reset();second_knee.Reset();
        for(float& p:pad)p=0.f;
        pad_pos=0;
    }
    // Asymmetric soft rails c(s) = s/sqrt(1+(k s)^2), k = 1 or 1/.955,
    // after the mild x + .02 x|x| bend (bandwidth at most doubled, still
    // below the 96 kHz island Nyquist). The rails are antiderivative anti-
    // aliased: the output is the mean of c over the segment between
    // consecutive samples, F(s) = s^2/(sqrt(1+(k s)^2)+1). For same-sign
    // samples that mean is exactly (s1+s0)/(R1+R0), R = sqrt(1+(k s)^2), so
    // there is no cancellation, no fallback, and the cost of the plain curve
    // (one sqrt, one division). Delays half a 4x sample.
    struct Knee
    {
        float s0, r0;
        void Reset(){ s0=0.f; r0=1.f; }
        float Process(float x)
        {
            const float s=x+.020f*x*fabsf(x);
            const float k=s>=0.f?1.f:1.f/.955f;
            const float r=sqrtf(1.f+k*k*s*s);
            float y;
            if((s>=0.f)==(s0>=0.f)) y=(s+s0)/(r+r0);
            else // opposite signs: |s-s0| >= |s|, |s0|; R carries its own k
                y=(s*s/(r+1.f)-s0*s0/(r0+1.f))/(s-s0);
            s0=s;r0=r;
            return y;
        }
    };
    Knee first_knee, second_knee;
    void Reset()
    {
        os.Reset();
        ResetDownstream();
        pre_lp_1=pre_lp_2=0.f;
        idle=true;
    }
    // Prime the input interpolator while bypassed. Downstream state is cleared
    // only after the wet blend has faded away, so the next engage is silent and
    // costs almost nothing while Mackie is not selected.
    void Idle(float input)
    {
        constexpr float pre_a=.79210000f;
        pre_lp_1+=pre_a*(input-pre_lp_1);
        pre_lp_2+=pre_a*(pre_lp_1-pre_lp_2);
        os.Push(pre_lp_2);
        if(!idle){
            ResetDownstream();
            idle=true;
        }
    }
    float Process(float input,float amount)
    {
        idle=false;
        constexpr float pre_a=.79210000f,post_a=.72990000f;
        pre_lp_1+=pre_a*(input-pre_lp_1);
        pre_lp_2+=pre_a*(pre_lp_1-pre_lp_2);
        os.Push(pre_lp_2);
        const float drive=1.f+(MACKIE_INTERNAL_GAIN-1.f)*Clamp01Added(amount);
        // 5 Hz DC block retuned for 192 kHz: 0.99935 at 48 kHz, to the power 1/4.
        constexpr float dc_r=.99983747f;
        float decimated=0.f;
        for(int phase=0;phase<4;++phase)
        {
            const float first=first_knee.Process(os.Upsample(phase)*drive);
            const float dc=first-dc_x1+dc_r*dc_y1;
            dc_x1=first;dc_y1=dc;
            const float eq=dc+body_band.Process(dc)*.62f+presence_band.Process(dc)*.25f;
            const float y=os.Downsample(second_knee.Process(eq*1.65f),phase==0);
            if(phase==0)decimated=y;
        }
        const float second=pad[pad_pos];
        pad[pad_pos]=decimated;
        if(++pad_pos==LATENCY_PAD)pad_pos=0;
        post_lp_1+=post_a*(second-post_lp_1);
        post_lp_2+=post_a*(post_lp_1-post_lp_2);
        float output=post_lp_2*param_mackie_gain;
        return isfinite(output)?output:0.f;
    }
};

// Step 6/8's previous/cue voice has its own Mackie state. It is mixed after
// the main character stage so it cannot drive or alter the current kick's
// distortion path.
static MacroMackieProcessor kick_overlay_mackie;

/* ============================================================
   TUBE — TWO-STAGE TRIODE PREAMP
   ============================================================

   Replaces the Sherman VCF-4 model on K5's second slot (CC49 amount,
   CC55 mixer gain, CC50 model switch). A musical model of two cascaded
   common-cathode triode stages, not a circuit simulation. What makes it
   read as a tube rather than another clipper:

       asymmetric transfer     the grid starts conducting on positive
                               swings, so they flatten early and hard;
                               negative swings run into cutoff on a much
                               softer knee. The mismatch is even-order
                               harmonics, the "warm" part.
       blocking bias shift     grid current charges the coupling cap, so
                               a loud hit drags the operating point
                               negative and the stage compresses and
                               sags, recovering over ~60 ms. Level
                               dependent, so the drive responds to the
                               kick's envelope instead of clipping flat.
       two inverting stages    each triode inverts, and the second is
                               biased differently, so the pair does not
                               simply cancel its own asymmetry.
       coupling caps           ~20 Hz high-pass between stages.
       roll-off                a gentle 2-pole top end at ~7.5 kHz, and a
                               low-mid bump at ~180 Hz from the plate load.

   Nonlinear stages run 4x oversampled, as the Mackie does.
   ============================================================ */

/* Stage operating points, as a fraction of the grid swing. */
static constexpr float TUBE_STAGE1_BIAS = -0.18f;
static constexpr float TUBE_STAGE2_BIAS = -0.32f;

/* Input drive into stage 1 at full amount (the amount knob adds more).
 * Restored to the v1.4.0 / a775d46 Tube voicing. */
static constexpr float TUBE_INPUT_GAIN = 3.2f;
static constexpr float TUBE_INTERSTAGE_GAIN = 2.4f;

/* Blocking: how much grid current shifts the bias, and how fast it recovers. */
static constexpr float TUBE_BLOCKING_DEPTH = 0.45f;
static constexpr float TUBE_BLOCKING_CHARGE_A = 0.0052f;    /* ~1 ms at the 4x rate */
static constexpr float TUBE_BLOCKING_RECOVER_A = 0.0000868f; /* ~60 ms at the 4x rate */

/*
 * Output staging, and polarity. The old engine needed -1 because its dry
 * lane had its own filtering; this engine's dry kick is a pure delay, and
 * measured with the host harness -1 now cancels the body (peak 0.70 -> 0.59
 * at amount 0.3) while +1 adds to it like the old Tube did (0.70 -> 0.83 ->
 * 0.96 at 0.3/0.8, old engine 0.81 -> 0.86 -> 0.94).
 */
// Sets the Tube's return to the level of the Mackie's and RAT's distorted
// kick (within 1.5 dB rms at full amount).
static constexpr float TUBE_OUTPUT_GAIN = 1.25f;


struct MacroTubeProcessor
{
    MackieOversampling os;
    Biquad plate_bump;

    float previous_input = 0.0f;
    float pre_lp_1 = 0.0f;
    float pre_lp_2 = 0.0f;

    /* Coupling caps: input, interstage, output. */
    float couple_in = 0.0f;
    float couple_mid = 0.0f;
    float couple_out_x = 0.0f;
    float couple_out_y = 0.0f;

    /* Blocking bias shift, per stage. */
    float block_1 = 0.0f;
    float block_2 = 0.0f;

    float post_lp_1 = 0.0f;
    float post_lp_2 = 0.0f;


    /*
     * One triode stage, inverting. x is the grid swing, bias the operating
     * point. Above the grid-conduction point the curve flattens hard; below
     * it runs into cutoff on a soft knee. Normalised so the output is zero
     * at the operating point, whatever the bias.
     *
     * Antiderivative anti-aliased: the plate curve is
     * replaced by its mean over the segment between consecutive grid
     * samples, (F(v1)-F(v0))/(v1-v0). Below the operating knee
     * v/sqrt(1+b v^2) has F = v^2/(R+1), R = sqrt(1+b v^2), and two
     * same-side samples give exactly (v1+v0)/(R1+R0). In grid conduction
     * v/(1+a v) has F = v/a - ln(1+a v)/a^2; two same-side samples give
     * 1/a - log1p(a d/(1+a v0))/(a^2 d), accurate for any step d. Delays
     * half a 4x sample.
     */
    // log1p for the antiderivative below. newlib's log1pf cost about 600
    // cycles a sample across the two stages; this is 2 atanh(x/(2+x)) after
    // folding 1+x to [0.75, 1.5), relative error below 4e-7 for x > -1.
    static float Log1p(float x)
    {
        float offset = 0.0f;
        if(x > 0.5f || x < -0.25f)
        {
            float y = 1.0f + x; // rounding is harmless here: |x| is not small
            uint32_t bits;
            memcpy(&bits, &y, sizeof bits);
            int exponent = int((bits >> 23) & 0xFFu) - 127;
            bits = (bits & 0x007FFFFFu) | 0x3F800000u;
            float mantissa;
            memcpy(&mantissa, &bits, sizeof mantissa);
            if(mantissa >= 1.5f){ mantissa *= 0.5f; ++exponent; }
            x = mantissa - 1.0f;
            offset = float(exponent) * 0.69314718f;
        }
        const float s = x / (2.0f + x), s2 = s * s;
        return offset + 2.0f * s * (1.0f + s2 * (0.33333333f + s2 * (0.2f +
               s2 * (0.14285714f + s2 * 0.11111111f))));
    }
    struct TriodeStage
    {
        static constexpr float A = 2.2f, B = 0.55f;
        float v0, r0;
        // Rest at the operating point, so the first segment after a reset
        // is not averaged from 0 to the bias.
        void Reset(float bias)
        {
            v0 = bias;
            r0 = bias < 0.0f ? sqrtf(1.0f + B * bias * bias) : 1.0f;
        }
        static float Integral(float v, float r)
        {
            return v >= 0.0f ? v / A - Log1p(A * v) / (A * A) : v * v / (r + 1.0f);
        }
        // The plate curve at the operating point. The bias only moves with
        // the blocking envelope (milliseconds), so the caller evaluates this
        // once per 48 kHz sample, not per 4x sample: its square root and
        // division were a quarter of the stage's cost.
        static float Rest(float bias)
        {
            return bias >= 0.0f
                ? bias / (1.0f + A * bias)
                : bias / sqrtf(1.0f + B * bias * bias);
        }
        float Process(float x, float bias, float rest)
        {
            const float v = x + bias;
            const float r = v < 0.0f ? sqrtf(1.0f + B * v * v) : 1.0f;
            const float d = v - v0;
            float plate;
            if(v < 0.0f && v0 < 0.0f) plate = (v + v0) / (r + r0);
            else if(v >= 0.0f && v0 >= 0.0f)
            {
                // With s = a d/(2 + a (v+v0)) the log above is 2 atanh(s) =
                // 2 s (1 + Q), Q = s^2/3 + s^4/5 + ..., and the mean becomes
                // ((v+v0) - 2 Q/a)/(2 + a (v+v0)): one division, no
                // cancellation, and the midpoint value as d -> 0.
                const float sum = v + v0;
                const float inv = 1.0f / (2.0f + A * sum);
                const float s = A * d * inv;
                if(fabsf(s) < 0.2f)
                {
                    const float s2 = s * s;
                    const float q = s2 * (0.33333333f + s2 * (0.2f +
                                    s2 * (0.14285714f + s2 * 0.11111111f)));
                    plate = (sum - (2.0f / A) * q) * inv;
                }
                else // a large step between two 4x samples: the general form
                    plate = 1.0f / A - Log1p(A * d / (1.0f + A * v0)) / (A * A * d);
            }
            else plate = (Integral(v, r) - Integral(v0, r0)) / d;
            v0 = v; r0 = r;
            return -(plate - rest);
        }
    };
    TriodeStage stage_1, stage_2;


    void Reset()
    {
        os.Reset();
        plate_bump.Reset();
        plate_bump.SetBandpass(180.0f, 0.70f, SAMPLE_RATE*4.0f);
        stage_1.Reset(TUBE_STAGE1_BIAS);
        stage_2.Reset(TUBE_STAGE2_BIAS);

        previous_input = 0.0f;
        pre_lp_1 = pre_lp_2 = 0.0f;
        couple_in = couple_mid = 0.0f;
        couple_out_x = couple_out_y = 0.0f;
        block_1 = block_2 = 0.0f;
        post_lp_1 = post_lp_2 = 0.0f;
    }


    void Trigger() {}


    float Process(float input, float amount)
    {
        if(amount <= CHARACTER_HEAVY_PROCESS_EPSILON)
        {
            previous_input = input;
            pre_lp_1 = pre_lp_2 = input;
            couple_in = input;
            couple_mid = 0.0f;
            couple_out_x = couple_out_y = 0.0f;
            block_1 = block_2 = 0.0f;
            post_lp_1 = post_lp_2 = 0.0f;
            stage_1.Reset(TUBE_STAGE1_BIAS); stage_2.Reset(TUBE_STAGE2_BIAS);
            os.Push(pre_lp_2);os.ClearOutput();
            plate_bump.Process(0.0f);
            return 0.0f;
        }

        constexpr float pre_a = 0.79210000f; /* 12 kHz, as the Mackie */
        pre_lp_1 += pre_a * (input - pre_lp_1);
        pre_lp_2 += pre_a * (pre_lp_1 - pre_lp_2);

        /* Input coupling cap, ~20 Hz. */
        constexpr float couple_a = 0.00261f;
        couple_in += couple_a * (pre_lp_2 - couple_in);
        float grid = pre_lp_2 - couple_in;

        os.Push(grid);
        constexpr float dc_r = 0.99983747f; // 5 Hz at 192 kHz
        constexpr float post_a = 0.218f; // two poles at approximately 7.5 kHz
        float decimated=0.0f;
        const float rest_1 = TriodeStage::Rest(TUBE_STAGE1_BIAS - block_1 * TUBE_BLOCKING_DEPTH);
        const float rest_2 = TriodeStage::Rest(TUBE_STAGE2_BIAS - block_2 * TUBE_BLOCKING_DEPTH);
        for(int phase=0;phase<4;++phase)
        {
            float x=os.Upsample(phase)*TUBE_INPUT_GAIN;

            /* Stage 1, with its bias dragged down by grid current. */
            float bias_1 = TUBE_STAGE1_BIAS - block_1 * TUBE_BLOCKING_DEPTH;
            float s1 = stage_1.Process(x, bias_1, rest_1);

            float grid_current_1 = fmaxf(0.0f, x + bias_1);
            block_1 +=
                (grid_current_1 > block_1 ? TUBE_BLOCKING_CHARGE_A
                                          : TUBE_BLOCKING_RECOVER_A) *
                (grid_current_1 - block_1);

            /* Interstage coupling cap, ~20 Hz, at the oversampled rate. */
            constexpr float mid_a = 0.000654f;
            couple_mid += mid_a * (s1 - couple_mid);
            float x2 = (s1 - couple_mid) * TUBE_INTERSTAGE_GAIN;

            float bias_2 = TUBE_STAGE2_BIAS - block_2 * TUBE_BLOCKING_DEPTH;
            float s2 = stage_2.Process(x2, bias_2, rest_2);

            float grid_current_2 = fmaxf(0.0f, x2 + bias_2);
            block_2 +=
                (grid_current_2 > block_2 ? TUBE_BLOCKING_CHARGE_A
                                          : TUBE_BLOCKING_RECOVER_A) *
                (grid_current_2 - block_2);

            /* Output coupling, plate bump and top rolloff remain inside the
             * oversampled path so their nonlinear input cannot alias back. */
            float coupled=s2-couple_out_x+dc_r*couple_out_y;
            couple_out_x=s2;couple_out_y=coupled;
            float voiced=coupled+plate_bump.Process(coupled)*.35f;
            post_lp_1+=post_a*(voiced-post_lp_1);
            post_lp_2+=post_a*(post_lp_1-post_lp_2);
            float y=os.Downsample(post_lp_2,phase==0);
            if(phase==0)decimated=y;
        }

        return decimated * TUBE_OUTPUT_GAIN * param_tube_gain;
    }
};


struct MacroCharacterProcessor
{
    /* Every model is wired the same way:
     *
     *   kick --> EQ ("BPF") --> distortion x DISTORTED_KICK_LEVEL --+--> out
     *     |                                                         |
     *     +---------- clean kick x CLEAN_KICK_LEVEL ----------------+
     *
     * The distortion takes the whole EQ'd kick and returns it full band.
     * The kick as the voice made it (no EQ, no distortion) is layered in
     * beside it for the sub and the strike. The model's amount fades from
     * the EQ'd kick alone (0) to this layered kick (full).
     *
     * There is no high-pass on the distorted layer and no filter on the
     * clean one. A 100 Hz high-pass here cancels against the clean kick
     * around its corner unless the clean kick is phase-rotated to match,
     * and that rotation flattens the first 5 ms of the strike by 5 dB. */
    static constexpr float CLEAN_KICK_LEVEL = 0.50f;
    static constexpr float DISTORTED_KICK_LEVEL = 0.50f;
    MacroMackieProcessor mackie;
    MacroTubeProcessor tube;
    RatDistortion rat;
    CharacterAlignment rat_alignment;

    float mackie_amount_smoothed = 0.0f;
    float tube_amount_smoothed = 0.0f;
    float rat_amount_smoothed = 0.0f;

    enum class SwitchState
    {
        STABLE,
        FADE_TO_ZERO,
        FADE_FROM_ZERO
    };

    SwitchState switch_state = SwitchState::STABLE;
    uint8_t active_model = 0;
    uint8_t desired_model = 0;
    float transition_gain = 1.0f;

    // A blow-up guard only. It was 8.0, which three full BPF bands on a
    // sustained note exceed (~20): those samples then swapped the blend for
    // the raw dry input, a hard discontinuity the old base-rate ceiling hid.
    static bool AudioValueSafe(float x)
    {
        return (x == x) && fabsf(x) < 64.0f;
    }

    void PrepareMackie() { mackie.Reset(); }
    CharacterAlignment tube_alignment;
    // Tube return path: DC/infrasonic high-pass.
    float tube_return_dc_state = 0.0f;
    void PrepareTube()
    {
        tube.Reset(); tube_alignment.Reset(24);
        tube_return_dc_state = 0.0f;
    }
    bool rat_idle = false;
    // Two more tone poles at 2.8 kHz (192 kHz rate) and a level trim, on
    // the kick only. At full amount the clipper squares a bass note and
    // the single 4.2 kHz pole left 35 dB more energy above 5 kHz than the
    // Mackie or Tube: a buzz that read as digital clipping.
    static constexpr float RAT_TONE_A = 0.08757f;
    static constexpr float RAT_RETURN_GAIN = 0.80f;
    // The op-amp's gain at full amount, on the kick only (the shared model
    // goes to 80x). The kick reaches the diodes at 0.5-0.7 against a knee
    // of 0.58, several times hotter than a guitar into the pedal, so 80x
    // was a square wave from a quarter turn up with near-vertical edges at
    // every zero crossing (2.0/ms against the Mackie's 1.0/ms): no samples
    // clipped, but it is the waveform of digital clipping. At 20x the edges
    // slope (1.25/ms) and the knob moves from rounded to square.
    static constexpr float RAT_MAX_GAIN = 20.0f;
    float rat_tone_1 = 0.0f, rat_tone_2 = 0.0f;
    void PrepareRat()
    {
        rat_tone_1 = rat_tone_2 = 0.0f;
        rat.Reset();rat.SetSampleRate(SAMPLE_RATE);rat_knee.Reset();
        rat_oversampling.ClearOutput();
        rat_alignment.Reset(48-24-5); // the two tone poles delay the wet ~5 samples
    }

    void Reset()
    {
        PrepareMackie();
        PrepareTube();
        PrepareRat();
        mackie_amount_smoothed = 0.0f;
        tube_amount_smoothed = 0.0f;
        rat_amount_smoothed = 0.0f;
        active_model = macro_character_model;
        desired_model = active_model;
        switch_state = SwitchState::STABLE;
        transition_gain = 1.0f;
        character_switch_pending = false;
        character_switch_target_model = active_model;
    }

    void Trigger()
    {
        // A Mackie channel is a continuous analogue path: preserve its filter,
        // bias and converter history across kick boundaries to avoid clicks.
        if(active_model==1) PrepareTube();
    }

    void ConsumeSwitchRequest()
    {
        if(!character_switch_pending)
            return;

        desired_model = character_switch_target_model;
        character_switch_pending = false;
        if(desired_model != active_model)
            switch_state = SwitchState::FADE_TO_ZERO;
    }

    static float SmoothAmount(float current, float target)
    {
        constexpr float a = 0.99884392f;  // ~18 ms at 48 kHz
        return target + (current - target) * a;
    }

    float ProcessSelectedWet(float input)
    {
        if(active_model==1)
        {
            float target = character_shed_active ? 0.0f : Clamp01Added(macro_tube_amount);
            tube_amount_smoothed = SmoothAmount(tube_amount_smoothed, target);
            // The v1.4.0 / a775d46 Tube stage. The amount raises the drive
            // (up to 6x); the return then loses DC, and keeps its low end.
            // Its level follows the amount in ProcessWet, like the other
            // two models.
            const float amount = tube_amount_smoothed <= CHARACTER_HEAVY_PROCESS_EPSILON
                ? 0.0f : tube_amount_smoothed;
            const float drive = 1.0f + amount * CHARACTER_AMOUNT_DRIVE_RANGE;
            float wet = tube.Process(input * drive, amount);
            wet = HighPassFixedPole(wet, CHARACTER_RETURN_DC_POLE_A, tube_return_dc_state);
            float post = DIRTY_POST_GAIN_DRY + (DIRTY_POST_GAIN_WET - DIRTY_POST_GAIN_DRY) * amount;
            if(post < 0.62f) post = 0.62f;
            wet = tube_alignment.Process(wet * post);   // match the 48-sample dry delay
            if(!AudioValueSafe(wet))
            {
                PrepareTube();
                return 0.0f;
            }
            return wet;
        }

        if(active_model==2)
        {
            float target = character_shed_active ? 0.0f : Clamp01Added(macro_rat_amount);
            rat_amount_smoothed = SmoothAmount(rat_amount_smoothed,target);
            // Bypass only once the smoother AND the knob are at zero: one
            // smoothing step from zero is below epsilon for any amount under
            // ~43%, so testing the smoother alone never let low amounts in.
            if(rat_amount_smoothed<=CHARACTER_HEAVY_PROCESS_EPSILON &&
               target<=CHARACTER_HEAVY_PROCESS_EPSILON){
                rat_amount_smoothed=0.f;
                rat_oversampling.Push(input); // keep the interpolator primed
                if(!rat_idle){PrepareRat();rat_idle=true;}
                return input;
            }
            // The diode clipper runs inside the same 4x polyphase island as
            // the Mackie and Tube (97-tap 21 kHz Kaiser up and down) with an
            // antiderivative anti-aliased knee. Process()'s interpolated
            // substeps had no decimation filter: a 1.9 kHz tone at full
            // amount aliased at -36 dB. Round trip 24 + pad 24 = the dry 48.
            rat_idle=false;
            const float drive=1.0f+(RAT_MAX_GAIN-1.0f)*
                rat_amount_smoothed*rat_amount_smoothed;
            rat_oversampling.Push(input);
            float decimated=0.f;
            for(int phase=0;phase<4;++phase){
                rat_tone_1+=RAT_TONE_A*(rat.ProcessOversampled(
                    rat_oversampling.Upsample(phase),drive,rat_knee)-rat_tone_1);
                rat_tone_2+=RAT_TONE_A*(rat_tone_1-rat_tone_2);
                const float y=rat_oversampling.Downsample(rat_tone_2,phase==0);
                if(phase==0)decimated=y;
            }
            float wet=rat_alignment.Process(decimated*RAT_RETURN_GAIN);
            return AudioValueSafe(wet)?wet:input;
        }

        float target = character_shed_active ? 0.0f : Clamp01Added(macro_mackie_amount);
        mackie_amount_smoothed = SmoothAmount(mackie_amount_smoothed, target);
        if(mackie_amount_smoothed <= CHARACTER_HEAVY_PROCESS_EPSILON &&
           target <= CHARACTER_HEAVY_PROCESS_EPSILON)
        {
            mackie_amount_smoothed = 0.0f;
            mackie.Idle(input);
            return input;
        }
        float wet = mackie.Process(input, mackie_amount_smoothed);
        if(!AudioValueSafe(wet))
        {
            PrepareMackie();
            return input;
        }
        return wet;
    }

    // dry_input: the clean kick, delayed 48 samples to match the
    // distortion. character_input: the same kick, undelayed, into the
    // distortion.
    float ProcessWet(float dry_input, float character_input)
    {
        ConsumeSwitchRequest();
        const float distorted = ProcessSelectedWet(character_input);
        const float amount = active_model==1 ? tube_amount_smoothed
                           : active_model==2 ? rat_amount_smoothed
                           : mackie_amount_smoothed;
        float selected = dry_input;
        if(amount > CHARACTER_HEAVY_PROCESS_EPSILON)
        {
            const float layered = distorted * DISTORTED_KICK_LEVEL +
                                  dry_input * CLEAN_KICK_LEVEL;
            selected = dry_input + (layered - dry_input) * amount;
        }
        constexpr float transition_step = 1.0f / (SAMPLE_RATE * 0.010f);

        if(switch_state == SwitchState::FADE_TO_ZERO)
        {
            transition_gain -= transition_step;
            if(transition_gain <= 0.0f)
            {
                transition_gain = 0.0f;
                active_model = desired_model;
                if(active_model==1) PrepareTube();
                else if(active_model==2) PrepareRat();
                else PrepareMackie();

                switch_state = SwitchState::FADE_FROM_ZERO;
                return dry_input;
            }
        }
        else if(switch_state == SwitchState::FADE_FROM_ZERO)
        {
            transition_gain += transition_step;
            if(transition_gain >= 1.0f)
            {
                transition_gain = 1.0f;
                switch_state = SwitchState::STABLE;
            }
        }
        else
        {
            transition_gain = 1.0f;
        }

        float output = dry_input + (selected - dry_input) * transition_gain;
        return AudioValueSafe(output) ? output : dry_input;
    }

    float ProcessWet(float input) { return ProcessWet(input, input); }
};

static MacroCharacterProcessor macro_character_processor;

// Quantizer thresholds stay fixed. Interpolate adjacent integer bit depths
// instead of moving the thresholds with the knob (which causes zipper noise).
// Linear blend of time-aligned signals adds no equal-power gain bump.
struct WetBitcrusher
{
    float amount=0.f;
    void Reset(){ amount=0.f; }
    float Process(float x, float target=bitcrush_target)
    {
        amount+=(Clamp01Added(target)-amount)*.0004165799f; // 50 ms
        if(amount<.000001f && target==0.f){amount=0.f;return x;}
        // Broad usable range: ~9.4 bits at 30%, 4 bits at full, with
        // a retained dry component so quiet tails never gate completely.
        float bits=16.f-12.f*sqrtf(amount);
        float wet=.8f*amount*amount*(3.f-2.f*amount);
        int lower=static_cast<int>(bits);
        float fraction=bits-lower;
        float levels=static_cast<float>(1u << (lower-1));
        // Powers of two: the reciprocal multiply is exact, no divides.
        float step=static_cast<float>(1.0 / (1u << (lower-1)));
        float coarse=roundf(x*levels)*step;
        float fine=roundf(x*(2.f*levels))*(.5f*step);
        float crushed=coarse+(fine-coarse)*fraction;
        return x+(crushed-x)*wet;
    }
};
static WetBitcrusher wet_bitcrusher, external_bitcrusher;




/* ============================================================
   MACRO 2 — WHOLE-KICK REVERSE BUFFER
   ============================================================

   Captures the clean generated bass tail from NORMAL kicks.
   When reverse mode is enabled, a new kick plays that previous tail
   backwards instead of its normal clean tail.

   This is deliberately a tail-only capture; the tock/punch is never
   reversed.

   It is a triggered reverse-bass sound after the kick, not pre-roll
   audio before the MIDI event.
   ============================================================ */

struct MacroWholeKickReverse
{
    /*
     * SAME TOTAL MEMORY FOOTPRINT AS BEFORE.
     *
     * The old implementation used one 20,000-sample frozen capture.
     * While reverse was enabled it stopped capturing, which is why all
     * sound changes seemed frozen until reverse was disabled/re-enabled.
     *
     * We now use two 10,000-sample banks:
     *
     *     bank A = reverse playback
     *     bank B = capture the CURRENT live generated kick
     *
     * At each new kick the banks swap.
     *
     * Therefore parameters may be changed continuously while reverse is
     * enabled; the freshly rendered result becomes the very next reverse
     * hit without ever disabling reverse.
     */
    static constexpr uint32_t MAX_SAMPLES = 20000;
    static constexpr uint32_t BANK_SAMPLES = MAX_SAMPLES / 2;

    float buffer[MAX_SAMPLES];

    uint32_t valid_samples[2] =
    {
        0,
        0
    };

    uint8_t capture_bank = 0;
    uint8_t playback_bank = 1;

    uint32_t capture_write = 0;
    uint32_t play_index = 0;

    bool playing = false;

    /*
     * Needed to leave reverse mode without a one-sample discontinuity.
     */
    float last_reversed_sample = 0.0f;
    float last_output_sample = 0.0f;

    /*
     * The reversed hit has run out while reverse is on: stay silent until
     * the next kick rather than fading the live hit's tail back in under it
     * (an 8 ms swell of a full-level tail, heard as a thump).
     */
    bool reverse_finished = false;


    /*
     * A new captured hit can begin at a waveform value completely
     * unrelated to the old reversed hit. Smooth that bank swap itself.
     */
    bool bank_handoff_active = false;
    float bank_handoff_from = 0.0f;
    uint32_t bank_handoff_pos = 0;
    uint32_t bank_handoff_samples = 1;


    AddedSmoothWet wet;


    float* Bank(uint8_t bank)
    {
        return
            &buffer[
                static_cast<uint32_t>(
                    bank
                ) *
                BANK_SAMPLES
            ];
    }


    void Reset()
    {
        for(uint32_t i = 0;
            i < MAX_SAMPLES;
            ++i)
        {
            buffer[i] = 0.0f;
        }

        valid_samples[0] = 0;
        valid_samples[1] = 0;

        capture_bank = 0;
        playback_bank = 1;

        capture_write = 0;
        play_index = 0;

        playing = false;
        reverse_finished = false;

        last_reversed_sample = 0.0f;
        last_output_sample = 0.0f;

        bank_handoff_active = false;
        bank_handoff_from = 0.0f;
        bank_handoff_pos = 0;

        bank_handoff_samples =
            static_cast<uint32_t>(
                SAMPLE_RATE *
                REVERSE_BANK_HANDOFF_MS /
                1000.0f
            );

        if(bank_handoff_samples < 16)
            bank_handoff_samples = 16;


        wet.Reset();
    }


    void Trigger()
    {
        /*
         * If reverse is already audible, preserve the exact current
         * output sample and crossfade from it into the new bank instead
         * of abruptly starting a new unrelated waveform.
         */
        bool continuing_reverse =
            reverse_bass_enabled &&
            playing &&
            wet.wet > 0.05f;


        if(continuing_reverse)
        {
            bank_handoff_active = true;
            bank_handoff_from = last_output_sample;
            bank_handoff_pos = 0;
        }
        else
        {
            bank_handoff_active = false;
        }


        /*
         * Finish the hit that has just been rendered into capture_bank.
         */
        if(capture_write > 64)
        {
            valid_samples[
                capture_bank
            ] =
                capture_write;


            playback_bank =
                capture_bank;


            capture_bank =
                static_cast<uint8_t>(
                    1u -
                    capture_bank
                );


            capture_write = 0;
        }


        reverse_finished = false;

        if(reverse_bass_enabled &&
           valid_samples[
               playback_bank
           ] > 64)
        {
            play_index =
                valid_samples[
                    playback_bank
                ];

            playing = true;

            /*
             * Go straight to the reversed bank. Crossfading into it from the
             * live signal let ~8 ms of the NEW forward hit (its attack and
             * sweep) through in front of every reverse kick: a click. The
             * bridge starts on the exact last output sample instead, so
             * nothing steps whatever was sounding before.
             */
            bank_handoff_active = true;
            bank_handoff_from = last_output_sample;
            bank_handoff_pos = 0;
            wet.wet = 1.0f;
        }
        else
        {
            playing = false;
            play_index = 0;
        }
    }


    float Process(float whole_kick)
    {
        /*
         * ALWAYS capture the CURRENT generated kick, even while we are
         * playing a reverse hit from the other bank.
         *
         * This is the critical anti-freeze behaviour.
         */
        if(capture_write <
           BANK_SAMPLES)
        {
            Bank(
                capture_bank
            )[
                capture_write
            ] =
                whole_kick;

            capture_write++;
        }


        bool want_reverse =
            reverse_bass_enabled &&
            playing &&
            play_index > 0 &&
            valid_samples[
                playback_bank
            ] > 64;


        if(!want_reverse && reverse_bass_enabled && reverse_finished)
        {
            /* Already ~0 after the end-edge fade; settle the rest to silence. */
            last_reversed_sample *= 0.995f;
            last_output_sample = last_reversed_sample;
            return last_reversed_sample;
        }


        if(!want_reverse)
        {
            /*
             * Fade safely back to current live audio if reverse is
             * disabled or the reverse bank reaches its end.
             *
             * IMPORTANT: do not call wet.Process(dry, dry, false), which
             * would bypass the wet state and create an immediate jump.
             * Hold the last reverse sample only for the tiny fade-out.
             */
            playing =
                playing &&
                play_index > 0;


            float output =
                wet.Process(
                    whole_kick,
                    last_reversed_sample,
                    false,
                    8.0f
                );


            last_output_sample =
                output;


            return output;
        }


        uint32_t reverse_index =
            play_index -
            1;


        float reversed =
            Bank(
                playback_bank
            )[
                reverse_index
            ];


        uint32_t played =
            valid_samples[
                playback_bank
            ] -
            play_index;


        /*
         * Smooth the actual ends of the reversed bank.
         */
        uint32_t edge =
            static_cast<uint32_t>(
                SAMPLE_RATE *
                0.006f
            );


        if(edge < 16)
            edge = 16;


        if(edge >
           valid_samples[
               playback_bank
           ] / 3)
        {
            edge =
                valid_samples[
                    playback_bank
                ] / 3;
        }


        float edge_gain = 1.0f;


        /*
         * Initial reverse-enable still gets an edge fade.
         *
         * During a bank-to-bank handoff the dedicated handoff crossfade
         * replaces this, otherwise we'd fade the new bank toward zero
         * and create the exact "gap/glitch" we're trying to remove.
         */
        if(!bank_handoff_active &&
           played < edge)
        {
            edge_gain *=
                SmoothstepAdded(
                    static_cast<float>(
                        played
                    )
                    /
                    static_cast<float>(
                        edge
                    )
                );
        }


        if(play_index < edge)
        {
            edge_gain *=
                SmoothstepAdded(
                    static_cast<float>(
                        play_index
                    )
                    /
                    static_cast<float>(
                        edge
                    )
                );
        }


        reversed *=
            edge_gain;


        if(bank_handoff_active)
        {
            float t =
                static_cast<float>(
                    bank_handoff_pos
                )
                /
                static_cast<float>(
                    bank_handoff_samples
                );


            t =
                SmoothstepAdded(
                    Clamp01Added(
                        t
                    )
                );


            /*
             * Start EXACTLY at the previous output sample, then move into
             * the new reverse waveform over ~9 ms.
             *
             * This guarantees value continuity at the bank boundary and
             * removes the sharp transition glitch.
             */
            reversed =
                bank_handoff_from +
                (
                    reversed -
                    bank_handoff_from
                ) *
                t;


            bank_handoff_pos++;


            if(bank_handoff_pos >=
               bank_handoff_samples)
            {
                bank_handoff_active = false;
            }
        }


        last_reversed_sample =
            reversed;


        play_index--;


        if(play_index == 0)
        {
            playing = false;
            reverse_finished = true;
        }


        /*
         * This 6 ms blend is only an enable/disable de-click transition.
         * During normal reverse playback wet sits at 1.0.
         */
        float output =
            wet.Process(
                whole_kick,
                reversed,
                true,
                8.0f
            );


        last_output_sample =
            output;


        return output;
    }
};


constexpr uint32_t MacroWholeKickReverse::MAX_SAMPLES;

static MacroWholeKickReverse macro_whole_kick_reverse;


/* ============================================================
   MACRO 1 — RESONANT MASTER DJ LOW-PASS
   ============================================================ */

struct MacroDjLowpass
{
    float ic1eq = 0.0f;
    float ic2eq = 0.0f;

    float position_smoothed = 0.0f;

    float cached_g = 0.001f;
    float cached_k = 1.41421356f;
    float cached_a1 = 1.0f;

    uint32_t coeff_counter = 0;

    bool was_requested = false;

    AddedSmoothWet wet;


    void Reset()
    {
        ic1eq = 0.0f;
        ic2eq = 0.0f;

        position_smoothed = 0.0f;

        cached_g = 0.001f;
        cached_k = 1.41421356f;
        cached_a1 = 1.0f;

        coeff_counter = 0;
        was_requested = false;

        wet.Reset();
    }


    void UpdateCoefficients(float p)
    {
        float cutoff =
            18000.0f *
            powf(
                120.0f /
                18000.0f,
                p
            );


        float q =
            0.707f +
            0.08f *
            SmoothstepAdded(
                p
            );


        cached_g =
            tanf(
                PI *
                cutoff /
                SAMPLE_RATE
            );


        if(cached_g > 5.0f)
            cached_g = 5.0f;


        cached_k =
            1.0f /
            q;


        cached_a1 =
            1.0f /
            (
                1.0f +
                cached_g *
                (
                    cached_g +
                    cached_k
                )
            );
    }


    float Process(float input)
    {
        bool requested =
            macro_fx_value_lpf >
            0.001f;


        if(!requested &&
           wet.wet <= 0.000001f)
        {
            was_requested = false;

            ic1eq = 0.0f;
            ic2eq = input;

            position_smoothed = 0.0f;

            return input;
        }


        float target =
            requested
            ? Clamp01Added(
                  macro_fx_value_lpf
              )
            : 0.0f;


        float smooth_a =
            expf(
                -5.0f /
                (
                    SAMPLE_RATE *
                    0.030f
                )
            );


        position_smoothed =
            target +
            (
                position_smoothed -
                target
            ) *
            smooth_a;


        float p =
            Clamp01Added(
                position_smoothed
            );


        if(requested &&
           !was_requested)
        {
            /*
             * LPF steady-ish prime: start the low integrator at the
             * current sample so the filtered branch does not wake from 0.
             */
            ic1eq = 0.0f;
            ic2eq = input;

            coeff_counter =
                DJ_FILTER_COEFF_UPDATE_SAMPLES;
        }


        was_requested =
            requested;


        if(coeff_counter >=
           DJ_FILTER_COEFF_UPDATE_SAMPLES)
        {
            UpdateCoefficients(
                p
            );

            coeff_counter = 0;
        }
        else
        {
            coeff_counter++;
        }


        float v1 =
            cached_a1 *
            (
                ic1eq +
                cached_g *
                (
                    input -
                    ic2eq
                )
            );


        float v2 =
            ic2eq +
            cached_g *
            v1;


        ic1eq =
            2.0f *
            v1 -
            ic1eq;


        ic2eq =
            2.0f *
            v2 -
            ic2eq;


        float low =
            v2;


        return
            wet.Process(
                input,
                low,
                requested,
                35.0f
            );
    }
};


static MacroDjLowpass macro_dj_lowpass;

/*
 * Lightweight independent Digitakt DJ-LPF state.
 * No large audio history buffer is duplicated.
 */
static MacroDjLowpass external_macro_dj_lowpass;



/* ============================================================
   PERFORMANCE FX AGGREGATOR
   ============================================================ */

struct AddedPerformanceFx
{
    /*
     * External-only:
     * pump + delay
     */
    AddedPump pump;
    AddedClockedDelay delay;

    /*
     * Kick-side stutter; the looper is used by ProcessExternal().
     */
    AddedStutter stutter;
    AddedQuantizedLooper looper;

    /*
     * Digitakt-side lightweight copies:
     * STUTTER + HPF + LPF.
     *
     * No second looper/history buffer is allocated.
     */
    AddedStutter external_stutter;
    AddedDjHighpass external_dj_hpf;


    /*
     * Ghost-pump timing is owned by AddedPump::RecentlyTriggered().
     * There is deliberately no "did a kick happen last quarter?" flag:
     * that logic caused one full unpumped hole when the kick stopped.
     */

    /*
     * Rolling pre-FX capture for the looper, which lives on the external
     * lane, so this holds the Digitakt return rather than the kick.
     *
     * 43200 samples = 900 ms at 48 kHz. The chop is a live processor and
     * needs no capture, so the looper is the only reader.
     */
    static constexpr uint32_t LOOP_HISTORY_SAMPLES = 43200;
    float* loop_history = loop_history_buffer;
    uint32_t loop_history_write = 0;


    void Reset()
    {
        pump.Reset();
        delay.Reset();
        stutter.Reset();
        looper.Reset();
        macro_dj_lowpass.Reset();

        external_stutter.Reset();
        external_dj_hpf.Reset();
        external_macro_dj_lowpass.Reset();

        for(uint32_t i = 0;
            i < LOOP_HISTORY_SAMPLES;
            ++i)
        {
            loop_history[i] = 0.0f;
        }

        loop_history_write = 0;
    }


    void TriggerKick()
    {
        /*
         * Real audible kick drives the external sidechain envelope using
         * the SAME SWEEP (CC78) duration law as the kick itself.
         */
        pump.TriggerWithSweepMs(
            MacroKickSweepSeconds(
                kick_sweep_time
            ) *
            1000.0f
        );
    }


    void OnSixteenth()
    {
        /*
         * The kick's own chop still waits for a kick boundary; everything
         * on the external lane lands here instead.
         */
        ServiceExternalQuantizedCommands();
    }


    void OnQuarter()
    {
        /*
         * ====================================================
         * GAPLESS GHOST PUMP
         * ====================================================
         *
         * Every quarter-note clock boundary is eligible for a ghost.
         *
         * If a real kick already triggered the pump within ~30 ms of this
         * SAME boundary, suppress only that duplicate trigger.
         *
         * This fixes the old logical hole:
         *
         *     last beat had real kick
         *         -> old code suppressed next ghost
         *     kick then stops
         *         -> one beat of full Digitakt audio leaks through
         *
         * There is no previous-quarter state anymore.
         */
        if(
            macro_pump_enabled &&
            macro_fx_value_pump > 0.005f &&
            !pump.RecentlyTriggered(
                30.0f
            )
        )
        {
            pump.TriggerWithSweepMs(
                MacroKickSweepSeconds(
                    kick_sweep_time
                )
                *
                1000.0f
            );
        }
    }


    void OnKickBoundary()
    {
        /*
         * AUDIO THREAD ONLY.
         *
         * Atomic-ish aligned 32-bit mailbox read/clear. The control
         * thread never touches the live DSP objects.
         */
        uint32_t stutter_command =
            stutter_quantized_command;


        if(stutter_command !=
           QUANT_FX_NONE)
        {
            stutter_quantized_command =
                QUANT_FX_NONE;

            stutter.ApplyKickQuantizedCommand(
                stutter_command,
                perf_quarter_note_ms,
                0
            );
        }
    }


    /*
     * External-lane quantization point.
     *
     * The external stutter and the looper both live on the Digitakt
     * return, which has to keep working when the kick channel is silent,
     * so they land on the clock instead of on a kick boundary.
     */
    void ServiceExternalQuantizedCommands()
    {
        uint32_t stutter_command =
            external_stutter_quantized_command;


        if(stutter_command !=
           QUANT_FX_NONE)
        {
            external_stutter_quantized_command =
                QUANT_FX_NONE;

            external_stutter.ApplyKickQuantizedCommand(
                stutter_command,
                perf_quarter_note_ms,
                0
            );
        }


        uint32_t looper_command =
            looper_quantized_command;


        if(looper_command !=
           QUANT_FX_NONE)
        {
            looper_quantized_command =
                QUANT_FX_NONE;

            looper.ApplyKickQuantizedCommand(
                looper_command,
                perf_quarter_note_ms,
                loop_history_write,
                loop_history
            );
        }
    }


    void ServiceImmediateSafety()
    {
        /*
         * Transport-stop failsafe: if there will be no next kick, a
         * FORCE_DISABLE request must still be consumed.
         */
        uint32_t stutter_command =
            stutter_quantized_command;


        if(
            (
                stutter_command &
                0xFFu
            )
            ==
            QUANT_FX_FORCE_DISABLE
        )
        {
            stutter_quantized_command =
                QUANT_FX_NONE;

            stutter.ApplyKickQuantizedCommand(
                stutter_command,
                perf_quarter_note_ms,
                0
            );
        }


        /*
         * With no running transport no sixteenth pulse will ever arrive,
         * so the external lane consumes its commands here instead. That
         * is what keeps the Digitakt chop responsive with the sequencer
         * stopped.
         */
        if(!midi_running)
        {
            ServiceExternalQuantizedCommands();

            return;
        }


        /*
         * A force-disable still has to land even while the clock runs.
         */
        if(
            (
                (
                    external_stutter_quantized_command &
                    0xFFu
                )
                ==
                QUANT_FX_FORCE_DISABLE
            )
            ||
            (
                (
                    looper_quantized_command &
                    0xFFu
                )
                ==
                QUANT_FX_FORCE_DISABLE
            )
        )
        {
            ServiceExternalQuantizedCommands();
        }
    }


    float ProcessExternal(float input)
    {
        /*
         * Digitakt path:
         *
         * PUMP + DELAY + LOOPER are external-only.
         * CHOP + HPF + LPF use cheap independent DSP state.
         *
         * The looper reads a frozen capture, so while it is active
         * (including its release fade) the writer stops completely and the
         * captured region becomes immutable. Rolling capture resumes once
         * the looper is fully inactive.
         */
        if(!looper.active)
        {
            loop_history[
                loop_history_write
            ] =
                input;


            loop_history_write++;


            if(loop_history_write >=
               LOOP_HISTORY_SAMPLES)
            {
                loop_history_write = 0;
            }
        }


        float x =
            pump.Process(
                input,
                perf_quarter_note_ms
            );


        x =
            delay.Process(
                x,
                perf_quarter_note_ms
            );


        x =
            external_stutter.Process(
                x,
                nullptr
            );


        x =
            looper.Process(
                x,
                loop_history
            );


        x =
            external_dj_hpf.Process(
                x
            );


        x =
            external_macro_dj_lowpass.Process(
                x
            );


        return x;
    }


    float ProcessMaster(float input){ return input; } // All repeat/filter slots are EXT-only.

};

constexpr uint32_t AddedPerformanceFx::LOOP_HISTORY_SAMPLES;

static AddedPerformanceFx added_performance_fx;


/* ============================================================
   MIDI UART INITIALIZATION
   ============================================================ */

#if defined(__arm__)
// Higher-level parsing stays in the foreground. This ISR only drains bytes.
// Linker alias routes the startup vector here, independently of libDaisy.
extern "C" void KickMidiRxIrq()
{
    uint32_t status=USART3->ISR;
    if(status & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE))
    {
        USART3->ICR=USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
        ++midi_uart_errors;
        midi_rx.Discontinuity();
    }
    while(USART3->ISR & USART_ISR_RXNE_RXFNE)
        midi_rx.Push(static_cast<uint8_t>(USART3->RDR));
}
#endif

static void InitMidiUart()
{
    /*
     * EXACT WORKING ARCHITECTURE:
     *
     * Daisy physical D1
     *       |
     *      PC11
     *       |
     *    USART3 RX
     *
     * 31250 baud / 8N1
     */

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();


    GPIO_InitTypeDef gpio = {};


    gpio.Pin =
        GPIO_PIN_11;


    gpio.Mode =
        GPIO_MODE_AF_PP;


    gpio.Pull =
        GPIO_PULLUP;


    gpio.Speed =
        GPIO_SPEED_FREQ_VERY_HIGH;


    gpio.Alternate =
        GPIO_AF7_USART3;


    HAL_GPIO_Init(
        GPIOC,
        &gpio
    );


    midi_uart.Instance =
        USART3;


    midi_uart.Init.BaudRate =
        31250;


    midi_uart.Init.WordLength =
        UART_WORDLENGTH_8B;


    midi_uart.Init.StopBits =
        UART_STOPBITS_1;


    midi_uart.Init.Parity =
        UART_PARITY_NONE;


    midi_uart.Init.Mode =
        UART_MODE_RX;


    midi_uart.Init.HwFlowCtl =
        UART_HWCONTROL_NONE;


    midi_uart.Init.OverSampling =
        UART_OVERSAMPLING_16;


    midi_uart.Init.OneBitSampling =
        UART_ONE_BIT_SAMPLE_DISABLE;


    midi_uart.AdvancedInit.AdvFeatureInit =
        UART_ADVFEATURE_NO_INIT;


    if(HAL_UART_Init(&midi_uart) != HAL_OK)
    {
        hw.SetLed(true);

        while(1)
        {
        }
    }


    while(
        USART3->ISR &
        USART_ISR_RXNE_RXFNE
    )
    {
        (void)USART3->RDR;
    }
#if defined(__arm__)
    // FIFO provides extra margin if another interrupt is briefly running.
    HAL_UARTEx_EnableFifoMode(&midi_uart);
    USART3->ICR=USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
    HAL_NVIC_SetPriority(USART3_IRQn, 0, 0);
    USART3->CR1 |= USART_CR1_RXNEIE_RXFNEIE;
    USART3->CR3 |= USART_CR3_EIE;
    HAL_NVIC_EnableIRQ(USART3_IRQn);
#endif

}


/* ============================================================
   MIDI NOTE ON
   ============================================================ */

static void HandleKickNoteOff(uint8_t note);


static void HandleKickNoteOn(
    uint8_t note,
    uint8_t velocity)
{
    last_velocity = velocity;

    if(velocity == 0)
    {
        HandleKickNoteOff(note);
        return;
    }

    active_kick_note=note;
    if(kick_note_holds[note]<255)++kick_note_holds[note];
    note_gate=true;

    // A controller that sends real kick pitches (anything but the fixed
    // trigger key 60) carries pitch in the note and TUNE in the velocity.
    if(note != 60)
    {
        kick_preset_next[0] = kick_preset_stage[0] = note;
        kick_preset_next[4] = kick_preset_stage[4] = velocity;
    }
    if(kick_preset_next_valid)
    {
        for(uint8_t i=0;i<5;++i)kick_pending_preset[i]=kick_preset_next[i];
        kick_pending_preset_valid=true;
    }
    else
    {
        // Backward compatibility with older controllers that use note pitch.
        if(KICK_USE_MIDI_NOTE_FOR_TUNING)
            kick_frequency=ClampAdded(MidiNoteToFrequency(note),
                                      KICK_CHROMATIC_MIN_HZ,
                                      KICK_CHROMATIC_MAX_HZ);
        else
            kick_frequency=KICK_FIXED_FREQUENCY_HZ;
        kick_pending_preset_valid=false;
    }

    kick_trigger_pending = true;
}


/* ============================================================
   MIDI NOTE OFF
   ============================================================ */

static void HandleKickNoteOff(
    uint8_t note)
{
    if(kick_note_holds[note])--kick_note_holds[note];
    note_gate=false;
    for(uint8_t n=0;n<128;++n)if(kick_note_holds[n]){note_gate=true;break;}
    if(note==active_kick_note && !kick_note_holds[note])active_kick_note=255;
}


/* ============================================================
   ADDED PERFORMANCE CC HANDLER
   ============================================================ */

/*
 * Zero means a real dry/off state for each K1 effect.
 * These are deliberately lightweight state clears: no giant buffer is
 * memset from the MIDI thread.
 */
static uint32_t MakeQuantFxCommand(
    uint8_t action,
    uint8_t rate_index)
{
    return
        static_cast<uint32_t>(
            action
        )
        |
        (
            static_cast<uint32_t>(
                rate_index
            )
            <<
            8
        );
}


static uint8_t StutterRateFromCc(
    uint8_t raw)
{
    /*
     * Explicit addressable encoding. 0 is OFF.
     *
     * Teensy should normally send the centre values:
     *   16  = 1/4
     *   48  = 1/4T
     *   80  = 1/8
     *   112 = 1/8T
     */
    if(raw <= 32) return 0;
    if(raw <= 64) return 1;
    if(raw <= 96) return 2;
    return 3;
}


static uint8_t LooperRateFromCc(
    uint8_t raw)
{
    /*
     * 0 is OFF.
     *
     * Teensy centre values:
     *   13  = 1/2
     *   38  = 1/4
     *   63  = 1/8
     *   88  = 1/16
     *   114 = 1/32
     */
    if(raw <= 25)  return 0;
    if(raw <= 50)  return 1;
    if(raw <= 75)  return 2;
    if(raw <= 100) return 3;
    return 4;
}


static void ClearStutterMacro()
{
    macro_fx_value_stutter = 0.0f;

    PostStutterCommand(
        MakeQuantFxCommand(
            QUANT_FX_DISABLE,
            0
        )
    );
}


static void ClearLooperMacro()
{
    macro_fx_value_looper = 0.0f;

    looper_quantized_command =
        MakeQuantFxCommand(
            QUANT_FX_DISABLE,
            0
        );
}


static void ClearDelayMacro()
{
    macro_fx_value_delay = 0.0f;
    PERF_CLOCKED_DELAY_ENABLED = false;
}


static void ClearHpfMacro()
{
    macro_fx_value_hpf = 0.0f;
    PERF_DJ_HPF_ENABLED = false;
}


static void ClearLpfMacro()
{
    macro_fx_value_lpf = 0.0f;
}


static void SetMacroStutterRaw(
    uint8_t raw)
{
    bool was_off =
        macro_fx_value_stutter <=
        0.005f;


    bool now_on =
        raw >
        0;


    macro_fx_value_stutter =
        static_cast<float>(
            raw
        )
        /
        127.0f;


    if(!now_on)
    {
        PostStutterCommand(
            MakeQuantFxCommand(
                QUANT_FX_DISABLE,
                0
            )
        );

        return;
    }


    uint8_t rate =
        StutterRateFromCc(
            raw
        );


    if(was_off)
    {
        PostStutterCommand(
            MakeQuantFxCommand(
                QUANT_FX_ENABLE,
                rate
            )
        );
    }
    else
    {
        /*
         * CC value is now an explicit rate address. If it enters a new
         * division zone, change rate at the next quantization point.
         */
        PostStutterCommand(
            MakeQuantFxCommand(
                QUANT_FX_RATE_CHANGE,
                rate
            )
        );
    }
}


static void SetMacroLooperRaw(
    uint8_t raw)
{
    bool was_off =
        macro_fx_value_looper <=
        0.005f;


    bool now_on =
        raw >
        0;


    macro_fx_value_looper =
        static_cast<float>(
            raw
        )
        /
        127.0f;


    if(!now_on)
    {
        looper_quantized_command =
            MakeQuantFxCommand(
                QUANT_FX_DISABLE,
                0
            );

        return;
    }


    uint8_t rate =
        LooperRateFromCc(
            raw
        );


    if(was_off)
    {
        looper_quantized_command =
            MakeQuantFxCommand(
                QUANT_FX_ENABLE,
                rate
            );
    }
    else
    {
        looper_quantized_command =
            MakeQuantFxCommand(
                QUANT_FX_RATE_CHANGE,
                rate
            );
    }
}


static void SetMacroDelay(float v)
{
    v =
        Clamp01Added(
            v
        );


    macro_fx_value_delay =
        v;


    PERF_CLOCKED_DELAY_ENABLED =
        v >
        0.005f;
}


static void SetMacroHpf(float v)
{
    v =
        Clamp01Added(
            v
        );


    macro_fx_value_hpf =
        v;


    added_performance_fx.external_dj_hpf.position =
        v;


    PERF_DJ_HPF_ENABLED =
        v >
        0.005f;
}


static void SetMacroLpf(float v)
{
    v =
        Clamp01Added(
            v
        );


    macro_fx_value_lpf =
        v;
}


static void SetMacroPump(float v)
{
    v =
        Clamp01Added(
            v
        );


    /*
     * DSP itself slews smoothly back to unity when this becomes zero.
     */
    macro_fx_value_pump =
        v;
}


static void ClearAllK1FxExceptPump()
{
    bitcrush_target = 0.f;
    erosion_amount = 0.f;
    ClearStutterMacro();
    ClearLooperMacro();
    ClearDelayMacro();
    ClearHpfMacro();
    ClearLpfMacro();

    /*
     * Pump state/value deliberately survives.
     */
}


static void RequestClearAllK1FxExceptPump()
{
    if(midi_running)
        fx_reset_pending = true;
    else
        ClearAllK1FxExceptPump();
}


/*
 * ============================================================
 * EMERGENCY B1 + B3 REBOOT
 * ============================================================
 *
 * Runs only in the main/control loop.
 *
 * Requirement:
 *     B1 raw physical state held
 *     +
 *     B3 raw physical state held
 *     continuously for > 1 second
 *
 * One of the buttons being released immediately cancels the timer.
 *
 * NVIC_SystemReset() requests an STM32 system reset through CMSIS.
 * No DSP state is manually torn down first; this is intentionally a
 * hard emergency restart.
 */
static void ServiceEmergencyReboot()
{
    if(
        emergency_b1_down &&
        emergency_b3_down
    )
    {
        uint32_t now =
            System::GetNow();


        if(!emergency_combo_timing)
        {
            emergency_combo_timing = true;
            emergency_combo_start_time = now;

            return;
        }


        if(
            now -
            emergency_combo_start_time >=
            EMERGENCY_REBOOT_HOLD_MS
        )
        {
            /*
             * Make the request once. NVIC_SystemReset() should never
             * return on target hardware.
             */
            emergency_combo_timing = false;


            NVIC_SystemReset();


            /*
             * Defensive fallback in the impossible event reset is
             * delayed or the call unexpectedly returns.
             */
            while(1)
            {
            }
        }


        return;
    }


    /*
     * Combo broken before one second -> completely cancel.
     * A later B1+B3 hold must start a fresh full one-second timer.
     */
    emergency_combo_timing = false;
    emergency_combo_start_time = 0;
}


/*
 * Called continuously from the main loop so the long-press action occurs
 * at 500 ms rather than only after the button is released.
 */
static void ServiceMacroFxButtonHold()
{
    if(!macro_fx_button_down ||
       macro_fx_long_press_fired)
    {
        return;
    }


    /*
     * B1 + physical B3 is reserved for emergency reboot.
     *
     * While B3 is physically held, do NOT fire B1's normal 500 ms
     * "clear K1 FX" action on the way to the one-second emergency hold.
     */
    if(emergency_b3_down)
    {
        return;
    }

    uint32_t now = System::GetNow();

    if(now - macro_fx_button_down_time >=
       MACRO_FX_LONG_PRESS_MS)
    {
        RequestClearAllK1FxExceptPump();

        macro_fx_long_press_fired = true;
    }
}


static bool HandleSixMacroCC(
    uint8_t cc,
    uint8_t value)
{
    if(held_fx_control.Handle(cc,value,System::GetNow()))return true;
    float v =
        static_cast<float>(
            value
        )
        /
        127.0f;


    switch(cc)
    {
        case extin::ENABLE: ext_sidechain.on=value>=64; return true;
        case extin::DEPTH: ext_sidechain.threshold=extin::ThresholdDb(value)*(1.f/6.0206f); return true;
        case extin::RATIO: ext_sidechain.slope=extin::Slope(value); return true;
        case extin::ATTACK: ext_sidechain.SetAttackMs(extin::AttackMs(value)); return true;
        case extin::RELEASE: ext_sidechain.SetReleaseMs(extin::ReleaseMs(value)); return true;
        case extin::LEVEL: ext_sidechain.level=value?powf(10.f,extin::LevelDb(value)*.05f):0.f; return true;
        case extin::SC_HPF: ext_sidechain.hpf_hz=extin::ScHpfHz(value); return true;
        case extin::ROUTE: ext_in_route=uint8_t(extin::Route(value)); return true;
        case extin::HPF: ext_in_hpf_on=value>=64; return true;
        case 90: fx_bar_reset_mask=(fx_bar_reset_mask&~127u)|(value&127); return true;
        case 91: fx_bar_reset_mask=(fx_bar_reset_mask&127u)|((value&7u)<<7); return true;
        case 93: external_pitch_ratio=powf(2.f,(int(value)-64)/(value<64?64.f:63.f)); return true;
        case 92: fx_internal_routes=(value&31u)|((value&16u)?2u:0u); return true;
        /* ====================================================
           EMERGENCY RAW BUTTON STATE — NO MUSICAL FUNCTION
           ==================================================== */

        case CC_EMERGENCY_BUTTON1_RAW:
        {
            emergency_b1_down =
                value >= 64;


            if(!emergency_b1_down)
            {
                emergency_combo_timing = false;
                emergency_combo_start_time = 0;
            }


            return true;
        }


        case CC_EMERGENCY_BUTTON3_RAW:
        {
            emergency_b3_down =
                value >= 64;


            if(!emergency_b3_down)
            {
                /*
                 * Release cancels any incomplete emergency hold
                 * immediately.
                 */
                emergency_combo_timing = false;
                emergency_combo_start_time = 0;
            }


            return true;
        }


        /* ====================================================
           K1 — EACH FX HAS ITS OWN ADDRESS
           ==================================================== */

        case CC_MACRO_FX_STUTTER:
            SetMacroStutterRaw(value);
            return true;

        case CC_MACRO_FX_LOOPER:
            SetMacroLooperRaw(value);
            return true;

        case CC_MACRO_FX_DELAY:
            SetMacroDelay(v);
            return true;

        case CC_MACRO_FX_HPF:
            SetMacroHpf(v);
            return true;

        case CC_KICK_TEMP_MUTE:
            kick_temp_mute_target=value>=64;
            return true;

        case CC_KICK_TEMP_LEVEL:
            kick_temp_level_target=value>=64;
            return true;

        case CC_KICK_TEMP_DECAY:
            kick_temp_decay_active=value>=64;
            return true;

        case CC_KICK_DUB_ECHO:
            kick_dub_echo_target=value>=64;
            return true;

        case CC_KICK_BPF_LFO:
            kick_bpf_lfo_target=value>=64;
            return true;

        case CC_KICK_PERFORMANCE_HPF:
            kick_performance_hpf.Set(value);
            return true;

        case CC_MACRO_FX_LPF:
            SetMacroLpf(v);
            return true;

        case CC_MACRO_FX_PUMP:
            SetMacroPump(v);
            return true;

        case CC_EROSION_AMOUNT: erosion_amount=v; return true;
        case CC_EROSION_FREQUENCY: erosion_frequency=v; return true;
        case CC_MACRO_FX_BITCRUSH:
            bitcrush_target = v;
            return true;

        case CC_MACRO_FX_REVERB:
            param_reverb_amount = v * REVERB_AMOUNT_MAX;
            return true;

        case CC_KICK_COMP_AMOUNT:
            kick_comp_amount = v;
            return true;

        case CC_KICK_COMP_ENABLE:
            kick_comp_enabled = value >= 64;
            return true;

        case CC_KICK_TAIL_START:
            macro_tail_start = v;
            return true;

        case CC_KICK_CUTOFF_TIME:
            kick_cutoff_time = v;
            return true;

        case CC_KICK_CUTOFF_ENABLE:
            kick_cutoff_enabled = value >= 64;
            return true;


        /* ====================================================
           DECAY / REVERSE — ABSOLUTE STATE
           ==================================================== */

        case CC_DECAY_ABSOLUTE:
        {
            macro_decay_target = v;
            // Every hit replays the last next-hit preset; keep it current so
            // a DECAY turn is heard on the next kick even without a packet.
            kick_preset_next[1] = kick_preset_stage[1] = value;
            return true;
        }

        case CC_REVERSE_STATE:
        {
            bool requested_on =
                value >= 64;


            if(requested_on)
            {
                /*
                 * An ON request cancels any not-yet-applied OFF request.
                 */
                reverse_disable_pending = false;


                if(ALLOW_REVERSE_ENABLE_MID_KICK)
                {
                    /*
                     * Preserve the old immediate-enable behaviour.
                     */
                    reverse_bass_enabled = true;
                    reverse_enable_pending = false;
                }
                else
                {
                    reverse_enable_pending = true;
                }
            }
            else
            {
                /*
                 * NEVER un-reverse in the middle of a kick.
                 * The audio thread consumes this at the NEXT kick.
                 */
                reverse_enable_pending = false;
                reverse_disable_pending = true;
            }


            return true;
        }


        /* ====================================================
           AMP HOLD / FIXED TAIL GAP — ABSOLUTE AMOUNT + STATE
           ==================================================== */

        case CC_TAIL_DELAY_ABSOLUTE:
        {
            macro_amp_hold = v;
            return true;
        }

        case CC_TAIL_DELAY_STATE:
        {
            bool wanted =
                value >= 64;


            /*
             * With no transport there is no beat to wait for, so honour the
             * button immediately rather than letting it feel dead.
             */
            if(midi_running)
                tail_delay_pending_state = wanted ? 1 : 0;
            else
                tail_delay_enabled = wanted;

            return true;
        }


        /* ====================================================
           K4 — EACH BPF LAYER HAS ITS OWN FREQUENCY CC
           ==================================================== */

        case CC_BPF_LAYER1_FREQUENCY:
            macro_bpf_target_hz[0] =
                MacroBpfFrequencyHz(v);
            macro_bpf_knob_glide_samples[0] = BPF_KNOB_HOLD_SAMPLES;
            return true;

        case CC_BPF_LAYER2_FREQUENCY:
            macro_bpf_target_hz[1] =
                MacroBpfFrequencyHz(v);
            macro_bpf_knob_glide_samples[1] = BPF_KNOB_HOLD_SAMPLES;
            return true;

        case CC_BPF_LAYER3_FREQUENCY:
            macro_bpf_target_hz[2] =
                MacroBpfFrequencyHz(v);
            macro_bpf_knob_glide_samples[2] = BPF_KNOB_HOLD_SAMPLES;
            return true;

        case CC_BPF_LAYER_COUNT:
        {
            /*
             * Absolute layer count. Recommended Teensy values:
             *   0 = 0 layers
             *   42 = 1 layer
             *   85 = 2 layers
             *   127 = 3 layers
             */
            uint8_t count;

            if(value < 21)
                count = 0;
            else if(value < 64)
                count = 1;
            else if(value < 106)
                count = 2;
            else
                count = 3;


            macro_bpf_layer_count =
                count;

            return true;
        }


        /* ====================================================
           K5 — MACKIE/TUBE HAVE SEPARATE AMOUNT CCs
           ==================================================== */

        case CC_MACKIE_AMOUNT:
        {
            macro_mackie_amount = v;

            if(macro_character_model==0)
                macro_character_wet = v;

            return true;
        }

        case CC_TUBE_AMOUNT:
        {
            macro_tube_amount = v;

            if(macro_character_model==1)
                macro_character_wet = v;

            return true;
        }

        case CC_RAT_AMOUNT:
            macro_rat_amount = v;
            if(macro_character_model==2)macro_character_wet=v;
            return true;

        case CC_CHARACTER_MODEL:
        {
            // Preserve old endpoint values: 0=Mackie and 127=Tube; 64=RAT.
            uint8_t requested=value>=96?1:(value>=32?2:0);
            if(requested!=macro_character_model){
                macro_character_model=requested;
                character_switch_target_model=requested;
                character_switch_pending=true;
            }
            macro_character_wet=requested==1?macro_tube_amount:
                                requested==2?macro_rat_amount:macro_mackie_amount;

            return true;
        }


        /* ====================================================
           KICK SHAPE / PUMP — ABSOLUTE STATE
           ==================================================== */

        case CC_KICK_SHAPE_ABSOLUTE:
        {
            macro_kick_shape = v;
            kick_preset_next[2] = kick_preset_stage[2] = value;
            return true;
        }

        // Next-hit kick packet. Values are staged individually, then become
        // visible together only when COMMIT arrives. Note-On consumes that
        // immutable snapshot in the audio callback.
        case softsynth::KICK_NEXT_PITCH: kick_preset_stage[0]=value; return true;
        case softsynth::KICK_NEXT_DECAY: kick_preset_stage[1]=value; return true;
        case softsynth::KICK_NEXT_SHAPE: kick_preset_stage[2]=value; return true;
        case softsynth::KICK_NEXT_SWEEP: kick_preset_stage[3]=value; return true;
        case softsynth::KICK_NEXT_TAIL: kick_preset_stage[4]=value; return true;
        case softsynth::KICK_NEXT_COMMIT:
            for(uint8_t i=0;i<5;++i)kick_preset_next[i]=kick_preset_stage[i];
            kick_preset_next_valid=true;
            return true;

        /* ====================================================
           PER-HIT TAIL PITCH AND SWEEP TIME
           ==================================================== */

        case CC_KICK_TAIL_PITCH:
        {
            kick_tail_pitch_cc = value;
            kick_tail_pitch_pending = true;
            return true;
        }

        case CC_KICK_SWEEP_TIME:
        {
            kick_sweep_time = v;
            kick_preset_next[3] = kick_preset_stage[3] = value;
            return true;
        }

        /* Plain value, latched by the next hit. */
        case CC_HARMONICS:
        {
            macro_harmonics = v;
            return true;
        }

        case CC_KICK_TAIL_MOD:
        {
            kick_tail_mod_cc = value;
            return true;
        }

        case CC_KICK_BELLY:
        {
            kick_belly_cc = value;
            return true;
        }

        case 95: case 96: case 97: case 98: case 99:
            kick_overlay_mode=0; return true; // step 6/8 overlay route disabled


        /* ====================================================
           MIX PAGE — FUNCTION + MENU2 on the Teensy
           ==================================================== */

        case CC_MIX_LINE_GAIN:
            param_line_gain_target = OutputGainFromCC(value);
            return true;

        case CC_MIX_MACKIE_GAIN:
            param_mackie_gain_target = v * PARAM_MACKIE_GAIN_MAX;
            return true;

        case CC_MIX_TUBE_GAIN:
            param_tube_gain_target = v * PARAM_TUBE_GAIN_MAX;
            return true;

        case CC_BPF_RETURN_MIX:
            param_bpf_return_target = v * PARAM_BPF_RETURN_MAX;
            return true;

        case CC_MIX_SUB_GAIN:
            param_sub_gain = v * PARAM_SUB_GAIN_MAX;
            return true;

        case CC_MIX_PUNCH_GAIN:
            param_punch_gain = v;
            return true;

        case CC_MIX_EXT_KICK_MODE:
            // Parked with the audio input: EXT KICK would replace the kick with silence.
            external_kick_mode_target = KICK_AUDIO_IN && value >= 64;
            return true;



        case CC_PUMP_STATE:
        {
            macro_pump_enabled =
                value >= 64;

            PERF_PUMP_ENABLED =
                macro_pump_enabled;

            return true;
        }


        /* ====================================================
           K1 BUTTON — DISPLAY PAGE / LONG RESET ONLY
           ==================================================== */

        case CC_BUTTON_FX_NEXT:
        {
            uint32_t now =
                System::GetNow();


            if(value >= 64)
            {
                if(!macro_fx_button_down)
                {
                    macro_fx_button_down = true;
                    macro_fx_long_press_fired = false;
                    macro_fx_button_down_time = now;
                }
            }
            else if(macro_fx_button_down)
            {
                bool was_long =
                    macro_fx_long_press_fired
                    ||
                    (
                        now -
                        macro_fx_button_down_time >=
                        MACRO_FX_LONG_PRESS_MS
                    );


                macro_fx_button_down = false;


                if(was_long)
                {
                    if(!macro_fx_long_press_fired)
                        RequestClearAllK1FxExceptPump();
                }
                else
                {
                    /*
                     * Short press is intentionally a NO-OP on the Seed.
                     *
                     * The Teensy owns the UI page. The next dedicated
                     * CC30..35 message tells the Seed which FX is really
                     * being edited, so UI packet loss cannot desynchronise
                     * DSP routing.
                     */
                }


                macro_fx_long_press_fired = false;
            }


            return true;
        }


        /* ====================================================
           LEGACY ADDRESSES
           ==================================================== */

        /* Old banked K1 value: consumed and ignored. */
        case CC_MACRO_FX_VALUE_LEGACY:
            return true;

        /* K4 edits the newest/current BPF layer centre. */
        case CC_MACRO_BPF_FREQUENCY_LEGACY:
        {
            uint8_t index = macro_bpf_layer_count == 0
                ? 0 : static_cast<uint8_t>(macro_bpf_layer_count - 1);
            if(index > 2) index = 2;
            macro_bpf_target_hz[index] = MacroBpfFrequencyHz(v);
            macro_bpf_knob_glide_samples[index] = BPF_KNOB_HOLD_SAMPLES;
            return true;
        }

        /* K4 button: cycle 0 / 1 / 2 / 3 active BPF layers. */
        case CC_BUTTON_BPF_LAYERS_LEGACY:
        {
            bool down = value >= 64;
            if(down && !legacy_bpf_button_down)
            {
                macro_bpf_layer_count =
                    static_cast<uint8_t>((macro_bpf_layer_count + 1) % 4);
            }
            legacy_bpf_button_down = down;
            return true;
        }

        /* K5 physical knob: amount for whichever character model is active. */
        case CC_MACRO_CHARACTER_WET_LEGACY:
        {
            if(macro_character_model==1)macro_tube_amount=v;
            else if(macro_character_model==2)macro_rat_amount=v;
            else macro_mackie_amount=v;
            macro_character_wet = v;
            return true;
        }

        /* K5 button: Mackie <-> Tube, press edge only. */
        case CC_BUTTON_CHARACTER_LEGACY:
        {
            bool down = value >= 64;
            if(down && !character_button_down)
            {
                /*
                 * One physical K5 knob means model switching should not
                 * unexpectedly recall a silent amount. Carry the current
                 * live wet value into the newly selected model.
                 */
                float live_amount = Clamp01Added(macro_character_wet);

                macro_character_model=uint8_t((macro_character_model+1u)%3u);
                if(macro_character_model==1)macro_tube_amount=live_amount;
                else if(macro_character_model==2)macro_rat_amount=live_amount;
                else macro_mackie_amount=live_amount;

                character_switch_target_model=macro_character_model;
                character_switch_pending = true;
                macro_character_wet = live_amount;
            }
            character_button_down = down;
            return true;
        }

        case CC_MACRO_DECAY_LEGACY:
        case CC_MACRO_TAIL_DELAY_LEGACY:
        case CC_MACRO_KICK_SHAPE_LEGACY:
        case CC_BUTTON_REVERSE_BASS_LEGACY:
        case CC_BUTTON_TAIL_DELAY_LEGACY:
        case CC_BUTTON_PUMP_LEGACY:
        {
            /*
             * Consume but ignore. This prevents old controller traffic
             * from corrupting the new explicit-state protocol.
             */
            return true;
        }


        default:
            return false;
    }
}


/* ============================================================
   MIDI BYTE PARSER
   ============================================================ */

static void ProcessMidiByte(uint8_t byte)
{
    /*
     * START
     */
    if(byte == 0xFA)
    {
        midi_running = true;
        euro_clock_phase=0;

        /*
         * Reset the performance quantization grid.
         */
        perf_clock_pulse_count = 0;
        perf_sixteenth_pending = false;
        perf_quarter_pending = false;

        hw.SetLed(true);

        return;
    }


    /*
     * CONTINUE: resume without resetting the grid. The pulse count kept
     * its position at Stop, so the next clock carries on from there.
     */
    if(byte == 0xFB)
    {
        midi_running = true;
        hw.SetLed(true);
        return;
    }


    /*
     * STOP
     */
    if(byte == 0xFC)
    {
        midi_running = false;
        note_gate = false;
        active_kick_note = 255;
        memset(kick_note_holds,0,sizeof(kick_note_holds));

        /*
         * There may be no next kick on which to consume a normal
         * quantized OFF request. Force-disable is still processed inside
         * the audio callback and therefore still fades out safely.
         */
        PostStutterCommand(
            QUANT_FX_FORCE_DISABLE
        );

        looper_quantized_command =
            QUANT_FX_FORCE_DISABLE;

        macro_fx_value_stutter = 0.0f;
        macro_fx_value_looper = 0.0f;


        /*
         * No further quarter pulses will arrive to land a beat-quantized
         * request on, so honour what was waiting instead of swallowing it.
         */
        if(tail_delay_pending_state >= 0)
        {
            tail_delay_enabled =
                tail_delay_pending_state > 0;

            tail_delay_pending_state = -1;
        }


        if(fx_reset_pending)
        {
            fx_reset_pending = false;

            ClearAllK1FxExceptPump();
        }


        hw.SetLed(false);

        return;
    }


    /*
     * CLOCK.
     *
     * The original kick itself still does not depend on MIDI clock.
     * Clock is only used by the ADDED performance effects.
     */
    if(byte == 0xF8)
    {
        // Forward received timing clocks even when the sender is stopped.
        // No free-running oscillator invents ticks after input clock stops.
        if(euro_clock_phase==0)euro_clock_pulse.Request();
        euro_clock_phase=(euro_clock_phase+1)%EURO_CLOCK_DIVIDER;
        uint32_t now =
            System::GetNow();


        if(perf_clock_last_ms != 0)
        {
            uint32_t dt =
                now -
                perf_clock_last_ms;


            /*
             * Realistic MIDI clock period range.
             */
            if(dt >= 2 &&
               dt <= 100)
            {
                float measured_quarter =
                    static_cast<float>(
                        dt
                    ) *
                    24.0f;


                /*
                 * Smooth clock timing enough to avoid delay zipper/jitter.
                 */
                perf_quarter_note_ms =
                    perf_quarter_note_ms *
                    0.88f +
                    measured_quarter *
                    0.12f;


                perf_quarter_note_ms =
                    ClampAdded(
                        perf_quarter_note_ms,
                        120.0f,
                        1200.0f
                    );
            }
        }


        perf_clock_last_ms =
            now;


        // Start resets the count to 0; per the MIDI spec the first clock
        // after Start IS the downbeat, so test the index of this clock
        // (0, 24, 48...) before counting it: beats land on F8 #1, #25, #49.
        const uint32_t pulse_index = perf_clock_pulse_count++;
        if(midi_running && pulse_index%96==0 && fx_bar_reset_mask){
            const uint16_t resets=fx_bar_reset_mask;fx_bar_reset_mask=0;
            const uint8_t cc[]={30,31,32,33,34,35,36,37,38,93};
            for(uint8_t i=0;i<10;++i)if(resets&(1u<<i))HandleSixMacroCC(cc[i],i==9?64:0);
        }


        if(
            (
                pulse_index %
                6
            ) == 0
        )
        {
            perf_sixteenth_pending =
                true;
        }


        if(
            (
                pulse_index %
                24
            ) == 0
        )
        {
            perf_quarter_pending =
                true;
        }


        return;
    }


    /*
     * Other realtime messages.
     */
    if(byte >= 0xF8)
        return;


    /*
     * Status byte.
     */
    if(byte & 0x80)
    {
        /*
         * System common messages are not needed here.
         */
        if(byte >= 0xF0)
        {
            midi_running_status = 0;
            midi_data_count = 0;

            return;
        }


        midi_running_status = byte;
        midi_data_count = 0;

        return;
    }


    /*
     * Ignore stray data.
     */
    if(midi_running_status == 0)
        return;


    uint8_t type=midi_running_status & 0xF0;
    uint8_t channel=midi_running_status & 0x0F;
    // ALL channel messages must consume their data, including ignored ones.
    // Otherwise pitch bend / aftertouch running status overflows midi_data[2].
    uint8_t length=(type==0xC0 || type==0xD0) ? 1 : 2;
    if(midi_data_count>=length) midi_data_count=0;
    midi_data[midi_data_count++]=byte & 0x7F;
    if(midi_data_count<length) return;
    midi_data_count=0;

    /*
     * --------------------------------------------------------
     * CHANNEL 15 CONTROL CHANGE = ADDED PERFORMANCE FX
     * --------------------------------------------------------
     */
    if(type == 0xB0)
    {
        uint8_t cc =
            midi_data[0];


        uint8_t value =
            midi_data[1];


        midi_data_count = 0;


        if(channel ==
           MIDI_CHANNEL_KICK)
        {
            if(cc==120 || cc==123){
                note_gate=false;
                active_kick_note=255;
                memset(kick_note_holds,0,sizeof(kick_note_holds));
                return;
            }
#if KICK_CPU_PROFILE && defined(__arm__)
            bench_cc[cc & 127u] = uint8_t(value | 0x80u);   // top bit: received
#endif
            HandleSixMacroCC(
                cc,
                value
            );
        }


        return;
    }


    if(
        type == 0x90 ||
        type == 0x80
    )
    {
        uint8_t note =
            midi_data[0];


        uint8_t velocity =
            midi_data[1];


        midi_data_count = 0;


        /*
         * ----------------------------------------------------
         * CHANNEL 15 = KICK
         * ----------------------------------------------------
         */
        if(channel == MIDI_CHANNEL_KICK)
        {
            if(type == 0x90)
            {
                if(velocity>0)euro_kick_pulse.Request();
                HandleKickNoteOn(
                    note,
                    velocity
                );
            }
            else
            {
                HandleKickNoteOff(
                    note
                );
            }

            return;
        }
    }
}


/* ============================================================
   MIDI SERVICE
   ============================================================ */

static void ServiceMidi()
{
    // A 1024-byte interrupt-fed queue retains 327 ms of full-rate MIDI.
    // A gap marker invalidates both partial messages and running status.
    uint16_t received;
    unsigned budget=32; // bounded foreground work; audio IRQ owns voice state
    while(!kick_trigger_pending && budget-- && midi_rx.Pop(received))
    {
        if(received & MidiRxQueue::GAP)
        {
            midi_running_status=0; midi_data_count=0;
            kick_tail_pitch_pending=false;
            note_gate=false;active_kick_note=255;
            memset(kick_note_holds,0,sizeof(kick_note_holds));
        }
#if KICK_CPU_PROFILE && defined(__arm__)
        // a channel message, not line noise from an unpowered sequencer
        if(!(received & MidiRxQueue::GAP) && (received & 0xffu) >= 0x80u && (received & 0xffu) < 0xf0u)
            bench_midi_seen = true;
#endif
        ProcessMidiByte(static_cast<uint8_t>(received));
    }

    /*
     * Existing MIDI RUN heartbeat.
     */
    if(midi_running)
    {
        static uint32_t last_blink = 0;

        uint32_t now =
            System::GetNow();


        if(now - last_blink >= 250)
        {
            last_blink = now;

            static bool state = false;

            state = !state;

            hw.SetLed(state);
        }
    }
}


/* ============================================================
   AUDIO CALLBACK
   ============================================================ */

/*
 * Amp-envelope opening for a generated hit. The new voice reaches the
 * envelope only after the 48-sample dry/character alignment plus
 * KICK_VOICE_LATENCY_SAMPLES of voice latency. Until then the envelope holds
 * the gain it had at the trigger, so whatever it was gating stays gated; it
 * then opens to 1 inside the latency window, where the dry path carries only
 * the outgoing hit, which the callback pre-scales by start/gain to stay
 * continuous. The new hit's onset is therefore the voice's own and identical
 * on every hit. `age` is in samples since the trigger.
 */
static float AmpEnvVoiceOpenGain(uint32_t age, float start, uint32_t alignment)
{
    if(age < alignment) return start;
    const uint32_t into = age - alignment + 1u;
    if(into >= KICK_VOICE_LATENCY_SAMPLES) return 1.0f;
    return start + (1.0f - start) *
        SmoothstepAdded(float(into) / float(KICK_VOICE_LATENCY_SAMPLES));
}

static void AudioCallback(
    AudioHandle::InputBuffer in,
    AudioHandle::OutputBuffer out,
    size_t size)
{
#if defined(__arm__)
    uint32_t cycle_start=DWT->CYCCNT;
    // First thing: the block made in the last call goes to the converter.
    int32_t* handover_tx = nullptr;
    uint32_t handover_half = 0;
    {
        const uint32_t words = uint32_t(size) * 4u;
        DMA_Stream_TypeDef* const tx_stream = SaiTxStream();
        const uintptr_t base = uintptr_t(tx_stream->M0AR);
        // Only libDaisy's own output buffer: in the uncached first 32 KB of
        // the second RAM bank, one circular buffer of two halves.
        if(size <= OutputHandover::MAX && base >= 0x30000000u &&
           base + words * 4u <= 0x30008000u && tx_stream->NDTR <= words)
        {
            const uint32_t rx_pos = (words - SaiRxStream()->NDTR) % words;
            handover_half = rx_pos >= words / 2u ? 0u : words / 2u;
            handover_tx = reinterpret_cast<int32_t*>(base);
            output_handover.Begin(handover_tx, handover_half, unsigned(size),
                                  [](float x){ return f2s24(x); });
        }
    }
#endif
    PROF_START();
#if KICK_CPU_PROFILE && defined(__arm__)
    {
        bench_words = uint32_t(size) * 4u;
        const uint32_t rx_pos = (bench_words - BenchRxStream()->NDTR) % bench_words;
        bench_half_start = rx_pos >= bench_words / 2u ? 0u : bench_words / 2u;
        const uint32_t tx_pos = (bench_words - BenchTxStream()->NDTR) % bench_words;
        ++bench_tx_lead[((tx_pos + bench_words - bench_half_start) % bench_words) & 7u];
    }
#endif
    ServiceEuroOutputs(static_cast<uint32_t>(size));

    /* Raw 909 path: source -> optional three-band BPF / character model ->
     * clocked reverse -> tail gate -> routed internal reverb -> AHD output
     * envelope. Standalone
     * HPF/LPF, crossover, protected bands and master FX stay out of this path. */
    static bool raw_was_external = false;
    static uint32_t raw_kick_age_samples = UINT32_MAX;
    static uint32_t amp_hold_samples_for_hit = 0;
    // TAIL (AMP ENV HOLD) fully clockwise = no cut: DECAY alone sets the
    // kick's length, as on the older engine.
    static bool amp_hold_open_for_hit = false;
    static float amp_env_gain = 0.0f;
    static float amp_env_trigger_start_gain = 0.0f;
    static bool amp_env_voice_attack = false;
    static float tail_start_smooth = 64.0f / 127.0f;
    static float tail_enable_smooth = 0.0f;
    static float tail_pump_smooth = 1.0f;
    if(external_kick_mode_target && !raw_was_external)
    {
        kick_voice.Reset();
        kick_voice_previous.Reset();
        kick_voice_handoff_age = RAW_909_RETRIGGER_SAMPLES;
        kick_overlay_voice.Reset();kick_overlay_previous.Reset();
        kick_overlay_handoff_age=kick_overlay_attack_age=RAW_909_RETRIGGER_SAMPLES;
        kick_overlay_mackie.Reset();
        kick_overlay_mackie_flush_samples=0;
        kick_overlay_hpf_x1=kick_overlay_hpf_y1=0.f;
    }
    raw_was_external = external_kick_mode_target;

    const uint32_t block_now_ms = System::GetNow();
    character_shed_active = int32_t(character_shed_until_ms - block_now_ms) > 0;

    const bool quarter_edge = perf_quarter_pending;
    held_fx_engine.BeginBlock(held_fx_control, block_now_ms, midi_running,
        kick_trigger_pending, quarter_edge, perf_quarter_note_ms,
        static_cast<unsigned>(size));
    if(held_fx_engine.ratchetTrigger || held_fx_engine.retriggerTrigger)
        kick_trigger_pending = true;
#if KICK_AUDIO_IN
    // Pad 5 repeats the last quarter note of the audio input while held.
    if(quarter_edge) ext_stutter.Edge();
    const bool ext_stutter_held =
        (held_fx_engine.layers & heldfx::EXT_STUTTER) != 0;
#endif

    // Pad 9 holds a random three-layer BPF; pad 13 sweeps one full-gain band
    // once per bar. Both borrow the Menu 2 BPF and restore it on release.
    // Pad 13 wins while both are held; pad 9's bands return when 13 lifts.
    static bool raw_kick_bpf_override = false;
    static uint8_t raw_kick_bpf_saved_count = 0;
    static float raw_kick_bpf_saved_hz[3] = {};
    static bool bpf_lfo_was_on = false;
    const uint32_t clock_pulses = perf_clock_pulse_count;
    const float beat_offset = clock_pulses
        ? float((clock_pulses - 1u) % 24u) / 24.0f : 0.0f;
    const bool bpf_lfo_on = kick_bpf_lfo.Advance(kick_bpf_lfo_target,
        midi_running, kick_trigger_pending, quarter_edge, beat_offset,
        perf_quarter_note_ms * 0.001f, static_cast<unsigned>(size), SAMPLE_RATE);
    const bool raw_held_kick_bpf =
        held_fx_engine.KickBpfForKick(kick_trigger_pending) && !bpf_lfo_on;
    const bool raw_bpf_engaged = held_fx_engine.KickBpfEngaged() || bpf_lfo_on;
    if(raw_bpf_engaged && !raw_kick_bpf_override)
    {
        raw_kick_bpf_saved_count = macro_bpf_layer_count;
        for(int band = 0; band < 3; ++band)
            raw_kick_bpf_saved_hz[band] = macro_bpf_target_hz[band];
        raw_kick_bpf_override = true;
    }
    else if(!raw_bpf_engaged && raw_kick_bpf_override)
    {
        macro_bpf_layer_count = raw_kick_bpf_saved_count;
        macro_bpf_layer_count_latched = raw_kick_bpf_saved_count;
        for(int band = 0; band < 3; ++band)
            macro_bpf_target_hz[band] = raw_kick_bpf_saved_hz[band];
        raw_kick_bpf_override = false;
    }
    // A held pad or the LFO owns the centres: they move at its pace (5 ms),
    // and so does the return to the knob's values when it lets go.
    if(raw_bpf_engaged || raw_kick_bpf_override)
        for(int band = 0; band < 3; ++band) macro_bpf_knob_glide_samples[band] = 0;
    if(bpf_lfo_on)
    {
        macro_bpf_layer_count = 1;
        macro_bpf_layer_count_latched = 1;
        macro_bpf_target_hz[0] = kick_bpf_lfo.hz;
    }
    else if(raw_held_kick_bpf ||
            (bpf_lfo_was_on && raw_bpf_engaged && held_fx_engine.kickBpfSet))
    {
        macro_bpf_layer_count = 3;
        if(!raw_held_kick_bpf) macro_bpf_layer_count_latched = 3;
        for(int band = 0; band < 3; ++band)
            macro_bpf_target_hz[band] = held_fx_engine.kickBpfHz[band];
    }
    bpf_lfo_was_on = bpf_lfo_on;
    if(external_kick_mode_target && !raw_bpf_engaged)
        macro_bpf_layer_count_latched = macro_bpf_layer_count;

    if(quarter_edge)
    {
        added_performance_fx.OnQuarter();
        perf_quarter_pending = false;
        perf_sixteenth_pending = false;
        if(tail_delay_pending_state >= 0)
        {
            tail_delay_enabled = tail_delay_pending_state > 0;
            tail_delay_pending_state = -1;
        }
    }

    if(kick_trigger_pending)
    {
        kick_trigger_pending = false;
        if(reverse_disable_pending)
        {
            reverse_bass_enabled = false;
            reverse_disable_pending = false;
        }
        if(reverse_enable_pending)
        {
            reverse_bass_enabled = true;
            reverse_enable_pending = false;
        }
        if(kick_pending_preset_valid)
        {
            const uint8_t pitch=kick_pending_preset[0];
            kick_frequency=ClampAdded(MidiNoteToFrequency(pitch),
                                      KICK_CHROMATIC_MIN_HZ,
                                      KICK_CHROMATIC_MAX_HZ);
            macro_decay_target=float(kick_pending_preset[1])/127.f;
            macro_kick_shape=float(kick_pending_preset[2])/127.f;
            kick_sweep_time=float(kick_pending_preset[3])/127.f;
            kick_tail_pitch_cc=kick_pending_preset[4];
            kick_tail_pitch_pending=true;
            kick_pending_preset_valid=false;
        }
        // Pad 1 suppresses each new generated hit at its trigger boundary.
        // Keep the existing voice/tails running so muting a hit never chops
        // the decay that was already in progress.
        const bool suppress_new_hit = kick_temp_mute_target &&
                                      !external_kick_mode_target;
        macro_bpf_return_bank.SetFundamental(kick_frequency);
        ext_sidechain.SetFundamental(kick_frequency);
        if(!external_kick_mode_target && !suppress_new_hit)
            TriggerKickVoice(last_velocity);
        macro_bpf_layer_count_latched = raw_held_kick_bpf ? 3 : macro_bpf_layer_count;
        if(!suppress_new_hit){
            added_performance_fx.TriggerKick();
            macro_whole_kick_reverse.Trigger();
            kick_reverb.Trigger();
            amp_env_trigger_start_gain = amp_env_gain;
            // A generated hit sets its own onset; the envelope only opens
            // behind it (AmpEnvVoiceOpenGain). An external source keeps the
            // 1 ms ramp from the current gain, and so does a legato bass
            // note (SHAPE 0): its voice carries phase and level over, so it
            // is already sounding when the envelope opens and a 7-sample
            // opening would click.
            amp_env_voice_attack = !external_kick_mode_target &&
                                   external_kick_mode_mix < 0.000001f &&
                                   !kick_voice.sustained;
            kick_voice_previous_level = amp_env_voice_attack ? amp_env_gain : 1.0f;
            raw_kick_age_samples = 0;
            const float sweep_ms = KickSweepTimeMs(kick_sweep_time);
            const float whole_note_ms = perf_quarter_note_ms*4.0f;
            const uint8_t hold_cc = static_cast<uint8_t>(
                Clamp01Added(macro_amp_hold)*127.f + 0.5f);
            const float hold_ms = kickdaisy::ampHoldMs(hold_cc,sweep_ms,whole_note_ms);
            amp_hold_samples_for_hit = static_cast<uint32_t>(hold_ms*0.001f*SAMPLE_RATE);
            amp_hold_open_for_hit = hold_cc >= 127 ||
                kick_temp_decay_active || macro_decay_target >= 126.f/127.f;
        }
    }

    {
        float mix = param_bpf_return;
        // A held BPF pad (9 or 13) is heard even with BPF MIX turned
        // down: it plays at the default level or the knob's, whichever
        // is higher.
        float target = param_bpf_return_target;
        if(raw_bpf_engaged && target < PARAM_BPF_RETURN_DEFAULT)
            target = PARAM_BPF_RETURN_DEFAULT;
        mix += (target - mix) * fminf(1.0f, float(size) * PARAM_BPF_RETURN_SLEW);
        if(fabsf(target - mix) < .0001f) mix = target; // lands on 0 exactly
        param_bpf_return = mix;
    }
    param_line_gain +=
        (param_line_gain_target - param_line_gain) * PARAM_GAIN_SLEW;
    param_tube_gain +=
        (param_tube_gain_target - param_tube_gain) * PARAM_GAIN_SLEW;
    macro_bpf_return_bank.Update(static_cast<unsigned>(size));

    PROF_END(PROF_PRE);
    for(size_t i = 0; i < size; ++i)
    {
        external_kick_mode_mix +=
            ((external_kick_mode_target ? 1.0f : 0.0f) - external_kick_mode_mix) *
            RAW_909_SOURCE_SMOOTH_A;

#if !KICK_AUDIO_IN
        // The audio input pathway is parked (see KICK_AUDIO_IN): muted.
        const float external_pumped = 0.0f;
#else
#if KICK_CPU_PROFILE && defined(__arm__)
        // Bench: input 2 is a measuring input (the Seed's own output looped
        // back to it), so it stays out of the mix.
        float external = in[EXTERNAL_INPUT_CHANNEL_1][i] * EXTERNAL_INPUT_1_GAIN;
#else
        float external = in[EXTERNAL_INPUT_CHANNEL_1][i] * EXTERNAL_INPUT_1_GAIN
                       + in[EXTERNAL_INPUT_CHANNEL_2][i] * EXTERNAL_INPUT_2_GAIN;
#endif
        if(!std::isfinite(external)) external = 0.0f;
        // The input's 90 Hz high-pass, when it is switched on: first in the
        // chain, so everything after it (the bypass included) gets the
        // input without its low end. Off, it returns the sample it was given.
        external = ext_input_highpass.Process(external, ext_in_hpf_on);
        // Then pad 5's beat repeat, also heard on every route, the bypass
        // included; the kick ducks the loop like the input. Not held, it
        // returns the sample it was given.
        external = ext_stutter.Process(external, ext_stutter_held,
                                       perf_quarter_note_ms);
        // The inputs as they arrived: what the bypass sends to the mix.
        const float external_direct = external;
        const uint8_t ext_route = ext_in_route;
        ext_bypass_mix += ((ext_route == 2 ? 1.0f : 0.0f) - ext_bypass_mix) *
                          RAW_909_SOURCE_SMOOTH_A;
        if(ext_route == 2 ? ext_bypass_mix > 0.9999f : ext_bypass_mix < 0.0001f)
            ext_bypass_mix = ext_route == 2 ? 1.0f : 0.0f;
        const bool ext_bypassed = ext_bypass_mix >= 1.0f;
        float external_pumped;
        if(ext_bypassed)
        {
            // Nothing of the stage runs on the input. The PUMP keeps its
            // clock (it is fed silence) so it is in step when it returns.
            (void)added_performance_fx.pump.Process(0.0f, perf_quarter_note_ms);
            external_pumped = external;
        }
        else
        {
            /* An unplugged input is not silent; idle, the gate keeps its
             * noise out of the mix. In use the gate stays open: it shut on
             * anything under -46 dBFS, which chopped a quiet source. */
            external = external_input_gate.Process(external, ext_route != 0);
            external_pumped = added_performance_fx.pump.Process(
                external, perf_quarter_note_ms);
        }
#endif
        KickVoiceOut voice, previous_voice;
        kick_voice_previous.Process(previous_voice);
        kick_voice.Process(voice);
        if(kick_voice_handoff_age < RAW_909_TAIL_RELEASE_SAMPLES)
        {
            const float t = float(kick_voice_handoff_age) /
                            float(RAW_909_TAIL_RELEASE_SAMPLES);
            // Keep the new strike at full level and release only the old
            // tail with a zero-slope 1 ms fade. The old tail is gone before
            // the new voice reaches its first peak.
            // The outgoing hit continues at the level the amp envelope was
            // passing (kick_voice_previous_level), compensated for the
            // envelope's scheduled opening, so a gated-off tail is not
            // brought back underneath the new hit.
            float previous_level = kick_voice_previous_level;
            if(previous_level < 1.0f)
            {
                const float open = AmpEnvVoiceOpenGain(
                    kick_voice_handoff_age + uint32_t(clean_alignment.delay),
                    previous_level, uint32_t(clean_alignment.delay));
                previous_level = open > 0.0f ? previous_level / open : 0.0f;
            }
            voice.punch += previous_voice.punch * (1.0f-SmoothstepAdded(t)) *
                           previous_level;
            if(++kick_voice_handoff_age >= RAW_909_TAIL_RELEASE_SAMPLES)
                kick_voice_previous.active = false;
        }
        KickVoiceOut overlay, overlay_previous;
        bool overlay_layer_active =
            kick_overlay_voice.active || kick_overlay_previous.active;
        kick_overlay_previous.Process(overlay_previous);
        kick_overlay_voice.Process(overlay);
        float overlaySample=overlay.punch;
        if(kick_overlay_handoff_age < RAW_909_RETRIGGER_SAMPLES){
            float t=float(kick_overlay_handoff_age)/float(RAW_909_RETRIGGER_SAMPLES);
            float fade=SmoothstepAdded(t);
            overlaySample=overlay_previous.punch*(1.f-fade)+overlaySample*fade;
            if(++kick_overlay_handoff_age>=RAW_909_RETRIGGER_SAMPLES)
                kick_overlay_previous.active=false;
        }
        if(kick_overlay_attack_age < 96u){
            overlaySample*=SmoothstepAdded(float(kick_overlay_attack_age)/96.f);
            ++kick_overlay_attack_age;
        }
        // The oscillator's level into everything after it (see
        // KICK_OSCILLATOR_LEVEL): 6 dB down leaves the distortions, the BPF
        // bank's clips and the bus compressor that much more room.
        voice.punch *= KICK_OSCILLATOR_LEVEL;
        overlaySample *= KICK_OSCILLATOR_LEVEL;
        float raw = voice.punch +
                    (external_pumped - voice.punch) * external_kick_mode_mix;
        if(!std::isfinite(raw)) raw = 0.0f;
        PROF_END(PROF_VOICE);

        /* The clean kick is layered back in beside the distorted one (see
         * MacroCharacterProcessor). The BPF bank then hears the kick as it
         * leaves that stage and adds its resonant bands on top; with BPF
         * MIX at 0 it adds nothing. */
        const float dry = clean_alignment.Process(raw);
        float output_sample = macro_character_processor.ProcessWet(dry, raw);
        PROF_END(PROF_CHAR);
        output_sample += macro_bpf_return_bank.Process(output_sample, param_bpf_return);
        PROF_END(PROF_BPF);

        output_sample = held_fx_engine.ProcessKick(output_sample);
        output_sample = macro_whole_kick_reverse.Process(output_sample);

        // Tempo-locked hard gate. Smoothstep edges reach exact silence without
        // discontinuities; the short bounded slew also protects retriggers or
        // a state change that lands while the gate is closed. Reverb follows
        // the gate; the final AHD envelope then cuts the complete kick bus.
        tail_start_smooth += (Clamp01Added(macro_tail_start) - tail_start_smooth) * 0.001f;
        tail_enable_smooth = tail_delay_enabled ? 1.0f : 0.0f;
        float gate_target = 1.0f;
        if(raw_kick_age_samples != UINT32_MAX && tail_enable_smooth > 0.5f)
        {
            const float age = static_cast<float>(raw_kick_age_samples) / SAMPLE_RATE;
            // PUNCH END (CC67) maps to 40..150 ms, the same map as the
            // Teensy display and the pad 4/12 decay override.
            const float tail_start_value = tail_start_smooth * 127.0f;
            const float start_ms = 40.0f + tail_start_value * (110.0f / 127.0f);
            const float start_seconds = start_ms * 0.001f;
            const float elapsed = age - start_seconds;
            const float edge = kick_cutoff_enabled
                ? (0.002f + 0.058f * Clamp01Added(kick_cutoff_time))
                : 0.003f;
            const float reopen_edge = 0.003f;
            constexpr float gap = 0.032f;
            if(elapsed >= 0.0f && elapsed < edge)
                gate_target = 1.0f - SmoothstepAdded(elapsed / edge);
            else if(elapsed >= edge && elapsed < edge + gap)
                gate_target = 0.0f;
            else if(elapsed >= edge + gap && elapsed < edge + gap + reopen_edge)
                gate_target = SmoothstepAdded((elapsed - edge - gap) / reopen_edge);
        }
        // Bound gain movement to a 3 ms edge if a hit restarts the gate phase
        // or the quantized enable state changes while it is closed.
        const float gate_step = 1.0f / (0.003f * SAMPLE_RATE);
        const float gate_delta = gate_target - tail_pump_smooth;
        tail_pump_smooth += ClampAdded(gate_delta, -gate_step, gate_step);
        const float pump=tail_pump_smooth;
        output_sample *= pump;
        // Apply the AHD to the dry kick/effect send. Reverb and delay receive
        // the shaped signal, so their tails are not abruptly cut by the amp
        // envelope itself.
        float amp_env_target = 0.0f;
        if(raw_kick_age_samples != UINT32_MAX)
        {
            constexpr uint32_t attack_samples = uint32_t(0.001f*SAMPLE_RATE);
            constexpr uint32_t release_samples = uint32_t(0.020f*SAMPLE_RATE);
            const uint32_t age = raw_kick_age_samples;
            const uint32_t voice_open_end = amp_env_voice_attack
                ? uint32_t(clean_alignment.delay) + KICK_VOICE_LATENCY_SAMPLES : 0u;
            if(age < voice_open_end)
            {
                // Every generated hit reaches this point at full gain, however
                // the previous hit's envelope ended; nothing gated is reopened.
                amp_env_target = AmpEnvVoiceOpenGain(age, amp_env_trigger_start_gain,
                                                     uint32_t(clean_alignment.delay));
                amp_env_gain = amp_env_target;
            }
            else if(age < attack_samples)
                amp_env_target = amp_env_trigger_start_gain +
                    (1.0f-amp_env_trigger_start_gain) *
                    SmoothstepAdded(float(age)/attack_samples);
            else if(amp_hold_open_for_hit || age < attack_samples+amp_hold_samples_for_hit)
                amp_env_target = 1.0f;
            else if(age < attack_samples+amp_hold_samples_for_hit+release_samples)
                amp_env_target = 1.0f-SmoothstepAdded(
                    float(age-attack_samples-amp_hold_samples_for_hit)/release_samples);
        }
        const float amp_env_step=1.0f/(0.001f*SAMPLE_RATE);
        amp_env_gain += ClampAdded(amp_env_target-amp_env_gain,
                                   -amp_env_step,amp_env_step);
        output_sample *= amp_env_gain;
        float kick_reverb_amount=(fx_internal_routes & 2) ? param_reverb_amount : 0.0f;
        const bool dub_echo_active=kick_dub_echo_target && !external_kick_mode_target;
        if(dub_echo_active)kick_reverb_amount=fmaxf(kick_reverb_amount,.90f);
        output_sample = kick_reverb.Process(output_sample,kick_reverb_amount,dub_echo_active,
                                            !external_kick_mode_target);
        output_sample = kick_performance_hpf.Process(output_sample);
        const float level_target=(kick_temp_level_target && !external_kick_mode_target)?.12f:1.f;
        const float level_step=(level_target<kick_temp_level_gain)
            ?(.88f/(2.0f*SAMPLE_RATE))   // two-second fade down
            :(.88f/(.5f*SAMPLE_RATE));   // half-second recovery
        if(kick_temp_level_gain<level_target)
            kick_temp_level_gain=fminf(level_target,kick_temp_level_gain+level_step);
        else if(kick_temp_level_gain>level_target)
            kick_temp_level_gain=fmaxf(level_target,kick_temp_level_gain-level_step);
        output_sample*=kick_temp_level_gain;
        // Keep the added voice out of the current kick's distortion and shared
        // effect path. Process it through its independent Mackie/boost/HPF
        // chain, then sum near the output before the common safety ceiling.
        float overlay_high = 0.0f;
        if(overlay_layer_active)
            kick_overlay_mackie_flush_samples = KICK_OVERLAY_MACKIE_FLUSH_SAMPLES;
        else if(kick_overlay_mackie_flush_samples > 0)
            --kick_overlay_mackie_flush_samples;
        if(overlay_layer_active || kick_overlay_mackie_flush_samples > 0)
        {
            const float overlay_mackie =
                kick_overlay_mackie.Process(overlaySample, 1.0f);
            const float boosted_overlay = overlay_mackie * KICK_OVERLAY_EXTRA_GAIN;
            const float filtered_overlay = boosted_overlay - kick_overlay_hpf_x1 +
                                           KICK_OVERLAY_HPF_COEFF * kick_overlay_hpf_y1;
            kick_overlay_hpf_x1 = boosted_overlay;
            kick_overlay_hpf_y1 = filtered_overlay;
            const float flush_gain = overlay_layer_active
                ? 1.0f
                : SmoothstepAdded(float(kick_overlay_mackie_flush_samples) /
                                  KICK_OVERLAY_MACKIE_FLUSH_SAMPLES);
            overlay_high = filtered_overlay * flush_gain;
        }
        else
        {
            kick_overlay_mackie.Idle(0.f);
            kick_overlay_hpf_x1 = kick_overlay_hpf_y1 = 0.f;
        }
        output_sample += overlay_high;
        PROF_END(PROF_FX);
        // Output stage (see KICK OUTPUT STAGE): bus compressor, fixed trim
        // and KICK GAIN finish the kick. Only then does the EXT IN sidechain
        // compressor mix the input in, keyed by that finished kick:
        // it is the last stage (nothing limits the mix after it; past full
        // scale the output clips). No kick-only FX,
        // the bus compressor or KICK GAIN touches the input (its level is
        // EXT IN LEVEL), and the input never touches the kick. Off, and at
        // 0 dB, the input passes bit for bit.
        output_sample = kick_bus_compressor.Process(output_sample,
            kick_comp_amount, kick_comp_enabled);
        PROF_END(PROF_COMP);
        output_sample *= OUTPUT_KICK_TRIM;
        output_sample *= param_line_gain;
#if KICK_AUDIO_IN
        const float external_share = 1.0f - external_kick_mode_mix;
        ext_sidechain_key = output_sample * external_share;
        float external_ducked;
        if(ext_bypassed)
        {
            // Bypass: the compressor is not run at all.
            external_ducked = external_share * external_direct;
            ext_was_bypassed = true;
        }
        else
        {
            if(ext_was_bypassed){ ext_sidechain.Reset(); ext_was_bypassed = false; }
            const float processed = ext_sidechain.Process(
                external_pumped, ext_sidechain_key,
                ExtSidechainCompressor::Onset(raw_kick_age_samples));
            external_ducked = external_share *
                (processed + (external_direct - processed) * ext_bypass_mix);
        }
        output_sample += external_ducked;
#else
        const float external_ducked = 0.0f;   // parked: the kick alone
        (void)external_ducked;
#endif
        output_sample = output_clip.Process(output_sample);
        PROF_END(PROF_LIMIT);
        if(!std::isfinite(output_sample)) output_sample = 0.0f;
#if KICK_CPU_PROFILE && defined(__arm__)
        {
            const float xin = in[EXTERNAL_INPUT_CHANNEL_1][i];
            const float loop = in[EXTERNAL_INPUT_CHANNEL_2][i];
            bench_accum.loop_sq += double(loop) * loop;
            const float din = xin - bench_in_prev, dout = output_sample - bench_out_prev;
            bench_in_prev = xin; bench_out_prev = output_sample;
            bench_accum.in_sq += double(xin) * xin;
            bench_accum.in_diff_sq += double(din) * din;
            bench_accum.in_nyq += (bench_n++ & 1u) ? -xin : xin;
            if(fabsf(xin) > bench_accum.in_peak) bench_accum.in_peak = fabsf(xin);
            const float expected = external_ducked;
            const float residue = output_sample - expected;
            bench_accum.res_sq += double(residue) * residue;
            bench_accum.out_sq += double(output_sample) * output_sample;
            bench_accum.out_diff_sq += double(dout) * dout;
            const uint32_t live_n = bench_live_n;
            if(live_n < BENCH_LIVE_N)
            {
                float* const live = &bench_cap[0][0][0];
                live[live_n] = in[EXTERNAL_INPUT_CHANNEL_1][i];
                live[BENCH_LIVE_N + live_n] = ext_sidechain_key;
                live[2u * BENCH_LIVE_N + live_n] = output_sample;
                live[3u * BENCH_LIVE_N + live_n] = ext_sidechain.on ? ext_sidechain.gain : 1.0f;
                live[4u * BENCH_LIVE_N + live_n] = macro_character_wet;
                bench_live_n = live_n + 1u;
            }
            const uint32_t cap_n = bench_cap_n;
            if(cap_n < BENCH_CAP_N)
            {
                const uint8_t cs = bench_cap_state & 7u;
                bench_cap[cs][0][cap_n] = in[EXTERNAL_INPUT_CHANNEL_1][i];
                bench_cap[cs][1][cap_n] = in[EXTERNAL_INPUT_CHANNEL_2][i];
                bench_cap[cs][2][cap_n] = output_sample;
                bench_cap_n = cap_n + 1u;
                if(cap_n + 1u == BENCH_CAP_N) bench_cap_done = uint8_t(bench_cap_done | (1u << cs));
            }
        }
#endif
#if defined(__arm__)
        // What libDaisy copies in after this call is the block already
        // handed over above; this sample goes out at the start of the next.
        const float handed = handover_tx
            ? output_handover.Swap(unsigned(i), output_sample) : output_sample;
        out[KICK_OUTPUT_CHANNEL][i] = handed;
        out[EXTERNAL_OUTPUT_CHANNEL][i] = handed;
#else
        out[KICK_OUTPUT_CHANNEL][i] = output_sample;
        out[EXTERNAL_OUTPUT_CHANNEL][i] = output_sample;
#endif

        if(raw_kick_age_samples != UINT32_MAX && raw_kick_age_samples < UINT32_MAX - 1)
            ++raw_kick_age_samples;

#if defined(__arm__)
        if(KICK_USB_DIAGNOSTICS)
        {
            for(int c = 0; c < 2; ++c)
            {
                float x = in[c][i];
                diag_accum.sum[c] += x;
                diag_accum.sum_sq[c] += double(x) * x;
                if(fabsf(x) > diag_accum.peak[c]) diag_accum.peak[c] = fabsf(x);
            }
            if(fabsf(output_sample) > diag_accum.out_peak)
                diag_accum.out_peak = fabsf(output_sample);
        }
#endif
    }

#if defined(__arm__)
    if(handover_tx)
        output_handover.End(handover_tx, handover_half, unsigned(size),
                            [](float x){ return f2s24(x); });
    uint32_t raw_elapsed = DWT->CYCCNT - cycle_start;
    if(raw_elapsed > audio_max_cycles) audio_max_cycles = raw_elapsed;
    uint32_t raw_budget = uint32_t(SystemCoreClock / 48000u * size);
    if(raw_elapsed > raw_budget) ++audio_overruns;
#if KICK_CPU_PROFILE
    {
        PROF_END(PROF_FX);
        ProfBucket& b = prof_accum.bucket[character_shed_active ? 1 : 0];
        if(raw_elapsed > bench_worst[PROF_SECTIONS])
        {
            bench_worst[PROF_SECTIONS] = raw_elapsed;
            for(int s = 0; s < PROF_SECTIONS; ++s) bench_worst[s] = prof_block[s];
        }
        for(int s = 0; s < PROF_SECTIONS; ++s){ b.sum[s] += prof_block[s]; prof_block[s] = 0; }
        b.total += raw_elapsed; ++b.blocks;
        bench_last_elapsed = raw_elapsed;
        if(raw_elapsed > b.max_block) b.max_block = raw_elapsed;
        {
            const uint32_t period = uint32_t(SystemCoreClock / 48000u * size);
            const uint32_t finish = (prof_gap > period ? prof_gap - period : 0u) + raw_elapsed;
            if(finish > prof_finish_max) prof_finish_max = finish;
            if(finish > period) ++prof_finish_over;
        }
        {
            const uint32_t tx_pos = (bench_words - BenchTxStream()->NDTR) % bench_words;
            const uint32_t into = (tx_pos + bench_words - bench_half_start) % bench_words;
            ++bench_tx_taken[into < bench_words / 2u ? (into > 4u ? 4u : into) : 0u];
        }
        prof_accum.samples += size;
        if(prof_accum.samples >= 48000u && !prof_snapshot_ready)
        {
            for(int k = 0; k <= PROF_SECTIONS; ++k){ bench_worst_seen[k] = bench_worst[k]; bench_worst[k] = 0; }
            for(int k = 0; k < 8; ++k){ bench_tx_lead_seen[k] = bench_tx_lead[k]; bench_tx_lead[k] = 0; }
            for(int k = 0; k < 5; ++k){ bench_tx_taken_seen[k] = bench_tx_taken[k]; bench_tx_taken[k] = 0; }
            prof_snapshot = prof_accum;
            prof_accum = ProfStats{};
            bench_snapshot = bench_accum;
            bench_accum = BenchAudio{};
            prof_gap_max_seen = prof_gap_max; prof_gap_late_seen = prof_gap_late;
            prof_gap_max = prof_gap_late = 0;
            prof_finish_max_seen = prof_finish_max; prof_finish_over_seen = prof_finish_over;
            prof_finish_max = prof_finish_over = 0;
            prof_snapshot_ready = true;
        }
    }
#endif
    // Leaky count of near-deadline blocks: 8 net slow blocks shed the
    // character stage for 2 s. This timing excludes libDaisy's own DMA and
    // conversion work around the callback, hence less than 100%.
    //
    // It was 80%, from when a block had to be finished before the output
    // converter started on it; with the output handover a block has its
    // whole slot. At 80% this guard is the likely cause of Tube and RAT
    // dropping out with the BPF bank on (on for a moment, gone for 2 s,
    // over and over, Mackie unaffected; heard 18 Dec 2026): nothing else on
    // the board silences the distortion. The block times were not measured
    // on the board; see "Fast memory" in README.md for what was.
    static unsigned near_deadline_blocks = 0;
    if(raw_elapsed > raw_budget / 100u * (KICK_CPU_PROFILE ? 97u : 93u))
    {
        if(++near_deadline_blocks >= 8u)
        {
            near_deadline_blocks = 0;
            character_shed_until_ms = block_now_ms + 2000u;
            ++character_sheds;
        }
    }
    else if(near_deadline_blocks)
        --near_deadline_blocks;
    if(KICK_USB_DIAGNOSTICS)
    {
        if(raw_elapsed > diag_accum.max_cycles) diag_accum.max_cycles = raw_elapsed;
        diag_accum.samples += size;
        if(diag_accum.samples >= 48000u && !diag_snapshot_ready)
        {
            diag_snapshot = diag_accum;
            diag_accum = DiagStats{};
            diag_snapshot_ready = true;
        }
    }
#endif
    return;

    // Legacy processing is intentionally unreachable during the raw-909
    // phase of the redesign. Keep its code below for the later FX rebuild.
    held_fx_engine.BeginBlock(held_fx_control,System::GetNow(),midi_running,
        kick_trigger_pending,perf_quarter_pending,perf_quarter_note_ms,unsigned(size));
    if(held_fx_engine.ratchetTrigger || held_fx_engine.retriggerTrigger)kick_trigger_pending=true;

    // Held pads 1/9 temporarily take over the generated kick's three BPF
    // layers. The choice is made only at a kick boundary, so no filter
    // coefficient changes occur halfway through a hit; step 9 re-rolls here
    // on every base or clocked retrigger while held.
    static bool kick_bpf_override = false;
    static uint8_t kick_bpf_saved_count = 0;
    static float kick_bpf_saved_hz[3] = {};
    const bool held_kick_bpf = held_fx_engine.KickBpfForKick(kick_trigger_pending);
    if(held_fx_engine.KickBpfEngaged() && !kick_bpf_override){
        kick_bpf_saved_count=macro_bpf_layer_count;
        for(int i=0;i<3;++i)kick_bpf_saved_hz[i]=macro_bpf_target_hz[i];
        kick_bpf_override=true;
    }else if(!held_fx_engine.KickBpfEngaged() && kick_bpf_override){
        macro_bpf_layer_count=kick_bpf_saved_count;
        for(int i=0;i<3;++i)macro_bpf_target_hz[i]=kick_bpf_saved_hz[i];
        kick_bpf_override=false;
    }
    if(held_kick_bpf){
        macro_bpf_layer_count = 3;
        for(int i=0;i<3;++i) macro_bpf_target_hz[i]=held_fx_engine.kickBpfHz[i];
    }


    /*
     * --------------------------------------------------------
     * EVENT: KICK TRIGGER
     * --------------------------------------------------------
     */
    if(kick_trigger_pending)
    {
        kick_trigger_pending = false;


        /*
         * ====================================================
         * NEXT-KICK REVERSE STATE COMMIT
         * ====================================================
         *
         * OFF is always committed here, never mid-hit.
         * ON is also committed here only if the code-level option above
         * is changed to disallow mid-kick enable.
         */
        if(reverse_disable_pending)
        {
            reverse_bass_enabled = false;
            reverse_disable_pending = false;
        }


        if(reverse_enable_pending)
        {
            reverse_bass_enabled = true;
            reverse_enable_pending = false;
        }


        /*
         * Deterministic monophonic voice: fixed phase/envelope reset.
         * No previous-hit phase or bass trajectory is carried forward.
         */
        TriggerKickVoice(kick_tail_pitch_pending ? kick_tail_pitch_cc : last_velocity);
        kick_tail_pitch_pending = false;


        /* Latch the BPF layer count for this hit; see the declaration. */
        macro_bpf_layer_count_latched = held_kick_bpf ? 3 : macro_bpf_layer_count;

        // All generator/character/filter history resets. Continuity belongs
        // to a single finite bridge after the final filter, not bass layers.
        // In EXT KICK the input is continuous audio. Resetting the filters or
        // nonlinear history on each MIDI note would inject clicks into it.
        if(!external_kick_mode_target && external_kick_mode_mix < 0.001f)
        {
            kick_output_bridge.Trigger();
            final_infrasonic_hpf.Reset();
            character_highpass.ClearState();
            clean_lowpass.ClearState();
            clean_bass_shelf.ClearState();
            clean_alignment.Reset();
            macro_bpf_return_bank.Reset();
            kick_reverb.Trigger();
            external_reverb.Trigger();
            macro_whole_kick_reverse.Trigger();
            macro_character_processor.Trigger();
        }

        added_performance_fx.TriggerKick();


        /*
         * CHOP / LOOPER ON-OFF is quantized to THIS kick boundary.
         */
        added_performance_fx.OnKickBoundary();
    }



    /*
     * Consume any transport-stop safety commands in the AUDIO thread.
     */
    added_performance_fx.ServiceImmediateSafety();


    /* SHAPE=0 is legato: MIDI note-on changes pitch without resetting phase
     * or the envelope, and only a matching note-off closes that note's gate. */


    /*
     * ADDED clock-grid events.
     *
     * They are consumed at the audio-block boundary so buffer state
     * changes cannot occur halfway through a sample operation.
     */
    if(perf_sixteenth_pending)
    {
        perf_sixteenth_pending =
            false;

        added_performance_fx.OnSixteenth();
    }


    if(perf_quarter_pending)
    {
        perf_quarter_pending =
            false;


        if(tail_delay_pending_state >= 0)
        {
            tail_delay_enabled =
                tail_delay_pending_state > 0;

            tail_delay_pending_state = -1;
        }


        if(fx_reset_pending)
        {
            fx_reset_pending = false;

            ClearAllK1FxExceptPump();
        }


        added_performance_fx.OnQuarter();
    }



    /*
     * Macro-4 BPF layer frequency smoothing/coefficient update.
     */
    /* Slew the mix gains toward their CC targets; see their declarations. */
    param_line_gain    += (param_line_gain_target    - param_line_gain)    * PARAM_GAIN_SLEW;
    param_mackie_gain  += (param_mackie_gain_target  - param_mackie_gain)  * PARAM_GAIN_SLEW;
    param_tube_gain += (param_tube_gain_target - param_tube_gain) * PARAM_GAIN_SLEW;
    macro_bpf_return_bank.Update(static_cast<unsigned>(size));


    for(size_t i = 0;
        i < size;
        ++i)
    {
        /* Hard digital isolation: begin both physical outputs at silence. */
        out[KICK_OUTPUT_CHANNEL][i] = 0.0f;
        out[EXTERNAL_OUTPUT_CHANNEL][i] = 0.0f;
        /* ====================================================
           GENERATOR: SWEPT BODY + CLEAN BASS SHELF
           ==================================================== */

        kick_punch_gain_smoothed +=
            (param_punch_gain - kick_punch_gain_smoothed) *
            KICK_GAIN_SMOOTH_A;

        kick_sub_gain_smoothed +=
            (param_sub_gain - kick_sub_gain_smoothed) *
            KICK_GAIN_SMOOTH_A;

        external_kick_mode_mix +=
            ((external_kick_mode_target ? 1.0f : 0.0f) - external_kick_mode_mix) *
            EXT_KICK_MODE_SMOOTH_A;
        float external_input_raw =
            in[EXTERNAL_INPUT_CHANNEL_1][i] * EXTERNAL_INPUT_1_GAIN;
        if(!std::isfinite(external_input_raw)) external_input_raw = 0.0f;


        KickVoiceOut voices;

        kick_voice.Process(voices);

        // EXT KICK replaces the oscillator at the common source point, so
        // clean SUB/punch and BPF+Mackie/Tube receive the same external kick.
        const float kick_source =
            voices.punch + (external_input_raw - voices.punch) * external_kick_mode_mix;
        // External kick audio already has its own envelope; do not mute it
        // simply because no MIDI note is currently holding the synth gate.
        const float kick_gate =
            voices.gate + (1.0f - voices.gate) * external_kick_mode_mix;

        // One kick feeds clean and dirty lanes. SUB now boosts existing lows
        // in the clean lane; it cannot add a new pitch or drive the clipper.
        float dry = clean_alignment.Process(
            clean_bass_shelf.Process(clean_lowpass.Process(kick_source),
                                     kick_sub_gain_smoothed) * kick_punch_gain_smoothed);
        float wet = 0.0f;
        if(!KICK_BYPASS_WET)
        {
            float wet_send = kick_source;
            wet = macro_character_processor.ProcessWet(wet_send);
            wet = wet_bitcrusher.Process(wet,(fx_internal_routes&4)?bitcrush_target:0.f);
            wet = character_highpass.Process(wet);
        }

        float signal =
            dry +
            wet;

        if(!KICK_BYPASS_POST)
        {
            /*
             * MACRO 2 — whole-waveform reverse of the complete kick. External
             * Digitakt audio is deliberately outside this buffer.
             */
            signal =
                macro_whole_kick_reverse.Process(
                    signal
                );
        }


        /* ====================================================
           HARD TWO-BUS OUTPUT SPLIT
           ====================================================

           AUDIO OUT 1 = KICK ONLY
           AUDIO OUT 2 = DIGITAKT / EXTERNAL ONLY

           There is NO shared compressor, limiter, looper, chopper,
           HPF/LPF or final mix bus between these two outputs.
         */


        /* ----------------------------------------------------
           KICK-ONLY OUTPUT BUS
           ---------------------------------------------------- */

        float kick_output =
            signal;


        /*
         * LINEAR OUTPUT HEADROOM.
         *
         * No nonlinear final limiter here: character/filter combinations
         * should not suddenly enter a different transfer curve at 0.92.
         */
        kick_output *=
            param_line_gain;


        kick_output = final_infrasonic_hpf.Process(kick_output);
        if(KICK_BYPASS_POST)
        {
            kick_output *= KICK_OUTPUT_LINEAR_GAIN * kick_gate;
        }
        else
        {
            /*
             * Repeat and filter slots are locked to the external input.
             */
            kick_output =
                added_performance_fx.ProcessMaster(
                    kick_output
                );


            kick_output *=
                KICK_OUTPUT_LINEAR_GAIN;


            // The gate chops mixer1 before reverb. An enabled tank can ring
            // into the break; with reverb off the break remains silent.
            kick_output *= kick_gate;
            /* Reverb follows the chopped generated-kick bus. */
            kick_output =
                kick_reverb.Process(
                    kick_output,
                    (fx_internal_routes&2)?param_reverb_amount:0.f
                );
        }


        /*
         * LAST-RESORT NON-FINITE GUARD.
         *
         * A NaN or an infinity does not fade: it is stored by the next
         * filter it reaches and every later sample multiplies against it,
         * so the voice stays silent until the board is power-cycled. That
         * presents as the engine dying rather than glitching, which is the
         * worst possible failure on stage.
         *
         * The stages above are bounded, so reaching this should be
         * impossible. If it ever does, mute this sample and reset the
         * state that can hold one, turning a dead engine into a blip.
         */
        if(!(kick_output == kick_output) ||
           fabsf(kick_output) > 1000.0f)
        {
            kick_output = 0.0f;

            audio_panic_pending = true;
        }


        kick_output = kick_output_bridge.Process(kick_output);



        if(KICK_DAC_KEEPALIVE)
            kick_output += KICK_DAC_KEEPALIVE_OFFSET;


        /* ----------------------------------------------------
           DIGITAKT / EXTERNAL-ONLY OUTPUT BUS
           ----------------------------------------------------

           External audio NEVER enters:
               kick synthesis / kick distortion
               kick character bus / reverse / looper
               kick HF management

           It has its OWN independent external processing state:
               PUMP
               dotted external delay
               STUTTER / CHOP
               DJ HPF
               DJ LPF

           The two buses meet only at mixer2, before the shared glue/output.
         */

        // Input 1 is the external audio return; input 2 remains quarantined
        // because its jack may float and reintroduce the supply hum.
        float external_output = external_input_raw;

#if defined(__arm__)
        if(KICK_USB_DIAGNOSTICS)
        {
            for(int c = 0; c < 2; ++c)
            {
                float x = in[c][i];
                diag_accum.sum[c] += x;
                diag_accum.sum_sq[c] += double(x) * x;
                if(fabsf(x) > diag_accum.peak[c]) diag_accum.peak[c] = fabsf(x);
            }
        }
#endif
        // Grounding is handled at the hardware. Always pass legitimate quiet
        // input and tails; the former automatic noise gate was not a user FX.
        if(!std::isfinite(external_output))external_output=0.f;

        // Hand the already processed kick bus to the external FX lane when
        // enabled. Undo its branch trim before the normal external return
        // trim below, so the source level remains the kick bus level.
        const float external_trim =
            EXTERNAL_RETURN_GAIN * EXTERNAL_OUTPUT_LINEAR_GAIN;
        const float processed_kick_send =
            external_trim > 0.000001f ? kick_output / external_trim : 0.0f;
        external_output +=
            (processed_kick_send - external_output) * external_kick_mode_mix;


        external_output =
            added_performance_fx.ProcessExternal(
                external_output
            );


        external_output *=
            EXTERNAL_RETURN_GAIN *
            EXTERNAL_OUTPUT_LINEAR_GAIN;


        /*
         * Pure DAC safety. Normal external level should stay below this.
         */
        external_output =
            ClampAdded(
                external_output,
                -0.995f,
                 0.995f
            );


        // Mixer2: generated kick FX plus external-only performance FX.
        // Both DAC channels carry the same mono mix.
        pump_internal_mix+=(((fx_internal_routes&1)?1.f:0.f)-pump_internal_mix)*.0006942034f;
        kick_output*=1.f+(added_performance_fx.pump.gain-1.f)*pump_internal_mix;
        external_output=external_pitch_fx.Process(external_output,external_pitch_ratio);
        external_output=external_reverb.Process(external_output,(fx_internal_routes&16)?0.f:param_reverb_amount);
        external_output=external_bitcrusher.Process(external_output,bitcrush_target);
        external_output=external_erosion_fx.Process(external_output,erosion_amount,erosion_frequency);
        external_output=held_fx_engine.Process(external_output,&kick_output);
        // In EXT KICK the processed kick now lives in the external FX lane;
        // fade the original kick bus out to prevent doubling it at the mix.
        kick_output *= 1.0f - external_kick_mode_mix;
        float mix=erosion_fx.Process(kick_output,(fx_internal_routes&8)?erosion_amount:0.f,erosion_frequency)
                 +external_output;
        float mixed_output = mix_glue.Process(mix * MIX_OUTPUT_TRIM) * OUTPUT_MAKEUP_GAIN;
        mixed_output = final_ultrasonic_lowpass_b.Process(
            final_ultrasonic_lowpass_a.Process(mixed_output));
        mixed_output = OutputCeiling(mixed_output);
        out[KICK_OUTPUT_CHANNEL][i] = mixed_output;
        out[EXTERNAL_OUTPUT_CHANNEL][i] = mixed_output;
#if defined(__arm__)
        if(KICK_USB_DIAGNOSTICS)
        {
            if(fabsf(mixed_output) > diag_accum.out_peak)
                diag_accum.out_peak = fabsf(mixed_output);
        }
#endif
    }
#if defined(__arm__)
    uint32_t elapsed=DWT->CYCCNT-cycle_start;
    if(elapsed>audio_max_cycles) audio_max_cycles=elapsed;
    if(elapsed>uint32_t(SystemCoreClock / 48000u * size)) ++audio_overruns;
    // Main-loop MIDI parsing needs CPU between audio callbacks. Shed the held
    // effect after repeated near-deadline blocks, without waiting for a MIDI
    // release that a saturated CPU may never get time to parse.
    static unsigned held_overload_blocks=0;
    uint32_t budget=uint32_t(SystemCoreClock / 48000u * size);
    if(held_fx_engine.active && elapsed>budget*9u/10u){
        if(++held_overload_blocks>=3){held_fx_engine.Suspend();held_overload_blocks=0;}
    }else if(held_overload_blocks)--held_overload_blocks;
    if(KICK_USB_DIAGNOSTICS)
    {
        if(elapsed > diag_accum.max_cycles) diag_accum.max_cycles = elapsed;
        diag_accum.samples += size;
        if(diag_accum.samples >= 48000u && !diag_snapshot_ready)
        {
            diag_snapshot = diag_accum;
            diag_accum = DiagStats{};
            diag_snapshot_ready = true;
        }
    }
#endif

}


/* ============================================================
   MAIN
   ============================================================ */

/*
 * Every piece of DSP state that can hold a value across samples.
 *
 * Used both at startup and by the non-finite recovery, so the recovery can
 * never miss a stage the way a hand-picked list does: a NaN parked in one
 * untouched filter keeps poisoning the output and the engine stays dead
 * until the board is power-cycled.
 */
static void ResetAudioDspState()
{
    ResetEuroOutputs();
    external_input_gate.Reset();
    ext_stutter.Reset(ext_stutter_ring);
    ext_input_highpass.Reset(SAMPLE_RATE, extin::HPF_HZ); ext_in_hpf_on = false;
    ext_in_route = 0; ext_bypass_mix = 0.0f; ext_was_bypassed = false;
    ext_sidechain.Reset();
    ext_sidechain_key = 0.0f;
    kick_voice.Reset();
    kick_overlay_voice.Reset();kick_overlay_previous.Reset();
    kick_overlay_handoff_age=kick_overlay_attack_age=RAW_909_RETRIGGER_SAMPLES;
    kick_overlay_hpf_x1=kick_overlay_hpf_y1=0.f;
    kick_overlay_mode=0;kick_overlay_note=33;kick_overlay_decay=64;
    kick_overlay_shape=64;kick_overlay_sweep=64;
    kick_performance_hpf.Reset();
    kick_overlay_mackie.Reset();
    kick_overlay_mackie_flush_samples=0;
    kick_temp_mute_target=false;
    kick_temp_level_target=false;kick_dub_echo_target=false;kick_temp_level_gain=1.f;
    kick_voice_previous.Reset();
    kick_voice_handoff_age = RAW_909_RETRIGGER_SAMPLES;
    mix_glue.Reset();
    wet_bitcrusher.Reset();
    external_bitcrusher.Reset();
    erosion_fx.Reset();
    external_erosion_fx.Reset();

    character_highpass.Reset(true);
    clean_lowpass.Reset(false);
    clean_bass_shelf.Reset();
    clean_alignment.Reset();

    final_infrasonic_hpf.Reset();
    final_infrasonic_hpf.SetHighpass(
        FINAL_INFRASONIC_HPF_HZ,
        FINAL_INFRASONIC_HPF_Q
    );
    final_ultrasonic_lowpass_a.Reset();
    final_ultrasonic_lowpass_a.SetLowpass(18000.0f, .70710678f);
    final_ultrasonic_lowpass_b.Reset();
    final_ultrasonic_lowpass_b.SetLowpass(18000.0f, .70710678f);

    kick_output_bridge.Reset();

    added_performance_fx.Reset();

    macro_bpf_return_bank.Reset();
    clean_alignment.Reset();
    rat_oversampling.Reset();
    macro_character_processor.Reset();
    kick_bus_compressor.Reset();
    output_clip.Reset();
    kick_reverb.Reset();
    external_reverb.Reset(true);
    external_pitch_fx.Reset();
    held_fx_control.Handle(heldfx::SELECT,0,System::GetNow());
    held_fx_control.Handle(heldfx::LAYERS,0,System::GetNow());
    held_fx_engine.Reset();
    external_pitch_ratio=1.f;
    macro_whole_kick_reverse.Reset();
}


int main(void)
{
    /* --------------------------------------------------------
       DAISY
       -------------------------------------------------------- */

    hw.Configure();

    // 400 MHz, or the Seed's 480 MHz mode with -DKICK_480MHZ=true (see
    // KICK_480MHZ for why not). 480 MHz gives a fifth more time for every
    // audio block: at 400 MHz the first block of a kick with a distortion
    // model on runs past its slot (about 110 %, from the 480 MHz bench
    // figures). Only the CPU and bus clocks differ; audio, SDRAM and QSPI run
    // from their own PLLs, and every budget here is worked out from
    // SystemCoreClock.
    hw.Init(KICK_480MHZ);
#if defined(__arm__)
    // The stutter's ring runs through all three parts of the second RAM
    // bank. libDaisy turns their clocks on only in a build it is not built
    // as (DATA_IN_D2_SRAM), and uses just the first part itself.
    __HAL_RCC_D2SRAM1_CLK_ENABLE();
    __HAL_RCC_D2SRAM2_CLK_ENABLE();
    __HAL_RCC_D2SRAM3_CLK_ENABLE();
#endif
    InitEuroOutputs();


    /*
     * Per-block CPU bursts repeat at 48 kHz / block size and couple into the
     * analogue output as supply ripple. A hardware recording showed the
     * whine at exactly 6000 Hz (+25 dB above the noise floor) with 8-sample
     * blocks, and users heard it at 3 kHz with 16. Two-sample blocks move
     * the ripple to 24 kHz: above hearing and the codec's passband.
     */
    hw.SetAudioBlockSize(AUDIO_BLOCK_SIZE);
#if defined(__arm__)
    // Avoid data-dependent slow paths as IIR tails enter denormal range.
    __set_FPSCR(__get_FPSCR() | (1u << 24));
    FPU->FPDSCR |= (1u << 24);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif


    /* --------------------------------------------------------
       MIDI
       -------------------------------------------------------- */

    InitMidiUart();


    /* --------------------------------------------------------
       DSP INITIAL STATE
       -------------------------------------------------------- */

    kick_frequency = 52.0f;





    ResetAudioDspState();


    /*
     * HARD KNOWN STARTUP STATE.
     *
     * No effect is enabled simply because a stale controller/menu state
     * exists. Pump also starts with amount zero and toggle OFF.
     */
    macro_fx_value_stutter = 0.0f;
    macro_fx_value_looper = 0.0f;
    macro_fx_value_delay = 0.0f;
    bitcrush_target = 0.f;
    erosion_amount = 0.f;

    stutter_quantized_command = QUANT_FX_NONE;
    external_stutter_quantized_command = QUANT_FX_NONE;
    looper_quantized_command = QUANT_FX_NONE;
    macro_fx_value_hpf = 0.0f;
    macro_fx_value_lpf = 0.0f;



    macro_fx_value_pump = 0.0f;

    PERF_STUTTER_ENABLED = false;
    PERF_QUANT_LOOPER_ENABLED = false;
    PERF_CLOCKED_DELAY_ENABLED = false;
    PERF_DJ_HPF_ENABLED = false;
    PERF_PUMP_ENABLED = false;

    macro_pump_enabled = false;

    macro_mackie_amount = 0.0f;
    macro_tube_amount = 0.0f;
    macro_rat_amount = 0.0f;
    macro_character_wet = 0.0f;

    character_switch_target_model = macro_character_model;

    character_switch_pending = false;

    character_button_down = false;

    macro_fx_button_down = false;
    macro_fx_long_press_fired = false;

    emergency_b1_down = false;
    emergency_b3_down = false;
    emergency_combo_timing = false;
    emergency_combo_start_time = 0;


    /* --------------------------------------------------------
       AUDIO
       -------------------------------------------------------- */

#if defined(__arm__)
#if KICK_CPU_PROFILE
    hw.usb_handle.Init(UsbHandle::FS_INTERNAL);
    hw.usb_handle.SetReceiveCallback(BenchUsbReceive, UsbHandle::FS_INTERNAL);
#endif
    if(KICK_USB_DIAGNOSTICS)
        hw.usb_handle.Init(UsbHandle::FS_INTERNAL); // plays without USB too
#endif
    hw.StartAudio(
        AudioCallback
    );


    /* --------------------------------------------------------
       MAIN LOOP
       -------------------------------------------------------- */

    while(1)
    {
        /*
         * ====================================================
         * MIDI FIRST
         * ====================================================
         */
        ServiceMidi();
#if KICK_CPU_PROFILE && defined(__arm__)
        if(prof_snapshot_ready)
        {
            // Formatted by hand and sent straight to the CDC port: the
            // logger's printf does not fit in flash next to the USB stack.
            static ProfStats p;
            static char text[1024];
            p = prof_snapshot;
            prof_snapshot_ready = false;
            char* w = text;
            auto str = [&w](const char* t){ while(*t) *w++ = *t++; };
            auto num = [&w](uint32_t v){ char d[10]; int n = 0;
                do { d[n++] = char('0' + v % 10u); v /= 10u; } while(v);
                while(n) *w++ = d[--n]; };
            str("cpu t="); num(System::GetNow() / 1000u);
            str(" clk="); num(SystemCoreClock / 1000000u);
            str("MHz budget="); num(SystemCoreClock / 48000u);
            str(" overruns="); num(audio_overruns);
            str(" sheds="); num(character_sheds);
            // 24000 blocks should take 1000 ms and no wait should pass 1000/1000.
            { static uint32_t last_ms = 0; const uint32_t now_ms = System::GetNow();
              str(" ms="); num(now_ms - last_ms); last_ms = now_ms; }
            str(" wait_max="); num(uint32_t(uint64_t(prof_gap_max_seen) * 1000u / (SystemCoreClock / 48000u * 2u)));
            str("/1000 late_blocks="); num(prof_gap_late_seen);
            str(" finish_max="); num(uint32_t(uint64_t(prof_finish_max_seen) * 1000u / (SystemCoreClock / 48000u * 2u)));
            str("/1000 finish_over="); num(prof_finish_over_seen);
            str(" extin="); str(ext_sidechain.on ? "on" : "off");
            str(" gate="); str(external_input_gate.open ? "open" : "shut");
            str(" state="); num(bench_midi_seen ? 99u : uint32_t(bench_state));
            str(" mackie="); num(uint32_t(macro_mackie_amount * 127.f));
            str(" tube="); num(uint32_t(macro_tube_amount * 127.f));
            str(" rat="); num(uint32_t(macro_rat_amount * 127.f));
            str("\r\n");
            static const char* const names[PROF_SECTIONS] =
                {" pre=", " voice=", " bpf=", " char=", " fx=", " comp=", " limit="};
            for(int k = 0; k < 2; ++k)
            {
                const ProfBucket& b = p.bucket[k];
                if(!b.blocks) continue;
                const uint32_t n = b.blocks * uint32_t(AUDIO_BLOCK_SIZE);
                str(k ? "cpu shed" : "cpu on  ");
                str(" blocks="); num(b.blocks);
                str(" avg="); num(uint32_t(b.total / n));
                str(" max="); num(b.max_block / uint32_t(AUDIO_BLOCK_SIZE));
                for(int c = 0; c < PROF_SECTIONS; ++c){ str(names[c]); num(uint32_t(b.sum[c] / n)); }
                str("\r\n");
            }
            {
                // millionths of full scale; hf in thousandths
                const BenchAudio b = bench_snapshot;
                auto rms = [](double sq){ return uint32_t(sqrt(sq / 48000.0) * 1e6); };
                auto ratio = [](double a, double b){ return b > 0.0 ? uint32_t(sqrt(a / b) * 1000.0) : 0u; };
                str("aud in_rms="); num(rms(b.in_sq));
                str(" in_pk="); num(uint32_t(b.in_peak * 1e6f));
                str(" in_hf="); num(ratio(b.in_diff_sq, b.in_sq));
                str(" in_nyq="); num(uint32_t(fabs(b.in_nyq) / 48000.0 * 1e6));
                str(" out_rms="); num(rms(b.out_sq));
                str(" out_hf="); num(ratio(b.out_diff_sq, b.out_sq));
                str(" res_rms="); num(rms(b.res_sq));
                str(" in2_rms="); num(rms(b.loop_sq));
                str("\r\nworst=");
                for(int k = 0; k <= PROF_SECTIONS; ++k){ num(bench_worst_seen[k]); str(k < PROF_SECTIONS ? "," : ""); }
                str("\r\ndma tx_taken=");
                for(int k = 0; k < 5; ++k){ num(bench_tx_taken_seen[k]); str(k < 4 ? "," : "\r\n"); }
            }
            hw.usb_handle.TransmitInternal(reinterpret_cast<uint8_t*>(text), size_t(w - text));
        }
        if(bench_dfu_request)
        {
            hw.StopAudio();
            System::Delay(20);
            System::ResetToBootloader();
        }
        if(bench_cap_request)
        {
            bench_cap_request = false;
            if(bench_midi_seen)
            {
                bench_live_n = 0;
                const uint32_t waited = System::GetNow();
                while(bench_live_n < BENCH_LIVE_N && System::GetNow() - waited < 4000u) ServiceMidi();
            }
            auto send = [](const uint8_t* data, size_t size)
            {
                while(size)
                {
                    const size_t part = size > 1024u ? 1024u : size;
                    const uint32_t started = System::GetNow();
                    while(hw.usb_handle.TransmitInternal(const_cast<uint8_t*>(data), part) != UsbHandle::Result::OK
                          && System::GetNow() - started < 500u) {}
                    data += part; size -= part;
                }
            };
            static char head[40];
            char* h = head;
            auto put = [&h](const char* t){ while(*t) *h++ = *t++; };
            auto dec = [&h](uint32_t v){ char d[10]; int n = 0;
                do { d[n++] = char('0' + v % 10u); v /= 10u; } while(v);
                while(n) *h++ = d[--n]; };
            put("\r\nCAPBEGIN "); dec(sizeof(bench_cap)); put(" "); dec(bench_cap_done); put("\r\n");
            send(reinterpret_cast<const uint8_t*>(head), size_t(h - head));
            send(reinterpret_cast<const uint8_t*>(bench_cap), sizeof(bench_cap));
            send(bench_cc, sizeof(bench_cc));
            send(reinterpret_cast<const uint8_t*>("CAPEND\r\n"), 8);
        }
        // No sequencer: 8 s each of off, Mackie 1, off, Tube 1, off, RAT 1,
        // off, Mackie 127, round and round.
        if(!bench_midi_seen)
        {
            static uint32_t bench_next_ms = 4000u;
            static bool bench_cap_armed = true;
            const uint32_t bench_now = System::GetNow();
            // 5 s into a state, once per state
            if(!bench_cap_armed && bench_state < 8u && int32_t(bench_now - (bench_next_ms - 3000u)) >= 0
               && !(bench_cap_done & (1u << bench_state)) && bench_cap_n >= BENCH_CAP_N)
            {
                bench_cap_armed = true;
                bench_cap_state = bench_state;
                bench_cap_n = 0;
            }
            if(int32_t(bench_now - bench_next_ms) >= 0)
            {
                bench_next_ms = bench_now + 8000u;
                bench_state = uint8_t((bench_state + 1u) & 7u);
                bench_cap_armed = false;
                auto cc = [](uint8_t k, uint8_t v){ ProcessMidiByte(uint8_t(0xb0 | MIDI_CHANNEL_KICK));
                                                   ProcessMidiByte(k); ProcessMidiByte(v); };
                cc(CC_MACKIE_AMOUNT, 0); cc(CC_TUBE_AMOUNT, 0); cc(CC_RAT_AMOUNT, 0);
                if(bench_state == 1){ cc(CC_CHARACTER_MODEL, 0); cc(CC_MACKIE_AMOUNT, 1); }
                if(bench_state == 3){ cc(CC_CHARACTER_MODEL, 127); cc(CC_TUBE_AMOUNT, 1); }
                if(bench_state == 5){ cc(CC_CHARACTER_MODEL, 64); cc(CC_RAT_AMOUNT, 1); }
                if(bench_state == 7){ cc(CC_CHARACTER_MODEL, 0); cc(CC_MACKIE_AMOUNT, 127); }
                // states 4 and 6: the EXT IN compressor on, without and with Mackie 1
                cc(extin::ENABLE, (bench_state == 4 || bench_state == 6) ? 127 : 0);
                if(bench_state == 6){ cc(CC_CHARACTER_MODEL, 0); cc(CC_MACKIE_AMOUNT, 1); }
            }
        }
#endif
#if defined(__arm__)
        if(KICK_USB_DIAGNOSTICS && diag_snapshot_ready)
        {
            DiagStats d = diag_snapshot;
            diag_snapshot_ready = false;
            // Integers only: micro-full-scale for levels, permille for CPU.
            auto micro = [](double v) { return int(v * 1e6); };
            double n = d.samples ? double(d.samples) : 1.0;
            int dc[2], ac[2];
            for(int c = 0; c < 2; ++c)
            {
                double mean = d.sum[c] / n;
                double var = d.sum_sq[c] / n - mean * mean;
                dc[c] = micro(mean);
                ac[c] = micro(var > 0.0 ? sqrt(var) : 0.0);
            }
            // Formatted by hand and sent straight to the CDC port: the
            // logger's printf does not fit in flash next to the USB stack.
            static char text[320];
            char* w = text;
            auto str = [&w](const char* t){ while(*t) *w++ = *t++; };
            auto num = [&w](int v){ if(v < 0){ *w++ = '-'; v = -v; } char dg[12]; int k = 0;
                do { dg[k++] = char('0' + v % 10); v /= 10; } while(v);
                while(k) *w++ = dg[--k]; };
            uint32_t budget = SystemCoreClock / 48000u * AUDIO_BLOCK_SIZE;
            str("diag t="); num(int(System::GetNow() / 1000u));
            str(" | in1 rms="); num(ac[0]); str(" pk="); num(micro(d.peak[0])); str(" dc="); num(dc[0]);
            str(" | in2 rms="); num(ac[1]); str(" pk="); num(micro(d.peak[1])); str(" dc="); num(dc[1]);
            str(" | gate "); str(external_input_gate.open ? "OPEN" : "shut");
            str(" level="); num(micro(external_input_gate.level));
            str(" | out_pk="); num(micro(d.out_peak));
            str(" | line="); num(micro(param_line_gain));
            str(" comp="); num(kick_comp_enabled ? int(kick_comp_amount * 127.f) : -1);
            str(" extkick="); num(external_kick_mode_target ? 1 : 0);
            str(" | sidechain "); str(ext_sidechain.on ? "on" : "off");
            str(" level="); num(micro(ext_sidechain.level));
            str(" duck_db="); num(int(ext_sidechain.ReductionDb()));
            str(" | cpu_max="); num(int(d.max_cycles * 1000ull / budget));
            str("/1000 overruns="); num(int(audio_overruns));
            str(" sheds="); num(int(character_sheds));
            str(" uart_err="); num(int(midi_uart_errors));
            str("\r\n");
            hw.usb_handle.TransmitInternal(reinterpret_cast<uint8_t*>(text), size_t(w - text));
        }
#endif


        /*
         * NON-FINITE RECOVERY.
         *
         * The audio thread has muted itself and asked for a rebuild. Doing
         * it here keeps the 43200-sample capture clear out of the audio
         * block. The result is a dropout instead of an engine that stays
         * dead until the board is power-cycled.
         */
        if(audio_panic_pending)
        {
            audio_panic_pending = false;

            hw.StopAudio();
            ResetAudioDspState();
            hw.StartAudio(AudioCallback);
        }


        /*
         * HARD EMERGENCY CHORD:
         *
         * B1 + B3 continuously held for >1 second -> STM32 reboot.
         *
         * This is serviced before B1's normal long-hold action.
         */
        ServiceEmergencyReboot();


        /*
         * K1 >500 ms hold is serviced independently of further MIDI
         * traffic so it fires while the button is still held.
         *
         * This normal action is suppressed while physical B3 is held.
         */
        ServiceMacroFxButtonHold();


    }
}

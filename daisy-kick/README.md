# Daisy kick firmware

Daisy Seed kick/audio firmware, originally imported from `DaisyExamples/files (1)/midi_oled_monitor.cpp`. This is separate firmware from the Teensy controller in the parent project's `src/` directory. Build it with Make, not PlatformIO.

See [Eurorack trigger/clock wiring](EURORACK_OUTPUTS.md) for D12 kick triggers
and D3 MIDI clock outputs (3.3 V logic).

## Held industrial performance FX

Step 1 suppresses new generated hits while held, step 2 holds a random
140–800 Hz kick HPF, step 3 raises kick pitch by one semitone, step 4 holds
40 ms decay for new hits. Step 11 ramps the kick down over about two seconds to
a quiet held level, then restores it over about half a second. Step 12 shortens
new kick decays and enables the clocked, high-passed dub echo/reverb; release
stops its send immediately and lets repeats fade over three sixteenth-note
steps. Step 13 starts with a sharp 12 ms static crackle, then 500 ms of silence,
followed by a distorted 50 Hz ground-loop scream for four seconds on its own.
Kicks then return at 150 ms decay and ramp from silence to full level over four
seconds; each kick ducks the scream.
On release the scream fades over 800 ms, starting at the next kick boundary.
These controls work from every selected sequencer channel, row and page, and
always target the Kick Seed. Step 12's send release
is immediate; Step 13 transitions take effect on MIDI-15 kick boundaries. They
do not stop MIDI trigger or clock
outputs. Step 5 is a beat repeat on the audio input: while held, the last
quarter note heard from the input goes round (`effects/ExtStutter.h`; it
replaces METAL). The other step keys keep their held industrial FX when KICK is
selected. Existing kick tails ring through step 1; changing DECAY affects the
next hit without shortening the current one. The HPF sits on the kick bus, so
live external passthrough remains clear. MIDI CC60 controls temporary hit
suppression, CC66 step 11's level ramp, CC62 the kick HPF, CC63 temporary decay,
CC65 step 12's dub echo, and CC70 step 13's ground machine. See
[controls, MIDI and limits](../docs/HELD_FX.md).
This addition is built/tested for both boards, not uploaded.

## Dedicated FX menu

With KICK selected, MENU3 replaces Euclid with six FX slots: DELAY/LOOP/STUT/PITCH,
HPF/LPF, PUMP, REVERB, BITCRUSH and EROSION. The first two cycle EXT-only
choices; the other four toggle EXT / EXT+INT, with INT-only also available
for REVERB. Hold one second for a bar-end
zero. Function + EROSION sets its centre frequency, shown on OLED2.
See [controls, routing and CC protocol](../docs/KICK_MENU2.md).

The previous INT-only-reverb revision was uploaded to both boards. The latest
changes preserve effects while cycling and add EXT-only PITCH (±12 semitones,
CC93, centre/hold reset = 64). Both new firmware images are built for manual
upload; this latest revision has not been uploaded. See [validation and screen previews](analysis/fx_menu/README.md).

## Kick signal path

**Current raw-character phase:** a committed CC110–115 next-hit packet feeds
one Seed-owned oscillator; fixed MIDI note 60 is only the trigger edge. The
Seed snapshots pitch, decay, shape, sweep and tail tune together before audio
generation. SHAPE is a pitch-depth macro (zero to +48 semitones;
finer near the bass end, with the 909 reference at centre). It also adds a
zero-mean, phase-locked second/third-harmonic hammer from 20–100 ms, leaving
the clean sub and later tail level unchanged. SWEEP is 4–120 ms
(58 ms at centre), with finer travel around the useful 50–65 ms region.
The body stays at full level through the 100 ms punch. DECAY controls the
amplitude fall after that; CC126 is a tempo-relative 16-beat decay and CC127
holds indefinitely. Lowering DECAY releases smoothly from the current envelope.
TUNE/velocity
sets a deterministic ±12-semitone tail movement; TMOD sets its reset-per-hit
triangle rate. HARM (CC64, sine -> saw -> square) is no longer on the
sequencer, so the oscillator is always the sine; the Seed still accepts CC64.
Its Menu 1 knob 2 is now BPF MIX (CC75), the level of the resonant return
bank after the distortion (see docs/KICK_MENU2.md).
On retrigger, the old tail fades over 2 ms before the new transient rises.

The two audio inputs are summed to mono at unity, ahead of the input gate:
a source on either socket is heard, and one on input 1 alone is at the level
it always was. The gate (below) keeps an unplugged socket's pickup out.
Function + Menu 2 on KICK maps one
control to each knob: tail-gate start (40–100 ms), Acid
clock division, tanh compressor amount (K3 press toggles its clean
level-matched bypass), kick gain (−15 to +21 dB), cutoff fade (K5 press
enables 2–60 ms; off restores the existing 3 ms edge), and internal reverb.

The three editable centres (85 Hz–3.2 kHz) tune up to three resonant
band-passes after the character stage (the BPF bank, below). K4 edits the
current centre and its button cycles 0–3 active sections. Both displays show
all three centre frequencies, active or stored. The Mackie path restores the
older body/presence shaping and dual-stage overload, with each nonlinear stage
oversampled and the 48-sample wet latency matched by the clean path. The
Mackie, Tube and RAT are wired the same way (the Tube's return used to have
the kick's fundamental notched out, which left it 3.5 dB short of the other
two in the low end at full amount; it no longer has): the model takes the whole
kick and returns it full band at half level, and the clean kick is layered
in beside it at half level for the sub and the strike, with no filter on
either layer. The model's amount fades from the clean kick alone to this
layered kick. After that stage sits the BPF: a resonant bank (three
band-passes on the BPF centres, soft-clipped, level on CC75) that filters
what the distortion produced and adds it on top, as the firmware of
12 September did. It is the whole BPF: nothing sits in front of the
distortion, and at BPF MIX 0 the layers change nothing. The tail gate starts at the adjustable back-menu time, cuts to zero
over 3 ms, holds for the selected gap, then reopens over 3 ms. The output pump
ducks for about 90 ms (80 ms hold and an 8 ms return) so bass returns directly
behind the punch. The Kick Back Menu 2 Reverb knob click selects the 0–20 ms
kick advance; turning edits advance, clicking again returns to Reverb. Reverb
follows the tail gate and can ring through. Reverse switches at a MIDI
kick edge, and held sequencer pads 1/9 restore random BPF and the clocked
eighth-note kick loop. There is no standalone HPF/LPF or separate sub
oscillator in this phase.
The maximum tested internal output peak was 0.907 full scale; the model stays
below clipping across the tested sweep and BPF-centre grid. See
[the 909 and hardcore reference comparison](analysis/raw_909/README.md).

Matched before/after renders, waveform, 1 ms envelope and punch-region spectra
are in [`analysis/task2/`](analysis/task2/). The spectra measure rendered kick
content, not a calibrated circuit frequency response.

The following notes describe earlier multi-lane revisions and are retained
as history; they do not describe the current raw-character callback.

One oscillator produces the swept body and resets deterministically on
Note-On. HARM adds phase-derived harmonics. SUB boosts the original clean
body with a 120 Hz low shelf, up to +15 dB in the lows, rather than generating
an octave below it. PUNCH controls the entire boosted clean lane.

```text
body + attack -> fixed LPF -> SUB bass shelf -> PUNCH --┐
body + attack -> mid EQ / Mackie cascade (or Tube) -> BITCRUSH -> HPF -> DIST -- mixer1
mixer1 -> LINE -> tail gate -> routed reverb / pump / erosion -- mixer2
external input -> pump / delay / stut / loop / HPF / LPF
               -> reverb / bitcrush / erosion ------------------┘
mixer2 -> fixed trim -> gentle glue -> safety ceiling -> both mono outputs
```

The fixed clean LPF and dirty HPF are matched 240 Hz fourth-order
Linkwitz-Riley filters. The older BPF implementation used 0..3 serial mid
boosts, 85..3200 Hz, two-octave width and 0..15 dB boost. Mackie interleaved
these with one to three nonlinear preamp stages, all at 4x sample rate.
97-tap interpolation/decimation filters suppress unwanted aliasing; the
clean return is delayed by the same 48 samples (1 ms). SUB never feeds
EQ/distortion, and PUNCH does not alter the distortion drive. These are
musical models, not calibrated circuit emulations.

SHAPE=0 disables the kick sweep and attack harmonics but preserves oscillator
phase across notes; sequencer note-off gates the bass. DECAY controls the body
fall, with its top setting holding sustain while the MIDI gate is on and a
smooth release after note-off. It no longer forces infinite sustain by itself.
SHAPE adds pitch depth (0..48 semitones) and attack character. Menu 1 K3
SWEEP / CC78 sets duration directly: 4..240 ms, independent of SHAPE and
DECAY. DECAY sets amplitude fall only, following a fixed two-base-note-cycle
hold. A long laser with minimum DECAY can intentionally end before settling.

Menu 1 K6 TUNE/velocity sets signed tail pitch, -12..+12 semitones with fine
resolution near neutral 64. CC77 preserves value zero without sending a
MIDI note-off. K5 TMOD / CC79 selects rate: 0 is static; 1..127 rises
smoothly from .02 to 16 Hz and resets each hit. TUNE=64 means zero modulation
depth at every rate. At SHAPE zero this modulation and the sweep are disabled.

BITCRUSH / CC37 is FX knob 5. It processes external input and optionally the
kick dirty return, leaving boosted clean bass intact. The macro
blends 0..100% crushed audio while reducing depth from 16 to 1 bit, with
50 ms control smoothing and interpolation between adjacent integer depths.
The final dirty HPF follows quantization. Quantization deliberately adds
rough edges; the smoothing prevents abrupt parameter-switching steps.

The output AHD envelope now follows the kick through its effects, including
the clean SUB lane. CC42 concentrates most of its range across 90–400 ms,
with sweep-length and whole-note endpoints. Attack is 5 ms and release is
20 ms before internal reverb/delay; retriggers continue smoothly from the
current envelope level, with the original 5 ms voice handoff. CC43
toggles a separate fixed 32 ms tail
gap, beginning at the selected gate-start time. Reverb is also cut by the
output envelope while it is closed.
REVERB now retains its tank across hits, ducks from the dry kick level, and
introduces damped eighth-note repeats above 65%. Amount changes are smoothed;
tempo changes crossfade fixed delay taps. See the auditions below.

Mixer2 sums the processed external input and kick. Both outputs carry that
mono mix. The external HPF affects only its input branch. Shared glue is a
1.25:1 compressor above -12 dBFS with 30 ms detector attack, 150 ms release,
no makeup gain and at most 2 dB reduction. It does not reset on kicks. LINE
trims only the kick (0..1); fixed kick trim is .06, external trim .62/2, and
final mix trim .8, followed by a fixed 2x (+6 dB) output makeup after the glue.
The external input is gated on a 10 ms average level (opens at -36 dBFS,
closes below -46 dBFS after 250 ms), so an unplugged input adds exact
silence instead of board noise. Audio blocks are 2 samples: a hardware
recording showed the idle whine at exactly 48 kHz / block size (6 kHz with
8-sample blocks, 3 kHz with 16), i.e. per-block CPU bursts rippling the
supply. At 2 samples it sits at 24 kHz, above hearing.

See [KICK_MENU2.md](../docs/KICK_MENU2.md), the current
[analysis and auditions](analysis/reverb/README.md), and
[host harness](host/README.md). Earlier `analysis/coherent/` is historical.

## EXT IN: the audio input, ducked by the kick

The pathway can be parked: `make OPT="-O2 -DKICK_AUDIO_IN=0"` builds a
firmware that does not read the inputs at all and plays the kick alone (the
EXT IN CCs are then accepted and do nothing, and EXT KICK is ignored).

The audio input goes through a sidechain compressor whose detector hears only
the kick. Each kick turns the input down and it comes back afterwards; the
kick itself is never processed by it. It is the last stage of the chain: the
kick is finished first (its FX, bus compressor and KICK GAIN), then the
compressor mixes the input in, and nothing follows it:

```
inputs 1 + 2 -> 90 Hz high-pass (K5 press) -> stutter (pad 5) -> gate -> clocked PUMP -> sidechain compressor --+
                                                                                         ^ key, SC HPF          |
kick -> FX -> bus compressor -> trim -> KICK GAIN ---------------------------------------------------------------+-> outputs
```

There is no output limiter (it turned the whole mix, input included, down
whenever the mix passed -1 dBFS, and was removed). Past full scale the output
clips flat, which sounds harsh. The kick oscillator enters the chain 6 dB
down (`KICK_OSCILLATOR_LEVEL` 0.5, to give the distortions more room), so the
default kick peaks at -9 dBFS at KICK GAIN 0 dB and clips from about +9 dB of
KICK GAIN. A distortion at full amount lifts the sub by up to 4.7 dB over the
clean kick, because the saturators keep their level while the clean kick is
6 dB quieter.

The BPF frequency knob is a 7-bit CC: 128 positions half a semitone apart.
While the knob moves, the band's centre glides over about 40 ms so the steps
run together (at the former 5 ms a sweep was audibly stepped, 39 dB below the
bank's own sound; now 54 dB). A held BPF pad and the BPF LFO still move the
centre in 5 ms.

The bank tunes at most one band per block, the three in turn; a settled band
is not tuned, and with BPF MIX at 0 (or no layer on) the bank is not tuned at
all. It first re-tuned every moving band once a millisecond, heard or not,
then every moving band in every block. Extra work makes a block finish later,
and a block that finished after the output converter had started on it was
played with a stale sample (see Output handover): on the bench, turning the
knob was noisy, and the first touch still was after the work had been spread.

The bank's level also moves without a corner in the waveform now: BPF MIX
takes about 10 ms (it took under 1 ms), and the level trim for the number of
layers fades with the layers (it stepped by 1 to 2 dB). Taking BPF MIX to 0,
or pad 13 taking the bank over and giving it back, was a corner at -60 to
-68 dBFS in the middle of a ringing kick and is -73 dBFS or lower.
`test/daisy_kick_low_end/bpf_glide.cpp` checks the glide, the silent bank,
the one band per block and the corners.

KICK GAIN changes the kick only. The input's volume is IN LEVEL.

SEQ-23 sends its controls on the Kick Seed's MIDI channel (`ExtInProtocol.h`):

| CC | Control | Range |
|---|---|---|
| 11 | on / off | 0..63 off, 64..127 on |
| 12 | DEPTH, the kick level above which the input is turned down | 0 dBFS (never) .. -48 dBFS |
| 13 | RATIO | 1.5:1 .. 20:1, 127 = limit (1 dB down per dB of kick) |
| 14 | ATTACK | 0.5 .. 50 ms |
| 15 | RELEASE | 20 ms .. 1 s |
| 16 | IN LEVEL, the input's volume | 0 muted, 100 = 0 dB, 127 = +10.8 dB |
| 17 | SC HPF, the high-pass the detector hears the kick through | 0 AUTO, 1 = 40 Hz .. 127 = 2 kHz |
| 18 | ROUTE, what stands between the inputs and the mix | 0..31 idle, 32..95 in use, 96..127 bypass |
| 19 | HPF, the input's own high-pass: 90 Hz, 48 dB/octave | 0..63 off, 64..127 on |

HPF (K5 press on SEQ-23's EXT IN page) takes the low end off the input before
anything else sees it: 3 dB down at 90 Hz, 48 dB down at 45 Hz, flat from
180 Hz up (an 8th-order Butterworth). It is first in the chain, so pad 5's
stutter, the PUMP, the compressor and the bypass all get the input without
its bass. Off, it is not in the path and none of it runs: the input goes on
sample for sample. Switching fades over 10 ms. It is not the SC HPF, which
is on the kick as the compressor's detector hears it and never on the audio.
`test/ext_in/highpass.cpp` checks all of this in the firmware's callback.

ROUTE:

- **idle** is the power-on state, and what SEQ-23 sets outside EXT IN. The
  input gate is in the path: it keeps the pickup of an unplugged socket out of
  the mix, opens at -36 dBFS (average) and shuts again under -46 dBFS.
- **in use** is what SEQ-23 sets while channel 7 is in EXT IN. There is no
  gate: a source plays at any level. With the gate in the path a quiet source
  was chopped: it shut 250 ms after the level fell under -46 dBFS and opened
  again on the next loud moment, which at the bench sounded like the input
  jumping in level and distorting once the kick was taken away.
- **bypass** (K6 press on SEQ-23's EXT IN page) sends the two inputs to the
  mix as they are, sample for sample (after the 90 Hz high-pass, if that is
  switched on): no gate, no PUMP, no compressor, no IN LEVEL, and the
  compressor is not run at all. It fades in and out over
  5 ms. If something on the input is still wrong in bypass, it is not this
  stage.

The stage does the same amount of work in every audio block. Its gain
computer used to run every 16 samples, compressor on or off: 120 to 180
cycles in one block out of eight, a burst of work 3000 times a second, and
only the bypass stopped it. On this board work in bursts at an audible rate
reaches the analogue output as noise (see the BPF bank above), and at the
bench the input was much cleaner in bypass. It now runs once in every block.
Two smaller once-a-millisecond jobs that ran in every mode (the reverb's
echo-time check and the BPF knob's timer, about 50 cycles together) are
spread the same way. On an emulated Cortex-M7 with no kick playing, the work
per block now varies by about 1 cycle from block to block, on the compressor
path (2725 cycles) and in bypass (2452) alike; it was 46 and 10. Whether the
board is quieter for it has not been heard yet.

Nothing on this path is oversampled or delayed, and nothing is filtered
unless the 90 Hz high-pass is switched on. From input to mix
it is a sum of the two inputs, the gate's gain (idle only), the PUMP's gain,
the compressor's gain, and the addition to the kick. The 4x oversampling is
inside the kick's distortion only, which the input never enters (unless EXT
KICK is on, which sends the input through the kick's chain instead).

At boot the compressor is off and the input passes at unity, bit for bit. On
SEQ-23, channel 7 becomes its page: MENU 4, K1 press takes channel 7 from NONE
to EXT IN (it then sends no MIDI). MENU 1 shows the knobs: K1 DEPTH (press:
on/off), K2 RATIO, K3 ATTACK, K4 RELEASE, K5 IN LEVEL (press: the input's
90 Hz high-pass), K6 SC HPF (fully left: AUTO; press: bypass). Leaving the
mode switches the compressor and the high-pass off, puts the input back at
unity and the route back to idle.

The detector takes the finished kick (after its own bus compressor and KICK
GAIN, so a louder kick ducks more). It is built so that the hit ducks the
input and the bass under it does not:

- **SC HPF.** The detector hears the kick through a 12 dB/octave high-pass. A
  kick's punch is its sweep, well above the note it settles on; the sub is the
  part that would otherwise hold the input down from one hit to the next.
  AUTO, the default, puts the high-pass 3 times above the kick's note (kept
  between 90 and 400 Hz), 19 dB down at the settled fundamental. By hand it
  runs from 40 Hz (the detector hears the whole kick) to 2 kHz (only the
  click). A kick with very little sweep has little above the high-pass: lower
  SC HPF or raise DEPTH for it.
- **Level.** The detector reads the power of the filtered kick over the last
  18 to 27 ms, so the gain does not ripple at the kick's pitch. Power, not
  peak: a distorted tail passes the high-pass as one spike per edge, as tall
  as the hit but with a fraction of its energy. For a kick's first 15 ms the
  largest peak is read as well, so the duck starts with the hit and not 10 ms
  after it.
- **Sustain.** The threshold is never lower than 3 dB above the detector's
  average level of the last half second. Whatever is steady stops counting:
  a kick that never dies away (DECAY at its top, a distortion on) cannot hold
  the input down, and only the hit above it ducks. With a short kick the
  average is far below DEPTH and changes nothing. After a pause the average
  takes a second or two to find a long kick again.

Measured in the firmware's audio callback (`test/ext_in/run.sh`, kicks every
400 ms, KICK GAIN 0 dB):

| Kick | Settings | Deepest | Just before the next kick |
|---|---|---|---|
| default | defaults (-24 dBFS, 4:1, AUTO) | -7.5 dB | -0.8 dB |
| DECAY 127 | defaults | -7.7 dB | -0.8 dB |
| DECAY 127, Mackie 127 | defaults | -8.5 dB | -0.9 dB |
| DECAY 127 | DEPTH 127, limit, AUTO | -12.6 dB | -1.7 dB |
| DECAY 127, Mackie 127 | DEPTH 127, limit, AUTO | -11.3 dB | -1.5 dB |
| DECAY 127, Mackie 127 | DEPTH 127, limit, SC HPF 40 Hz | -1.1 dB | -0.1 dB |

(With the sustain rule taken out, the last three rows hold the input 19 to
40 dB down for the whole bar.) With no kick playing the input is not
compressed at all. The gain computer runs every 16 samples and the gain is
ramped in between. `test/ext_in/run.sh` also checks that the kick is the same
sample for sample whatever arrives at the input. None of this has been heard
on the board yet.

Two things from the bench that this does not change: with the pathway on, the
input sounded gritty on the board as soon as Mackie, Tube or RAT was on, at
any amount, while the same settings rendered on the desktop are clean; the
cause was not found before the pathway was parked. And there is no limiter
after the mix: kick plus input past full scale clips.

The Seed runs at 400 MHz. Its 480 MHz mode (`make OPT="-O2 -DKICK_480MHZ=true"`)
gives a fifth more time per audio block, and was tried for that reason, but on
the board it put a static noise on the output whenever the BPF bank was on;
the 400 MHz build of the same source is clean (bench, 17 Dec 2026). The cost of
400 MHz: with Mackie, Tube or RAT on, the first block of each kick runs past
its slot (about 110 %, worked out from the 480 MHz bench figures).

**Output handover.** The output converter's DMA reads the output buffer on
its own clock, and libDaisy copies a block into the buffer only after the
audio callback returns. A block that is still being computed when the DMA
reaches its half of the buffer is played with a word left over from two
blocks before, 4 samples old. With Mackie, Tube or RAT on, every block is
about half as long again (34 % of its slot against 23 %, at 400 MHz, from the
480 MHz bench figures), so if the DMA starts on a half a quarter of the way
into the slot, one channel's first sample of every block is stale. Half the
samples 4 late is a notch at 6 kHz with images above it: the kick, all bass,
hardly changes, and the audio input goes dull and a little quieter, in every
EXT IN route. That is what was heard on the bench (18 Dec 2026): the input
dulled as soon as a distortion was above 0, and was cleaner in bypass than
through the compressor, which takes slightly longer. Where the DMA starts was
measured once, on the bench build at 480 MHz, at three quarters of the slot;
it follows from the order the audio interface's two halves are started in and
is not fixed by anything. It has not been measured on this build, so the
explanation is the one that fits what was heard, not a measurement.

`output_handover.h` takes the block's length out of it: every block is put in
the buffer at the very start of the next call, before any work, and what
libDaisy copies afterwards is the same block again. One block (2 samples,
42 us) more latency. `test/output_handover/run.sh` runs it against a model of
the DMA: as the firmware was, a block of 34 % of the slot has one stale word in
every block when the DMA starts a quarter in; with the handover none, wherever
the DMA starts and for blocks up to the whole slot. Not yet heard on the board.

**Overload guard.** When blocks keep running past 93 % of their slot the
firmware drops the distortion for 2 s, so the main loop still gets time for
MIDI. The line was 80 %, from when a block had to be done before the converter
started on it; with the handover it has the whole slot.

On 18 Dec 2026 Tube and RAT dropped out with the BPF bank on: on for a moment,
gone, back, while Mackie played. This guard is the only thing on the board
that silences the distortion, and that is its pattern, so it is the likely
cause. It was not measured on the board.

### Fast memory

The firmware's own code, the maths library and the audio interrupt's path
through libDaisy run from the ITCM, and their constant tables are read from
the DTCM: the two RAMs wired straight to the processor core (64 KB and
128 KB, no wait states, no cache). libDaisy's linker script leaves the ITCM
empty; `kick_flash.lds` is that script with two sections added. The code is
still stored in flash. `KickLoadFastMemory()` copies it across at start-up,
before any static constructor, from `.preinit_array`.

Why. The processor reads flash through a 16 KB instruction cache with two
entries per address slot. On an emulated Cortex-M7, one 2-sample block with a
kick playing, a distortion at full and the BPF bank on:

| | Mackie | Tube | RAT |
|---|---|---|---|
| instructions per block, share of the block's time at 400 MHz | 45 % | 47 % | 46 % |
| code touched per block | 11.5 KB | 11.8 KB | 11.6 KB |
| lines that collide in a model of that cache, per block | 76 | 162 | 98 |

By instruction count nothing comes near the guard's old 80 % line, with every
effect on and at any input level, and the three models are within 3 % of each
other. But 12 KB of scattered code does not fit a 16 KB two-way cache without
collisions, a line that collides is read from flash again in every block
(tens of cycles each), and which lines collide depends on where the linker
happened to put things. The collision counts above are for the emulator
build's layout, not the firmware's; they show the size of the effect and
that it can differ between models by a factor of two, not which model loses
on the board. The main loop (OLED, MIDI) evicts more between blocks. An older
bench reading fits: the block a kick starts in ran about 56 % of a slot longer
than an ordinary one at 480 MHz, three times what its extra instructions
account for.

Code in the ITCM does not go through the cache at all. Size: 53 KB of the
64 KB. Checked off the board by booting the real image in an emulator with
only flash loaded (`test/fast_memory/boot_check.py`): it reaches `main()`,
the two RAMs then hold what flash holds byte for byte, and the real audio
callback runs from the ITCM with a kick playing. Not checked: the timing on
the board, which no emulator here models.

To measure the Seed's time on the board, `make OPT="-O2 -DKICK_CPU_PROFILE=1"`
builds a bench firmware that prints, on USB serial once a second, cycle counts
per stage, how many audio blocks started late or finished past their deadline,
and what the audio input and the output carry (level, how much of it changes
from one sample to the next, and the output minus the input it should be). It
leaves the unused SPI and USB host drivers out to fit. (As of 18 Dec 2026 it
no longer fits: with the EXT IN stutter and the handover it is 976 bytes over
the flash. Something has to come out of it before it can be used again.) With no sequencer
attached it steps through the distortion models by itself, 8 s each: off,
Mackie 1, off, Tube 1, off, RAT 1, off, Mackie 127; the first MIDI channel
message stops that. Five seconds into each of those states it keeps half a
second of input 1, input 2 and the output as samples; writing `CAP!` to its
serial port sends them (`CAPBEGIN <bytes> <states>`, the floats as
[state][in1, in2, out][24000], `CAPEND`). Input 2 is kept out of the mix in
this build, so the Seed's own output can be looped back into it and compared
with the samples the firmware sent. States 4 and 6
also turn the EXT IN compressor on. Each second it also prints where the
output converter's DMA stood when a block began and whether it had taken any
of the block before the block was finished. Writing `DFU!` restarts it in the ROM
bootloader.

## MIDI and scheduling reliability

USART3 receives into a 1024-entry interrupt-fed queue with its hardware FIFO
enabled. The linker explicitly routes the USART3 vector to `KickMidiRxIrq`;
no local libDaisy patch is required. Parsing consumes every channel-message
type, even ignored pitch bend/aftertouch/program changes. A receive gap
invalidates partial messages and running status. Pending triggers are consumed
before parsing another hit, preserving ordering during backlogs.

BPF coefficients update only while controls move, at 1 kHz. FIR history uses
mirrored rings to avoid per-tap division. Audio blocks are 2 samples (42 µs).
FPU denormals are flushed to zero; full DSP recovery stops audio before clearing
shared state. Debug symbols `midi_uart_errors`, `midi_rx.overflow`,
`audio_max_cycles`, and `audio_overruns` distinguish reception errors from
missed audio deadlines. Desktop tests cannot establish MCU deadline headroom.

## Build

Requires GNU Make, the ARM embedded GCC toolchain (`arm-none-eabi-g++`), and built libDaisy/DaisySP dependencies. Dependencies and generated binaries are not included in this folder.

The Makefile defaults to `../libDaisy` and `../DaisySP`, relative to this folder. Override these paths to use an existing DaisyExamples checkout:

```sh
make -C daisy-kick \
  LIBDAISY_DIR="/path/to/DaisyExamples/libDaisy" \
  DAISYSP_DIR="/path/to/DaisyExamples/DaisySP"
```

To save those paths on your machine, create `daisy-kick/local.mk` (ignored by
Git):

```make
LIBDAISY_DIR = /path/to/DaisyExamples/libDaisy
DAISYSP_DIR = /path/to/DaisyExamples/DaisySP
```

Then, from the `seq--23` directory, run `make -C daisy-kick`.

The link uses `kick_flash.lds` in this folder, not libDaisy's own script (see
Fast memory above).

## Upload over USB

Connect USB to the Daisy Seed itself. Hold BOOT, press and release RESET, then
release BOOT to enter the STM32 DFU bootloader. Check that `dfu-util -l` lists
the device, then run from `seq--23`:

```sh
make -C daisy-kick program-dfu
```

This builds the current source before uploading. PlatformIO's upload command
in this repository targets the Teensy 4.1 controller, not the Seed.

## Dependency versions

The local dependency revisions when this source was imported were:

- libDaisy: `9498417add4a4c76bc10737d5e9f43750a4da639`
- DaisySP: `a0494a3adb67f549e18dfd71a35fa656f65b38b6`

Initialize dependency submodules and build the libraries before building this application if using a fresh checkout. The outputs are generated under `daisy-kick/build/`, with target name `midi_oled_monitor`.

Consult the source's hardware and MIDI initialization sections before wiring or changing mappings. The Teensy controller's mapping is documented separately in [KICK_MENU2.md](../docs/KICK_MENU2.md).

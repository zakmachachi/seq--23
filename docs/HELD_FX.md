# Held industrial FX — SEQ23 / Seed3

Since v1.5.0 the step buttons are kick pads **only while the KICK channel is
selected**; on every other track they edit that track's pattern as normal. This
is the **LIVE STEPS** mode. In the acid back menu (FUNCTION + MENU2 on a synth
row) a K4 push switches to **KICK MODE**: the 16 step buttons are then the kick
pads on every selected channel (pad 5 wins over the acid trigger-block there),
so the kick modifiers stay at hand while e.g. the acid channel is selected.
Push K4 again for LIVE STEPS; the mode is saved with the patch. A pad keeps the
meaning it had when it was pressed, even if the mode or channel changes before
it is released. Kick edits and retriggers remain routed to MIDI channel 15. Their
quantized edges use actual kick events where noted below. The other industrial
FX pads remain available when KICK is selected; ordinary step editing and
Function shortcuts remain available elsewhere. Function + Erosion still
controls its frequency.

No new menu or knobs are required. OLED2 shows the held effect and gesture;
the existing FX screen's idle view lists the pad pairs. Blue pads are bar
builds; magenta pads are beat gestures. White marks the most recently pressed
pad; amber marks earlier keys still held.

| Step | Held control | Behavior |
| ---: | --- | --- |
| 1 | KICK MUTE | Suppresses new generated hits while held. Existing kick tails keep ringing; MIDI triggers and clock continue. The first kick after release sounds normally. |
| 2 | RANDOM KICK HPF | Chooses a held cutoff from 140–800 Hz on the first kick, then bypasses on the next kick after release. |
| 3 | KICK +1 | Raises kick MIDI pitch by one semitone from the next kick until the first kick after release. |
| 4 | PUNCH END DECAY | New hits are cut to the back-menu PUNCH END (K1 / CC67, 40–150 ms) whatever DECAY is set to, including its infinite hold: full level for the first 40%, then a smooth fall that is 30 dB below the hit's peak at PUNCH END. A hit already ringing keeps the decay it started with. |
| 5 | EXT IN STUTTER | Beat repeat on the Kick Seed's audio input, at 1/4: while held, the last quarter note heard from the input goes round and round. It starts at once and is in step with the bar wherever in the beat the pad goes down; the kick is not repeated, and it still ducks the loop. Release returns to the live input over 3 ms. Replaces METAL. |
| 6 | REVERSE (v1.5.0) | KICK channel only. Kicks play reversed from the next kick while held; release returns to the Menu 2 reverse setting. |
| 7 | RANDOM CUE | KICK channel only. Rolls a new cue preset (pitch, decay, sometimes shape). Hear it with step 15, keep it with step 16. |
| 8 | DRIVE (v1.5.0) | KICK channel only. Flips the selected Mackie/Tube amount while held: to full when it is below halfway, to clean when it is at or above halfway. Release restores the knob's value. |
| 9 | RANDOM BPF (v1.5.0) | holds a random three-layer Kick BPF, rolled once per hold. No retrigger. |
| 10 | ROLL | The sequencer plays extra kick hits that accelerate 1/4 → 1/8 → 1/16 → 1/32 across one bar, on the 24 PPQN kick grid (1/32 = 3 ticks), starting on the next beat after the press and repeating per bar until release. Transport stopped: no roll. |
| 11 | KICK LEVEL DOWN | Ramps the kick to a quiet level over about two seconds; release restores it over about half a second. Press and release take effect at the next kick. |
| 12 | DUB ECHO | cuts new kicks to PUNCH END like pad 4 and adds the clocked, high-passed echo/reverb. Above-unity feedback makes repeats grow into bounded saturation. Press takes effect at a kick; release stops the send immediately and lets the stored tail fade. |
| 13 | BPF LFO | one resonant BPF band sweeps 120 Hz → 3.2 kHz → 120 Hz on a log axis, one triangle cycle per bar, locked to MIDI clock. Starts at the low end on the first kick or quarter after the press (at once, free-running at the last tempo, when stopped). Takes over the Menu 2 BPF while held and restores it on release. It plays at the BPF MIX level (Menu 1 knob 2), or at the default level if the knob is lower. The BPF is the bank after the distortion, so the sweep is strongest with a distortion model up. Replaces the v1.5.0 ground scream (same CC70). |
| 14–16 | PREVIOUS / AUDITION / KEEP | KICK channel only. 14 returns to the previous kick, holding 15 plays the cue, 16 keeps the cue. |

FUNCTION + steps 1–3 bypass these pads and stay the knob-loop record
controls. While KICK is selected, screen 2 shows the held pad and its live
value.

These kick controls are independent of the selected channel/page. Their CCs
always target the Kick Seed; they never substitute an effect on the selected
channel. Changing focus does not clear an active kick performance hold.

The external effects retain latest-held priority: pressing another external pad
selects it at the next boundary, and releasing returns to the preceding held pad.
Steps 1, 9 and 10 are independent kick controls, so mute + BPF + roll
can be held together in any press order. Pad 5 is independent too: the stutter
runs on the audio input whatever else is held.

Pad 5's loop is one quarter note of the Seed's own MIDI clock, measured in
samples between quarter-note edges (the mean of up to eight beats). Before two
edges have been seen, and with no clock, it uses the last tempo. The loop is the
input one beat back, frozen: what is repeated is always the last beat that was
heard, so a second press soon after a release repeats the loop and the input
that followed it, in step. It sits first on the input, ahead of the gate, PUMP
and the EXT IN compressor, and works on every EXT IN route including the
bypass. Its memory (1.25 s) is in the Seed's internal RAM, and it needs a full
beat of it: a tempo under 50 BPM repeats 1.2 s. Pads 9 and 13 can be held together:
pad 13's sweep wins while both are held (one band, pad 9's random layers are
suspended); lifting 13 with 9 still held returns pad 9's rolled bands at once,
and lifting both restores the saved Menu 2 BPF (layer count and centres). Pad 9 starts/stops on a kick or quarter boundary.
Pad 10's roll is generated by the Teensy, not by the Seed: each roll hit is an
ordinary kick trigger (held-control CCs, the CC110–115 next-hit packet, note 60
on channel 15) sent through the same UART path and with the same KICK TIME
offset as the pattern kicks, so roll hits and pattern kicks land on one grid.
Its bar has 15 hits (1 + 2 + 4 + 8); a roll hit on a step that already has a
pattern kick is that one kick. It stops on release. Pad 1 + pad 10 together:
only the roll sounds — the Teensy skips the pattern kicks and does not send
the CC60 mute while pad 10 is held (CC60 would also silence the roll's MIDI
hits). The Seed no longer receives the RATCHET layer bit. Releasing the final pad fades to the ordinary external
FX chain over 8 ms. Changing effects fades the old one out over 8 ms, then the
new one in over 12 ms; there is no buffer clearing/allocation during that switch.

## Timing and safety

The Seed's beat grid follows the MIDI spec: the first clock after Start is
the downbeat, so quarter edges land on clocks 1, 25, 49… Continue resumes the
count where Stop left it.

While transport runs, a request waits for the **next received kick or quarter
note, whichever arrives first**. A live press cannot be applied to a beat that
has already passed. MIDI quarter edges correct gesture phase; controls remain
smoothed. If no boundary arrives, the request falls back after one estimated
quarter note. With transport stopped a new press engages immediately. Stop
cancels an active hold; release and press again to play FX while stopped.

Releasing a held pad remains consumed after switching channels, so it cannot
accidentally toggle another pattern.
The controller sends a keepalive every 200 ms; after 900 ms without one Seed
fades dry. A lost connection/timeout requires another press to resume.

The screen shows requested controls and an illustrative gesture, not Seed
acknowledgement or an audio meter. UI scan/UART latency and the 2-sample audio
block precede the actual boundary commit.

## Audio path

Existing external pump/repeat/filter, pitch, reverb, bitcrush and Erosion
processing → **held FX** → existing mono mixer/glue/ceiling.

Pad 9 takes over the generated kick's three BPF layers temporarily, at the
BPF MIX level or the default level if the knob is lower. The BPF is the bank
after Mackie/Tube/RAT: with the character at zero it colours the strike only. No audio capture buffer is used. Pad 10 is sequencer-generated MIDI kick
hits (see above); the Seed's own ratchet generator is no longer engaged.
Other pads affect the external lane. The shared output glue still responds to
their combined level. HAZARD may generate clicks with silent external input.

The continuous FX-page crusher now spans 16 to 4 bits (about 9.4 bits at 30%)
and blends up to 80% wet, keeping quiet tails from disappearing completely.

If repeated audio callbacks consume over 90% of their deadline, the firmware
suspends the held processor and fades its last contribution away. Keepalives
cannot re-enable it; release and press again. This reserves main-loop time for
MIDI parsing when the held effect pushes a layered patch beyond the CPU budget.
The diagnostic fault count records suspensions; hardware timing still needs a
Seed test, since desktop runtimes do not establish the MCU's worst-case load.

All modes share an amplitude/transient/brightness analyser. TOY, MEMORY, BINARY
and DECAY leave the detected leading 3 ms dry and cross into processing over
the next 12 ms. A wet-return DC blocker and transparent-knee safety limiter
bound extreme material. At full release, bypass is exact. Deliberate quantization
and simulated memory faults are audible discontinuities within the sound;
selection and release themselves use fades.

HAZARD uses a 256-sample (5.33 ms) speaker click extracted from the CC0 Eberline
E-120 recording by cookies+policy:
https://freesound.org/people/cookies%2Bpolicy/sounds/555919/
The downloaded preview's isolated clicks contain approximately 95% of their
energy within 2 ms. The extracted click is DC-centred, normalized and tapered;
the source is CC0 and the table is embedded in HazardFx.h. Playback has no
oscillator, randomized pitch, steam, motor or warning tone. Four bounded voices
allow close clicks to overlap, with a 1.5 ms minimum event separation. Its PRNG
resets with each gesture and never calls system RNG.

## MIDI reference

Shared definitions: [HeldFxProtocol.h](../include/HeldFxProtocol.h).
All CCs use **channel 15**; the existing receiver and its USART3 IRQ are unchanged.

| CC | Meaning | Values / default |
| ---: | --- | --- |
| 80 | Held pad selection | 0 releases; 1–16 address the pads above; invalid values release |
| 81 | CHARACTER ceiling | 0–127, default 127; scales the internally performed gesture |
| 82 | MOTION | 0–127, default 88; instability, wander and event activity |
| 83 | SIZE | 0–127, default 64; cavity scale, fragment length or degradation/release time, depending on effect |
| 84 | MIX | 0–127, default 112; smoothed dry/wet blend |
| 85 | Held-state keepalive | Any value; send at least every 200–500 ms while holding |
| 86 | Independent held layers | Bit 0: pad 1 BPF; bit 1: pad 9 BPF/retrigger; bit 2: ratchet (no longer sent: pad 10 is a sequencer roll); bit 3: pad 5, the EXT IN stutter; 0 clears |
| 63 | Pads 4/12 PUNCH END decay | ≥64 while held: new hits end at PUNCH END (CC67) |
| 70 | Pad 13 BPF LFO | ≥64 while held; 0 releases |

The Teensy sends external pad selection, absolute kick-layer bits and keepalive; the other four CCs are optional
external-sequencer overrides, not newly assigned knobs. They are global to this
held subsystem, default at Seed startup and are not saved as latched effects.
Repeated CC80 restarts/requeues a gesture; use CC85 to sustain it instead.

## Implementation / practical limits

- [HeldFxButtons.h](../include/HeldFxButtons.h): priority, release ownership,
  transport/channel cancellation and nonblocking MIDI retries.
- [HeldFxEngine.h](../daisy-kick/effects/HeldFxEngine.h): quantized requests,
  smoothing, fades, input analysis, safety and lease handling.
- [Blocks.h](../daisy-kick/effects/Blocks.h),
  [IndustrialFx.h](../daisy-kick/effects/IndustrialFx.h),
  [HazardFx.h](../daisy-kick/effects/HazardFx.h): bounded history, filters,
  deterministic noise and the eight algorithms.
- Existing `SimpleSequencer`, `KickPerformance`, `KickMixer` and
  `midi_oled_monitor.cpp` provide the button/display/MIDI/audio integration.

The new engine uses about **385 KiB of SDRAM**, mostly a 65,536-sample mono
history (1.37 seconds). It introduces no large per-switch clears, callback heap
allocations, blocking calls, FFTs or parallel algorithm stack. Filter tuning runs
at 250 Hz; DECAY's expensive mapping updates every 32 samples. RADIO and
HAZARD are the main extra CPU candidates; MEMORY/BINARY are lighter. Existing
`audio_max_cycles` and `audio_overruns` instrument the entire Seed callback.
Host timings do **not** establish a Seed CPU percentage: profile on hardware
with the heaviest existing Mackie/FX settings before relying on every combination.

Deliberate approximations: MEMORY is a bounded, crossfaded glitch sampler, not transparent time stretching.
Its variable delays and the intentional resonances are coloration, not a promise
of phase-transparent wet/dry mixing. The hardware's existing mono architecture is
preserved. CHIPMUNK and NIGHTCORE are excluded as requested.

Tune by ear first: RADIO level and intensity (CC81/84), MEMORY fragment length (CC83), DECAY degradation time (CC83), and HAZARD
activity (CC81/82). The defaults favour controlled levels; the procedural layer
is intentionally quieter than the original audio.

## Validation

`bash test/held_fx/run.sh` checks priority, release ownership, retries, disconnect
lease, causal quantization, Stop, legacy gestures, stacked kick layers, exact ratchet timing, the BPF LFO's bar rate and clock re-anchoring, macro endpoints, finite bounded
output, circular-buffer wrapping, exact release and preserved DECAY attack under
ASan/UBSan. `bash test/held_fx/integration.sh` exercises the production MIDI
parser/audio callback, clock/kick start, GPIO continuity and per-pad isolation;
its `kick_pads.cpp` measures the pad 4/12 PUNCH END fall (3 SHAPE × 6 DECAY × 5
PUNCH END), the BPF's exact bypass at BPF MIX 0, its band gain and stability, the pad 13 sweep against MIDI
clock with pad 9 precedence and restore, and the beat phase after Start/Continue.
`bash test/kick_host/run.sh` also covers all held-effect OLED text bounds.

Build both firmware images for this feature. No upload is part of this change.
